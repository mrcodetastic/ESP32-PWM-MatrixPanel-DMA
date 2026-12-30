// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S2 16-bit I2S0 LCD-Mode Descriptor-Splice & Internal-SRAM Bounce-Ring HAL.
//
// Builds on the proven I2S0 LCD-mode + PSRAM EDMA + cache-sync plumbing from
// extras/esp32s2_i2s_24bit_dma_platformio, upgraded to 16-bit descriptor splicing
// when PSRAM is available, with automatic fallback to a 6-slot internal-SRAM
// bounce ring when PSRAM is absent or TransportMode::SRAM_BOUNCE_RING is selected.

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S2)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_intr_alloc.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <rom/lldesc.h>
#include <soc/dport_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/i2s_reg.h>
#include <soc/i2s_struct.h>
#include <soc/system_reg.h>

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
#include <esp_cache.h>
#else
#include <rom/cache.h>
#endif

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_s2";
constexpr size_t   kDescBytes   = 4032; // Aligned to 64B burst, <= 4092B 12-bit lldesc_t limit
constexpr uint32_t kRingSlots   = 6;
constexpr uint32_t kSlotSamples = 2016; // 4,032 bytes per slot (<= 4,092B, 32B-aligned)
constexpr uint32_t kSlotBytes   = kSlotSamples * sizeof(uint16_t);

static_assert(kSlotBytes <= 4092u && (kSlotBytes % 32u) == 0u,
              "ESP32-S2 lldesc_t size/length are 12-bit fields (max 4092 bytes, 32-byte aligned)");

static inline void syncPsramCache(void *addr, size_t bytes) {
  if (!addr || bytes == 0) return;
  constexpr uintptr_t kCacheLine = 32u;
  const uintptr_t start = reinterpret_cast<uintptr_t>(addr) & ~(kCacheLine - 1u);
  const uintptr_t end =
      (reinterpret_cast<uintptr_t>(addr) + bytes + (kCacheLine - 1u)) & ~(kCacheLine - 1u);
  const size_t aligned_bytes = static_cast<size_t>(end - start);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
  esp_cache_msync(reinterpret_cast<void *>(start), aligned_bytes,
                  ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
#else
  Cache_WriteBack_Addr(static_cast<uint32_t>(start), static_cast<uint32_t>(aligned_bytes));
#endif
}

struct S2Chain {
  uint16_t *buf            = nullptr;
  size_t    cap_words      = 0;
  lldesc_t *desc           = nullptr;
  int       max_desc       = 0;
  int       num_desc       = 0;
  uintptr_t tail_desc_addr = 0;
  bool      in_psram       = false;
};

class HalS2I2s final : public ISpwmHal {
 public:
  ~HalS2I2s() override { end(); }

  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    if (running_.load(std::memory_order_acquire)) return false;
    cfg_ = cfg;
    encoder_ = &encoder;
    stats_ = DriverStats{};
    eof_cnt_ = 0;
    scan_cursor_ = 0;
    active_scan_ = 0;
    next_upload_ = 0;
    observed_scan_.store(-1, std::memory_order_relaxed);
    waiting_handoff_.store(false, std::memory_order_relaxed);
    upload_pending_.store(false, std::memory_order_relaxed);
    cfg_pending_.store(false, std::memory_order_relaxed);

    const size_t scan_words   = encoder.estimateScanRingWords();
    const size_t cfg_words    = encoder.estimateConfigProgramWords();
    const size_t upload_words = encoder.estimateUploadProgramWords(true);
    const size_t psram_needed = (upload_words * 2u + cfg_words) * sizeof(uint16_t) + 65536u;

    use_psram_ = (cfg_.transport != TransportMode::SRAM_BOUNCE_RING) &&
                 (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > psram_needed);
    bounce_mode_ = !use_psram_;

    if (bounce_mode_) {
      return beginBounceRing(encoder, scan_words);
    }
    return beginDescriptorSplice(encoder, scan_words, cfg_words, upload_words);
  }

  void end() override {
    running_.store(false, std::memory_order_release);
    if (refresh_task_) {
      xTaskNotifyGive(refresh_task_);
      vTaskDelay(pdMS_TO_TICKS(25));
      refresh_task_ = nullptr;
    }
    stopDma();
    if (isr_handle_) {
      esp_intr_free(isr_handle_);
      isr_handle_ = nullptr;
    }
    if (eof_sem_) {
      vSemaphoreDelete(eof_sem_);
      eof_sem_ = nullptr;
    }
    portENTER_CRITICAL(&cfg_mux_);
    cfg_pending_.store(false, std::memory_order_release);
    pending_cfg_buf_ = nullptr;
    pending_cfg_len_ = 0;
    pending_cfg_cursor_ = 0;
    portEXIT_CRITICAL(&cfg_mux_);
    upload_pending_.store(false, std::memory_order_release);

    freeChain(scan_[0]);
    freeChain(scan_[1]);
    freeChain(cfg_prog_);
    freeChain(upload_[0]);
    freeChain(upload_[1]);

    for (uint32_t s = 0; s < kRingSlots; ++s) {
      if (slot_buf_[s]) heap_caps_free(slot_buf_[s]);
      if (slot_desc_[s]) heap_caps_free(slot_desc_[s]);
      slot_buf_[s] = nullptr;
      slot_desc_[s] = nullptr;
    }
    if (scan_template_) {
      heap_caps_free(scan_template_);
      scan_template_ = nullptr;
    }
    if (fb_snapshot_) {
      heap_caps_free(fb_snapshot_);
      fb_snapshot_ = nullptr;
    }
  }

  bool rebuildScanRing(SpwmEncoder &encoder) override {
    StreamWriter sw;
    if (bounce_mode_) {
      sw.reset(scan_template_, scan_template_cap_);
      if (!encoder.encodeScanRing(sw)) return false;
      scan_template_len_ = sw.count;
      return true;
    }

    if (!running_.load(std::memory_order_acquire)) {
      for (int i = 0; i < 2; ++i) {
        sw.reset(scan_[i].buf, scan_[i].cap_words);
        if (!encoder.encodeScanRing(sw)) return false;
        finalizeChain(scan_[i], sw.count, true);
      }
      return true;
    }

    // Never mutate the currently executing active_scan_ ring in flight:
    // encode inactive ring first, splice & hand off to it, then update the old ring.
    const int next_scan = 1 - active_scan_;
    sw.reset(scan_[next_scan].buf, scan_[next_scan].cap_words);
    if (!encoder.encodeScanRing(sw)) return false;
    finalizeChain(scan_[next_scan], sw.count, true);
    linkChain(scan_[next_scan], &scan_[next_scan].desc[0]);

    armHandoffWait();
    linkChain(scan_[active_scan_], &scan_[next_scan].desc[0]);
    const bool handed_off = waitScanHandoff(next_scan, 100);
    waiting_handoff_.store(false, std::memory_order_release);
    if (!handed_off) {
      stats_.dma_restarts++;
      restartDma(&scan_[next_scan].desc[0]);
    }
    const int prev_scan = active_scan_;
    active_scan_ = next_scan;

    sw.reset(scan_[prev_scan].buf, scan_[prev_scan].cap_words);
    if (!encoder.encodeScanRing(sw)) return false;
    finalizeChain(scan_[prev_scan], sw.count, true);
    linkChain(scan_[prev_scan], &scan_[prev_scan].desc[0]);
    return true;
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    if (!running_.load(std::memory_order_acquire) || flash_paused_) return false;
    if (bounce_mode_) {
      return submitConfigBounce(encoder);
    }
    StreamWriter sw;
    sw.reset(cfg_prog_.buf, cfg_prog_.cap_words);
    if (!encoder.encodeFullConfig(sw)) return false;
    finalizeChain(cfg_prog_, sw.count, false);
    return spliceAndWait(cfg_prog_, 500);
  }

  bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) override {
    if (!running_.load(std::memory_order_acquire) || flash_paused_ || !rgb888) return false;
    if (bounce_mode_) {
      const size_t px_count = static_cast<size_t>(cfg_.totalWidth()) * cfg_.totalHeight();
      if (!ensureSnapshot(px_count)) return false;
      for (size_t i = 0; i < px_count; ++i) {
        const uint8_t r = rgb888[i * 3 + 0];
        const uint8_t g = rgb888[i * 3 + 1];
        const uint8_t b = rgb888[i * 3 + 2];
        fb_snapshot_[i] = static_cast<uint16_t>(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
      }
      return queueSnapshotUpload(encoder);
    }

    const int64_t t0 = esp_timer_get_time();
    S2Chain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb888(sw, rgb888, true)) return false;
    finalizeChain(prog, sw.count, false);
    stats_.last_encode_us = static_cast<uint32_t>(esp_timer_get_time() - t0);

    const int64_t t1 = esp_timer_get_time();
    const bool ok = spliceAndWait(prog, 250);
    stats_.last_upload_us = static_cast<uint32_t>(esp_timer_get_time() - t1);
    if (ok) {
      next_upload_ = 1 - next_upload_;
      stats_.frames_uploaded++;
    }
    return ok;
  }

  bool submitFrameRgb565(SpwmEncoder &encoder, const uint16_t *rgb565) override {
    if (!running_.load(std::memory_order_acquire) || flash_paused_ || !rgb565) return false;
    if (bounce_mode_) {
      const size_t px_count = static_cast<size_t>(cfg_.totalWidth()) * cfg_.totalHeight();
      if (!ensureSnapshot(px_count)) return false;
      memcpy(fb_snapshot_, rgb565, px_count * sizeof(uint16_t));
      return queueSnapshotUpload(encoder);
    }

    const int64_t t0 = esp_timer_get_time();
    S2Chain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb565(sw, rgb565, true)) return false;
    finalizeChain(prog, sw.count, false);
    stats_.last_encode_us = static_cast<uint32_t>(esp_timer_get_time() - t0);

    const int64_t t1 = esp_timer_get_time();
    const bool ok = spliceAndWait(prog, 250);
    stats_.last_upload_us = static_cast<uint32_t>(esp_timer_get_time() - t1);
    if (ok) {
      next_upload_ = 1 - next_upload_;
      stats_.frames_uploaded++;
    }
    return ok;
  }

  bool waitIdle(uint32_t timeout_ms) override {
    if (!running_.load(std::memory_order_acquire)) return true;
    if (bounce_mode_) {
      const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
      while (upload_pending_.load(std::memory_order_acquire) && esp_timer_get_time() < deadline) {
        vTaskDelay(1);
      }
      return !upload_pending_.load(std::memory_order_acquire);
    }
    return waitFreshScanPass(active_scan_, timeout_ms);
  }

  void pauseForFlash() override {
    if (!running_.load(std::memory_order_acquire)) return;
    flash_paused_ = true;
    if (!bounce_mode_) {
      waitFreshScanPass(active_scan_, 100);
    }
  }

  void resumeFromFlash() override { flash_paused_ = false; }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override {
    return bounce_mode_ ? "ESP32-S2 I2S0 16-bit LCD DMA (SRAM Bounce-Ring)"
                        : "ESP32-S2 I2S0 16-bit LCD DMA (PSRAM Descriptor-Splice)";
  }

 private:
  bool beginDescriptorSplice(SpwmEncoder &encoder, size_t scan_words, size_t cfg_words, size_t upload_words) {
    if (!allocChain(scan_[0], scan_words, false) ||
        !allocChain(scan_[1], scan_words, false) ||
        !allocChain(cfg_prog_, cfg_words, true) ||
        !allocChain(upload_[0], upload_words, true) ||
        !allocChain(upload_[1], upload_words, true)) {
      ESP_LOGE(TAG, "S2 PSRAM descriptor-splice allocation failed");
      end();
      return false;
    }

    eof_sem_ = xSemaphoreCreateBinary();
    if (!eof_sem_ || !configureI2s0(true) || !rebuildScanRing(encoder)) {
      end();
      return false;
    }

    active_scan_ = 0;
    linkChain(scan_[0], &scan_[0].desc[0]);
    restartDma(&scan_[0].desc[0]);

    running_.store(true, std::memory_order_release);
    if (!submitConfigProgram(encoder)) {
      ESP_LOGW(TAG, "Initial S2 config program submission timed out");
    }
    return true;
  }

  bool beginBounceRing(SpwmEncoder &encoder, size_t scan_words) {
    for (uint32_t s = 0; s < kRingSlots; ++s) {
      slot_buf_[s] = static_cast<uint16_t *>(
          heap_caps_calloc(kSlotSamples, sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
      slot_desc_[s] = static_cast<lldesc_t *>(
          heap_caps_calloc(1, sizeof(lldesc_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
      if (!slot_buf_[s] || !slot_desc_[s]) {
        end();
        return false;
      }
      stats_.sram_bytes_used += kSlotBytes + sizeof(lldesc_t);
    }

    scan_template_ = static_cast<uint16_t *>(
        heap_caps_calloc(scan_words, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!scan_template_) {
      end();
      return false;
    }
    scan_template_cap_ = scan_words;
    stats_.sram_bytes_used += static_cast<uint32_t>(scan_words * sizeof(uint16_t));

    if (!rebuildScanRing(encoder)) {
      end();
      return false;
    }

    for (uint32_t s = 0; s < kRingSlots; ++s) {
      fillIdleSlot(s);
      slot_desc_[s]->size = kSlotBytes;
      slot_desc_[s]->length = kSlotBytes;
      slot_desc_[s]->offset = 0;
      slot_desc_[s]->buf = reinterpret_cast<uint8_t *>(slot_buf_[s]);
      slot_desc_[s]->eof = 1;
      slot_desc_[s]->sosf = 0;
      slot_desc_[s]->owner = 1;
      slot_desc_[s]->qe.stqe_next = slot_desc_[(s + 1) % kRingSlots];
    }

    if (!configureI2s0(false)) {
      end();
      return false;
    }

    running_.store(true, std::memory_order_release);
    const BaseType_t core_id = (portNUM_PROCESSORS > 1) ? 1 : 0;
    if (xTaskCreatePinnedToCore(&HalS2I2s::refreshTaskTrampoline, "spwm_s2_ring",
                                4096, this, configMAX_PRIORITIES - 2, &refresh_task_, core_id) != pdPASS) {
      ESP_LOGE(TAG, "Failed to create S2 bounce-ring refresh task");
      end();
      return false;
    }

    restartDma(slot_desc_[0]);
    if (!submitConfigProgram(encoder)) {
      ESP_LOGW(TAG, "Initial S2 bounce-ring config submission failed or timed out");
    }
    return true;
  }

  bool allocChain(S2Chain &c, size_t words, bool psram) {
    c.in_psram = psram;
    const size_t raw_bytes = (words + 64u) * sizeof(uint16_t);
    const size_t bytes = (raw_bytes + 63u) & ~static_cast<size_t>(63u);
    c.cap_words = bytes / sizeof(uint16_t);

    const uint32_t caps = psram ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                : (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    c.buf = static_cast<uint16_t *>(heap_caps_aligned_alloc(32, bytes, caps));
    if (!c.buf) return false;
    memset(c.buf, 0, bytes);

    c.max_desc = static_cast<int>((bytes + kDescBytes - 1u) / kDescBytes) + 2;
    c.desc = static_cast<lldesc_t *>(
        heap_caps_calloc(c.max_desc, sizeof(lldesc_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (!c.desc) {
      heap_caps_free(c.buf);
      c.buf = nullptr;
      return false;
    }
    if (psram) {
      stats_.psram_bytes_used += static_cast<uint32_t>(bytes);
    } else {
      stats_.sram_bytes_used += static_cast<uint32_t>(bytes);
    }
    stats_.sram_bytes_used += static_cast<uint32_t>(c.max_desc * sizeof(lldesc_t));
    return true;
  }

  void freeChain(S2Chain &c) {
    if (c.buf) heap_caps_free(c.buf);
    if (c.desc) heap_caps_free(c.desc);
    c = S2Chain{};
  }

  void finalizeChain(S2Chain &c, size_t words, bool mark_eof) {
    while ((words % 32u) != 0 && words < c.cap_words) {
      c.buf[words] = (words > 0) ? c.buf[words - 1] : 0;
      ++words;
    }
    const size_t total_bytes = words * sizeof(uint16_t);
    size_t off = 0;
    int idx = 0;
    while (off < total_bytes && idx < c.max_desc) {
      const size_t chunk = (total_bytes - off > kDescBytes) ? kDescBytes : (total_bytes - off);
      c.desc[idx].size = chunk;
      c.desc[idx].length = chunk;
      c.desc[idx].offset = 0;
      c.desc[idx].eof = 0;
      c.desc[idx].sosf = 0;
      c.desc[idx].owner = 1;
      c.desc[idx].buf = reinterpret_cast<uint8_t *>(c.buf) + off;
      c.desc[idx].qe.stqe_next = &c.desc[idx + 1];
      off += chunk;
      ++idx;
    }
    c.num_desc = idx;
    if (idx > 0) {
      c.desc[idx - 1].eof = mark_eof ? 1 : 0;
      c.desc[idx - 1].qe.stqe_next = nullptr;
      c.tail_desc_addr = reinterpret_cast<uintptr_t>(&c.desc[idx - 1]);
    } else {
      c.tail_desc_addr = 0;
    }
    if (c.in_psram && total_bytes > 0) {
      syncPsramCache(c.buf, total_bytes);
    }
  }

  static inline void linkChain(S2Chain &from, lldesc_t *target) {
    if (from.num_desc > 0) {
      __atomic_store_n(&from.desc[from.num_desc - 1].qe.stqe_next, target, __ATOMIC_RELEASE);
      __sync_synchronize();
    }
  }

  // --- Bounce-Ring helpers (used when PSRAM is unavailable) ---
  bool ensureSnapshot(size_t px_count) {
    if (fb_snapshot_ && fb_snapshot_px_ >= px_count) return true;
    if (fb_snapshot_) heap_caps_free(fb_snapshot_);
    fb_snapshot_ = static_cast<uint16_t *>(
        heap_caps_calloc(px_count, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!fb_snapshot_) return false;
    fb_snapshot_px_ = px_count;
    stats_.sram_bytes_used += static_cast<uint32_t>(px_count * sizeof(uint16_t));
    return true;
  }

  bool queueSnapshotUpload(SpwmEncoder &encoder) {
    encoder_ = &encoder;
    upload_total_clks_ = encoder.uploadSliceTotalClocks();
    upload_clk_cursor_ = 0;
    upload_pending_.store(true, std::memory_order_release);
    if (refresh_task_) xTaskNotifyGive(refresh_task_);
    return true;
  }

  bool submitConfigBounce(SpwmEncoder &encoder) {
    const size_t cap = encoder.estimateSingleConfigPassWords();
    uint16_t *tmp = static_cast<uint16_t *>(
        heap_caps_calloc(cap, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!tmp) return false;

    const uint8_t passes = encoder.configPassCount();
    bool all_ok = true;
    StreamWriter sw;

    for (uint8_t p = 0; p < passes; ++p) {
      sw.reset(tmp, cap);
      if (!encoder.encodeConfigPass(sw, p)) {
        all_ok = false;
        break;
      }

      portENTER_CRITICAL(&cfg_mux_);
      pending_cfg_buf_ = tmp;
      pending_cfg_len_ = sw.count;
      pending_cfg_cursor_ = 0;
      cfg_pending_.store(true, std::memory_order_release);
      portEXIT_CRITICAL(&cfg_mux_);

      if (refresh_task_) xTaskNotifyGive(refresh_task_);

      const int64_t deadline = esp_timer_get_time() + 250000;
      while (cfg_pending_.load(std::memory_order_acquire) && esp_timer_get_time() < deadline) {
        taskYIELD();
        if (cfg_pending_.load(std::memory_order_acquire)) {
          vTaskDelay(1);
        }
      }

      if (cfg_pending_.load(std::memory_order_acquire)) {
        portENTER_CRITICAL(&cfg_mux_);
        cfg_pending_.store(false, std::memory_order_release);
        pending_cfg_buf_ = nullptr;
        pending_cfg_len_ = 0;
        pending_cfg_cursor_ = 0;
        portEXIT_CRITICAL(&cfg_mux_);
        all_ok = false;
        break;
      }
    }

    heap_caps_free(tmp);
    return all_ok;
  }

  void fillIdleSamples(uint16_t *dst, size_t sample_count) {
    if (scan_template_len_ == 0) {
      memset(dst, 0, sample_count * sizeof(uint16_t));
      return;
    }
    size_t rem = sample_count;
    size_t dst_off = 0;
    while (rem > 0) {
      const size_t avail = scan_template_len_ - scan_cursor_;
      const size_t n = (rem < avail) ? rem : avail;
      memcpy(dst + dst_off, scan_template_ + scan_cursor_, n * sizeof(uint16_t));
      dst_off += n;
      scan_cursor_ = (scan_cursor_ + n) % scan_template_len_;
      rem -= n;
    }
  }

  void fillIdleSlot(uint32_t slot) {
    // Note: ESP32-S2 I2S0 sets tx_dma_equal=1, so no halfword swap is required.
    fillIdleSamples(slot_buf_[slot], kSlotSamples);
  }

  void refillSlot(uint32_t slot) {
    if (cfg_pending_.load(std::memory_order_acquire)) {
      size_t copied = 0;
      bool handled = false;
      portENTER_CRITICAL(&cfg_mux_);
      if (cfg_pending_.load(std::memory_order_relaxed) && pending_cfg_buf_) {
        const size_t rem = pending_cfg_len_ - pending_cfg_cursor_;
        const size_t n = (rem > kSlotSamples) ? kSlotSamples : rem;
        memcpy(slot_buf_[slot], pending_cfg_buf_ + pending_cfg_cursor_, n * sizeof(uint16_t));
        pending_cfg_cursor_ += n;
        if (pending_cfg_cursor_ >= pending_cfg_len_) {
          cfg_pending_.store(false, std::memory_order_release);
          pending_cfg_buf_ = nullptr;
        }
        copied = n;
        handled = true;
      }
      portEXIT_CRITICAL(&cfg_mux_);

      if (handled) {
        if (copied < kSlotSamples) {
          fillIdleSamples(slot_buf_[slot] + copied, kSlotSamples - copied);
        }
        return;
      }
    }

    if (upload_pending_.load(std::memory_order_acquire) && fb_snapshot_ && encoder_) {
      const uint8_t wpc = encoder_->wordsPerClock();
      const size_t clks_in_slot = kSlotSamples / wpc;
      const size_t rem = upload_total_clks_ - upload_clk_cursor_;
      const size_t n_clks = (rem > clks_in_slot) ? clks_in_slot : rem;
      encoder_->encodeUploadSliceRgb565(slot_buf_[slot], upload_clk_cursor_, n_clks, fb_snapshot_);
      const size_t written = n_clks * wpc;
      upload_clk_cursor_ += n_clks;
      if (upload_clk_cursor_ >= upload_total_clks_) {
        upload_pending_.store(false, std::memory_order_release);
        stats_.frames_uploaded++;
        scan_cursor_ = 0;
      }
      if (written < kSlotSamples) {
        fillIdleSamples(slot_buf_[slot] + written, kSlotSamples - written);
      }
      return;
    }

    fillIdleSlot(slot);
  }

  static void refreshTaskTrampoline(void *arg) {
    static_cast<HalS2I2s *>(arg)->refreshLoop();
    vTaskDelete(nullptr);
  }

  void refreshLoop() {
    uint32_t next_fill_slot = 0;
    uint32_t last_seen_eof = 0;
    while (running_.load(std::memory_order_acquire)) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
      const uint32_t cur_eof = eof_cnt_;
      uint32_t delta = cur_eof - last_seen_eof;
      if (delta >= kRingSlots) {
        stats_.dma_underruns++;
        const uint32_t skipped = delta - (kRingSlots - 1);
        next_fill_slot = (next_fill_slot + skipped) % kRingSlots;
        delta = kRingSlots - 1;
      }
      while (delta > 0) {
        refillSlot(next_fill_slot);
        next_fill_slot = (next_fill_slot + 1) % kRingSlots;
        --delta;
      }
      last_seen_eof = cur_eof;
    }
  }

  static void IRAM_ATTR i2sIsr(void *arg) {
    auto *self = static_cast<HalS2I2s *>(arg);
    const uint32_t st = I2S0.int_st.val;
    if (st == 0) return;
    const uintptr_t eof_addr = static_cast<uintptr_t>(I2S0.out_eof_des_addr);
    I2S0.int_clr.val = st;

    if (st & I2S_OUT_EOF_INT_ST_M) {
      self->stats_.scan_eofs++;
      self->eof_cnt_++;
      BaseType_t woken = pdFALSE;
      if (self->bounce_mode_) {
        if (self->refresh_task_) {
          vTaskNotifyGiveFromISR(self->refresh_task_, &woken);
        }
      } else {
        for (int i = 0; i < 2; ++i) {
          if (self->scan_[i].num_desc > 0 && eof_addr == self->scan_[i].tail_desc_addr) {
            self->observed_scan_.store(i, std::memory_order_release);
            if (self->waiting_handoff_.load(std::memory_order_acquire) && self->eof_sem_) {
              xSemaphoreGiveFromISR(self->eof_sem_, &woken);
            }
          }
        }
      }
      if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
      }
    }
  }

  static void initGpioOut(int8_t pin, uint32_t signal_idx, bool out_inv) {
    if (pin < 0) return;
    const auto gpio = static_cast<gpio_num_t>(pin);
    gpio_reset_pin(gpio);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    gpio_set_drive_capability(gpio, GPIO_DRIVE_CAP_3);
    esp_rom_gpio_connect_out_signal(pin, signal_idx, out_inv, false);
  }

  bool configureI2s0(bool use_psram) {
    // Reset and enable I2S0 directly via DPORT/SYSTEM registers (compatible across IDF 5.x & 6.x)
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_RST_EN0_REG, DPORT_I2S0_RST);
    DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN0_REG, DPORT_I2S0_RST);
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_I2S0_CLK_EN);

    I2S0.conf2.val = 0;
    I2S0.conf2.lcd_en = 1;
    I2S0.conf2.lcd_tx_wrx2_en = 0;
    I2S0.conf2.lcd_tx_sdx2_en = 0;

    I2S0.conf.val = 0;
    I2S0.conf.tx_dma_equal = 1;
    I2S0.conf.pre_req_en = 1;

    // ESP32-S2 TRM: I2S_TX_BCK_DIV_NUM must never be configured as 1
    I2S0.sample_rate_conf.val = 0;
    I2S0.sample_rate_conf.rx_bits_mod = 16;
    I2S0.sample_rate_conf.tx_bits_mod = 16;
    I2S0.sample_rate_conf.rx_bck_div_num = 2;
    I2S0.sample_rate_conf.tx_bck_div_num = 2;

    // Cap S2 PSRAM bus speed cleanly to avoid EDMA stalls (<= 5 MHz in PSRAM, up to 20 MHz in SRAM)
    uint32_t target_hz = cfg_.bus_freq_hz;
    if (use_psram && target_hz > 5000000u) target_hz = 5000000u;
    if (target_hz < 1000000u) target_hz = 1000000u;
    if (target_hz > 20000000u) target_hz = 20000000u;
    // PLL_160M: f_WS = 160 MHz / (clkm_div_num * tx_bck_div_num * 2) = 40 MHz / clkm_div_num
    uint32_t div_num = (40000000u + target_hz / 2u) / target_hz;
    if (div_num < 2u) div_num = 2u;
    if (div_num > 255u) div_num = 255u;

    I2S0.clkm_conf.val = 0;
    I2S0.clkm_conf.clk_sel = 2; // PLL_160M_CLK
    I2S0.clkm_conf.clkm_div_a = 1;
    I2S0.clkm_conf.clkm_div_b = 0;
    I2S0.clkm_conf.clkm_div_num = div_num;
    I2S0.clkm_conf.clk_en = 1;  // Mandatory on ESP32-S2 to ungate I2S0 module clock!

    I2S0.fifo_conf.val = 0;
    I2S0.fifo_conf.rx_data_num = 32;
    I2S0.fifo_conf.tx_data_num = 32;
    I2S0.fifo_conf.dscr_en = 1;
    I2S0.fifo_conf.tx_fifo_mod = 1;
    I2S0.fifo_conf.rx_fifo_mod_force_en = 1;
    I2S0.fifo_conf.tx_fifo_mod_force_en = 1;

    I2S0.conf_chan.val = 0;
    I2S0.conf_chan.tx_chan_mod = 0;
    I2S0.conf_chan.rx_chan_mod = 0;

    I2S0.conf1.val = 0;
    I2S0.conf1.tx_stop_en = 0;
    I2S0.timing.val = 0;
    I2S0.in_link.val = 0;
    I2S0.out_link.val = 0;

    const int8_t data_pins[16] = {
        cfg_.pins.r1, cfg_.pins.g1, cfg_.pins.b1,
        cfg_.pins.r2, cfg_.pins.g2, cfg_.pins.b2,
        cfg_.pins.a,  cfg_.pins.b,  cfg_.pins.c, cfg_.pins.d, cfg_.pins.e,
        cfg_.pins.lat, cfg_.pins.oe,
        (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) ? cfg_.pins.clk : static_cast<int8_t>(-1),
        cfg_.pins.dbg, -1
    };

    for (int i = 0; i < 16; ++i) {
      initGpioOut(data_pins[i], I2S0O_DATA_OUT8_IDX + i, false);
    }
    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      initGpioOut(cfg_.pins.clk, I2S0O_WS_OUT_IDX, !cfg_.invert_clk);
    }

    I2S0.int_ena.val = 0;
    I2S0.int_clr.val = 0xFFFFFFFFu;
    if (esp_intr_alloc(ETS_I2S0_INTR_SOURCE, ESP_INTR_FLAG_IRAM, &HalS2I2s::i2sIsr,
                       this, &isr_handle_) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate S2 I2S0 ISR");
      return false;
    }
    return true;
  }

  void restartDma(lldesc_t *head) {
    I2S0.out_link.stop = 1;
    I2S0.out_link.start = 0;
    I2S0.conf.tx_start = 0;

    // Reset DMA out-link, AHB master/FIFO, I2S TX/RX state machines, and async FIFOs
    I2S0.lc_conf.in_rst = 1;
    I2S0.lc_conf.out_rst = 1;
    I2S0.lc_conf.ahbm_rst = 1;
    I2S0.lc_conf.ahbm_fifo_rst = 1;
    I2S0.lc_conf.in_rst = 0;
    I2S0.lc_conf.out_rst = 0;
    I2S0.lc_conf.ahbm_rst = 0;
    I2S0.lc_conf.ahbm_fifo_rst = 0;

    I2S0.conf.rx_reset = 1;
    I2S0.conf.tx_reset = 1;
    I2S0.conf.rx_reset = 0;
    I2S0.conf.tx_reset = 0;

    I2S0.conf.rx_fifo_reset = 1;
    for (uint32_t w = 0; I2S0.conf.rx_fifo_reset_st && w < 1000u; ++w) {
      esp_rom_delay_us(1);
    }
    I2S0.conf.rx_fifo_reset = 0;

    I2S0.conf.tx_fifo_reset = 1;
    for (uint32_t w = 0; I2S0.conf.tx_fifo_reset_st && w < 1000u; ++w) {
      esp_rom_delay_us(1);
    }
    I2S0.conf.tx_fifo_reset = 0;

    for (uint32_t w = 0; !I2S0.state.tx_idle && w < 1000u; ++w) {
      esp_rom_delay_us(1);
    }

    I2S0.lc_conf.val = 0;
    I2S0.lc_conf.out_eof_mode = 1; // Fire out_eof after data pops from FIFO
    I2S0.lc_conf.out_data_burst_en = 1;
    I2S0.lc_conf.outdscr_burst_en = 1;
    I2S0.lc_conf.ext_mem_bk_size = use_psram_ ? 1 : 0; // 32-byte PSRAM EDMA burst

    I2S0.int_clr.val = 0xFFFFFFFFu;
    I2S0.int_ena.out_eof = 1;

    I2S0.out_link.addr = reinterpret_cast<uintptr_t>(head);
    I2S0.out_link.stop = 0;
    I2S0.out_link.start = 1;
    esp_rom_delay_us(1);
    I2S0.conf.tx_start = 1;
  }

  void stopDma() {
    I2S0.out_link.stop = 1;
    I2S0.out_link.start = 0;
    I2S0.conf.tx_start = 0;
    I2S0.int_ena.val = 0;
    I2S0.int_clr.val = 0xFFFFFFFFu;
  }

  void armHandoffWait() {
    observed_scan_.store(-1, std::memory_order_release);
    waiting_handoff_.store(true, std::memory_order_release);
    if (eof_sem_) {
      while (xSemaphoreTake(eof_sem_, 0) == pdTRUE) {}
    }
  }

  bool spliceAndWait(S2Chain &prog, uint32_t timeout_ms) {
    const int target_scan = 1 - active_scan_;
    linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
    linkChain(prog, &scan_[target_scan].desc[0]);

    armHandoffWait();
    linkChain(scan_[active_scan_], &prog.desc[0]);

    const bool ok = waitScanHandoff(target_scan, timeout_ms);
    waiting_handoff_.store(false, std::memory_order_release);

    if (!ok) {
      ESP_LOGW(TAG, "S2 I2S0 DMA handoff timeout; restarting scan ring");
      stats_.dma_restarts++;
      linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
      restartDma(&scan_[target_scan].desc[0]);
    }
    active_scan_ = target_scan;
    return ok;
  }

  bool waitScanHandoff(int target_scan, uint32_t timeout_ms) {
    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (observed_scan_.load(std::memory_order_acquire) != target_scan) {
      const int64_t rem_us = deadline - esp_timer_get_time();
      if (rem_us <= 0) return false;
      TickType_t ticks = pdMS_TO_TICKS((rem_us + 999) / 1000);
      if (ticks == 0) ticks = 1;
      xSemaphoreTake(eof_sem_, ticks);
    }
    return true;
  }

  bool waitFreshScanPass(int target_scan, uint32_t timeout_ms) {
    armHandoffWait();
    const bool ok = waitScanHandoff(target_scan, timeout_ms);
    waiting_handoff_.store(false, std::memory_order_release);
    return ok;
  }

  PanelConfig       cfg_{};
  DriverStats       stats_{};
  SpwmEncoder      *encoder_ = nullptr;
  S2Chain           scan_[2]{};
  S2Chain           upload_[2]{};
  S2Chain           cfg_prog_{};
  uint16_t         *slot_buf_[kRingSlots]{};
  lldesc_t         *slot_desc_[kRingSlots]{};
  uint16_t         *scan_template_ = nullptr;
  size_t            scan_template_cap_ = 0;
  size_t            scan_template_len_ = 0;
  size_t            scan_cursor_ = 0;
  uint16_t         *fb_snapshot_ = nullptr;
  size_t            fb_snapshot_px_ = 0;
  size_t            upload_total_clks_ = 0;
  size_t            upload_clk_cursor_ = 0;
  uint16_t         *pending_cfg_buf_ = nullptr;
  size_t            pending_cfg_len_ = 0;
  size_t            pending_cfg_cursor_ = 0;
  portMUX_TYPE      cfg_mux_ = portMUX_INITIALIZER_UNLOCKED;
  intr_handle_t     isr_handle_ = nullptr;
  SemaphoreHandle_t eof_sem_ = nullptr;
  TaskHandle_t      refresh_task_ = nullptr;
  volatile uint32_t eof_cnt_ = 0;
  int               active_scan_ = 0;
  int               next_upload_ = 0;
  bool              use_psram_ = false;
  bool              bounce_mode_ = false;
  volatile bool     flash_paused_ = false;
  std::atomic<bool> running_{false};
  std::atomic<bool> waiting_handoff_{false};
  std::atomic<int>  observed_scan_{-1};
  std::atomic<bool> upload_pending_{false};
  std::atomic<bool> cfg_pending_{false};
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalS2I2s();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32S2
