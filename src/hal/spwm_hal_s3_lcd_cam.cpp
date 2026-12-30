// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S3 16-bit Parallel LCD_CAM + AHB-GDMA Descriptor-Splice & Bounce-Ring HAL.
//
// Architecture:
//   - Single 16-bit i8080 parallel bus drives all 14 HUB75E signals (6 RGB, 5 A..E,
//     LAT, OE, and software-shaped CLK on bit 13, or hardware PCLK on pin_wr).
//   - Primary mode (PSRAM present): Two internal-SRAM scan rings (scan_[0], scan_[1])
//     loop in hardware with 0% CPU and zero PSRAM traffic; double-buffered PSRAM
//     upload programs (upload_[0], upload_[1]) are cache-flushed and atomically
//     spliced into the active scan ring's tail descriptor at scan-pass boundaries.
//   - Fallback mode (no PSRAM or TransportMode::SRAM_BOUNCE_RING): 6-slot internal-SRAM
//     circular GDMA ring streaming idle scan slices and on-the-fly RGB565 upload slices.

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_private/gdma.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_struct.h>
#include <soc/system_struct.h>

#if __has_include(<esp_private/periph_ctrl.h>)
#include <esp_private/periph_ctrl.h>
#else
#include <driver/periph_ctrl.h>
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
#include <esp_cache.h>
#else
#include <rom/cache.h>
#endif

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_s3";
constexpr size_t   kDescBytes   = 4032; // 63 * 64B (aligned to 64B PSRAM EDMA burst, <= 4095B)
constexpr uint32_t kRingSlots   = 6;
constexpr uint32_t kSlotSamples = 2016; // 4,032 bytes per bounce-ring slot (64B-aligned, <= 4095B)
constexpr uint32_t kSlotBytes   = kSlotSamples * sizeof(uint16_t);

static_assert(kSlotBytes <= 4095u && (kSlotBytes % 64u) == 0u,
              "ESP32-S3 GDMA bounce-ring slot must be <= 4095 bytes and 64-byte aligned");

static inline void syncPsramCache(void *addr, size_t bytes) {
  if (!addr || bytes == 0) return;
  // Align to 64 bytes so esp_cache_msync succeeds on both 32B and 64B S3 D-Cache line configs
  constexpr uintptr_t kCacheLine = 64u;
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

struct DmaChain {
  uint16_t         *buf            = nullptr;
  size_t            cap_words      = 0;
  size_t            len_words      = 0;
  dma_descriptor_t *desc           = nullptr;
  int               max_desc       = 0;
  int               num_desc       = 0;
  uintptr_t         tail_desc_addr = 0;
  bool              in_psram       = false;
};

class HalS3LcdCam final : public ISpwmHal {
 public:
  ~HalS3LcdCam() override { end(); }

  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    if (running_.load(std::memory_order_acquire)) return false;
    cfg_ = cfg;
    encoder_ = &encoder;
    stats_ = DriverStats{};
    isr_eof_cnt_ = 0;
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
    if (dma_chan_) {
      gdma_disconnect(dma_chan_);
      gdma_del_channel(dma_chan_);
      dma_chan_ = nullptr;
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
        if (!encoder.encodeScanRing(sw)) {
          ESP_LOGE(TAG, "Scan ring %d overflow", i);
          return false;
        }
        finalizeChain(scan_[i], sw.count, true);
      }
      return true;
    }

    // Encode inactive scan ring first, splice cleanly to it, then rebuild the old ring
    const int next_scan = 1 - active_scan_;
    sw.reset(scan_[next_scan].buf, scan_[next_scan].cap_words);
    if (!encoder.encodeScanRing(sw)) {
      ESP_LOGE(TAG, "Scan ring %d overflow", next_scan);
      return false;
    }
    finalizeChain(scan_[next_scan], sw.count, true);
    linkChain(scan_[next_scan], &scan_[next_scan].desc[0]);

    armHandoffWait();
    linkChain(scan_[active_scan_], &scan_[next_scan].desc[0]);
    const bool handed_off = waitScanHandoff(next_scan, 100);
    waiting_handoff_.store(false, std::memory_order_release);
    if (!handed_off) {
      stats_.dma_restarts++;
      startDma(&scan_[next_scan].desc[0]);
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
    if (!encoder.encodeFullConfig(sw)) {
      ESP_LOGE(TAG, "Config program buffer overflow");
      return false;
    }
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
    DmaChain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb888(sw, rgb888, true)) {
      ESP_LOGE(TAG, "RGB888 upload buffer overflow");
      return false;
    }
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
    DmaChain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb565(sw, rgb565, true)) {
      ESP_LOGE(TAG, "RGB565 upload buffer overflow");
      return false;
    }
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
      // Wait until GDMA is guaranteed to be looping inside internal-SRAM scan_[]
      waitFreshScanPass(active_scan_, 100);
    }
  }

  void resumeFromFlash() override {
    flash_paused_ = false;
  }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override {
    return bounce_mode_ ? "ESP32-S3 LCD_CAM 16-bit GDMA (SRAM Bounce-Ring)"
                        : "ESP32-S3 LCD_CAM 16-bit GDMA (PSRAM Descriptor-Splice)";
  }

 private:
  bool beginDescriptorSplice(SpwmEncoder &encoder, size_t scan_words, size_t cfg_words, size_t upload_words) {
    if (!allocChain(scan_[0], scan_words, false) ||
        !allocChain(scan_[1], scan_words, false) ||
        !allocChain(cfg_prog_, cfg_words, true) ||
        !allocChain(upload_[0], upload_words, true) ||
        !allocChain(upload_[1], upload_words, true)) {
      ESP_LOGE(TAG, "DMA buffer allocation failed (scan=%u w, upload=%u w, psram=1)",
               static_cast<unsigned>(scan_words), static_cast<unsigned>(upload_words));
      end();
      return false;
    }

    eof_sem_ = xSemaphoreCreateBinary();
    if (!eof_sem_ || !configureHardware(true) || !rebuildScanRing(encoder)) {
      end();
      return false;
    }

    active_scan_ = 0;
    linkChain(scan_[0], &scan_[0].desc[0]);
    if (!startDma(&scan_[0].desc[0])) {
      end();
      return false;
    }

    running_.store(true, std::memory_order_release);
    if (!submitConfigProgram(encoder)) {
      ESP_LOGW(TAG, "Initial S3 config program submission timed out");
    }
    return true;
  }

  bool beginBounceRing(SpwmEncoder &encoder, size_t scan_words) {
    for (uint32_t s = 0; s < kRingSlots; ++s) {
      slot_buf_[s] = static_cast<uint16_t *>(
          heap_caps_aligned_alloc(64, kSlotBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
      slot_desc_[s] = static_cast<dma_descriptor_t *>(
          heap_caps_aligned_alloc(8, sizeof(dma_descriptor_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
      if (!slot_buf_[s] || !slot_desc_[s]) {
        end();
        return false;
      }
      memset(slot_buf_[s], 0, kSlotBytes);
      memset(slot_desc_[s], 0, sizeof(dma_descriptor_t));
      stats_.sram_bytes_used += kSlotBytes + sizeof(dma_descriptor_t);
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
      slot_desc_[s]->dw0.size = kSlotBytes;
      slot_desc_[s]->dw0.length = kSlotBytes;
      slot_desc_[s]->dw0.err_eof = 0;
      slot_desc_[s]->dw0.suc_eof = 1;
      slot_desc_[s]->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
      slot_desc_[s]->buffer = reinterpret_cast<uint8_t *>(slot_buf_[s]);
      slot_desc_[s]->next = slot_desc_[(s + 1) % kRingSlots];
    }

    if (!configureHardware(false)) {
      end();
      return false;
    }

    running_.store(true, std::memory_order_release);
    const BaseType_t core_id = (portNUM_PROCESSORS > 1) ? 1 : 0;
    if (xTaskCreatePinnedToCore(&HalS3LcdCam::refreshTaskTrampoline, "spwm_s3_ring",
                                4096, this, configMAX_PRIORITIES - 2, &refresh_task_, core_id) != pdPASS) {
      ESP_LOGE(TAG, "Failed to create S3 bounce-ring refresh task");
      end();
      return false;
    }

    if (!startDma(slot_desc_[0])) {
      end();
      return false;
    }
    if (!submitConfigProgram(encoder)) {
      ESP_LOGW(TAG, "Initial S3 bounce-ring config submission failed or timed out");
    }
    return true;
  }

  bool allocChain(DmaChain &c, size_t words, bool psram) {
    c.in_psram = psram;
    const size_t raw_bytes = (words + 64u) * sizeof(uint16_t);
    const size_t bytes = (raw_bytes + 63u) & ~static_cast<size_t>(63u);
    c.cap_words = bytes / sizeof(uint16_t);

    const uint32_t caps = psram ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                : (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    c.buf = static_cast<uint16_t *>(heap_caps_aligned_alloc(64, bytes, caps));
    if (!c.buf) return false;
    memset(c.buf, 0, bytes);

    c.max_desc = static_cast<int>((bytes + kDescBytes - 1u) / kDescBytes) + 2;
    c.desc = static_cast<dma_descriptor_t *>(
        heap_caps_aligned_alloc(8, c.max_desc * sizeof(dma_descriptor_t),
                                MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (!c.desc) {
      heap_caps_free(c.buf);
      c.buf = nullptr;
      return false;
    }
    memset(c.desc, 0, c.max_desc * sizeof(dma_descriptor_t));

    if (psram) {
      stats_.psram_bytes_used += static_cast<uint32_t>(bytes);
    } else {
      stats_.sram_bytes_used += static_cast<uint32_t>(bytes);
    }
    stats_.sram_bytes_used += static_cast<uint32_t>(c.max_desc * sizeof(dma_descriptor_t));
    return true;
  }

  void freeChain(DmaChain &c) {
    if (c.buf) heap_caps_free(c.buf);
    if (c.desc) heap_caps_free(c.desc);
    c = DmaChain{};
  }

  void finalizeChain(DmaChain &c, size_t words, bool mark_tail_eof) {
    // Pad to 32-word (64-byte) multiple for PSRAM EDMA & 64B D-Cache line alignment
    while ((words % 32u) != 0 && words < c.cap_words) {
      c.buf[words] = (words > 0) ? c.buf[words - 1] : 0;
      ++words;
    }
    c.len_words = words;
    const size_t total_bytes = words * sizeof(uint16_t);
    size_t off = 0;
    int idx = 0;
    while (off < total_bytes && idx < c.max_desc) {
      const size_t chunk = (total_bytes - off > kDescBytes) ? kDescBytes : (total_bytes - off);
      c.desc[idx].dw0.size = chunk;
      c.desc[idx].dw0.length = chunk;
      c.desc[idx].dw0.err_eof = 0;
      c.desc[idx].dw0.suc_eof = 0;
      c.desc[idx].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
      c.desc[idx].buffer = reinterpret_cast<uint8_t *>(c.buf) + off;
      c.desc[idx].next = &c.desc[idx + 1];
      off += chunk;
      ++idx;
    }
    c.num_desc = idx;
    if (idx > 0) {
      c.desc[idx - 1].dw0.suc_eof = mark_tail_eof ? 1 : 0;
      c.desc[idx - 1].next = nullptr;
      c.tail_desc_addr = reinterpret_cast<uintptr_t>(&c.desc[idx - 1]);
    } else {
      c.tail_desc_addr = 0;
    }
    if (c.in_psram && total_bytes > 0) {
      syncPsramCache(c.buf, total_bytes);
    }
  }

  static inline void linkChain(DmaChain &from, dma_descriptor_t *target) {
    if (from.num_desc > 0) {
      __atomic_store_n(&from.desc[from.num_desc - 1].next, target, __ATOMIC_RELEASE);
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
    static_cast<HalS3LcdCam *>(arg)->refreshLoop();
    vTaskDelete(nullptr);
  }

  void refreshLoop() {
    uint32_t next_fill_slot = 0;
    uint32_t last_seen_eof = 0;
    while (running_.load(std::memory_order_acquire)) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
      const uint32_t cur_eof = isr_eof_cnt_;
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

  static bool IRAM_ATTR onTxEof(gdma_channel_handle_t, gdma_event_data_t *evt, void *arg) {
    auto *self = static_cast<HalS3LcdCam *>(arg);
    self->stats_.scan_eofs++;
    self->isr_eof_cnt_++;
    BaseType_t woken = pdFALSE;
    if (self->bounce_mode_) {
      if (self->refresh_task_) {
        vTaskNotifyGiveFromISR(self->refresh_task_, &woken);
      }
      return woken == pdTRUE;
    }

    const uintptr_t addr = static_cast<uintptr_t>(evt->tx_eof_desc_addr);
    for (int i = 0; i < 2; ++i) {
      if (self->scan_[i].num_desc > 0 && addr == self->scan_[i].tail_desc_addr) {
        self->observed_scan_.store(i, std::memory_order_release);
        if (self->waiting_handoff_.load(std::memory_order_acquire) && self->eof_sem_) {
          xSemaphoreGiveFromISR(self->eof_sem_, &woken);
          return woken == pdTRUE;
        }
      }
    }
    return false;
  }

  static void initGpioOut(int8_t pin, uint32_t signal_idx, bool out_inv) {
    if (pin < 0) return;
    const auto gpio = static_cast<gpio_num_t>(pin);
    gpio_reset_pin(gpio);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    gpio_set_drive_capability(gpio, GPIO_DRIVE_CAP_3);
    esp_rom_gpio_connect_out_signal(pin, signal_idx, out_inv, false);
  }

  bool configureHardware(bool use_psram) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    SYSTEM.perip_clk_en1.lcd_cam_clk_en = 1;
    SYSTEM.perip_rst_en1.lcd_cam_rst = 1;
    SYSTEM.perip_rst_en1.lcd_cam_rst = 0;
#else
    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    periph_module_reset(PERIPH_LCD_CAM_MODULE);
#endif

    // Reset LCD TX bus state machine before configuring clocks/registers
    LCD_CAM.lcd_user.lcd_reset = 1;
    esp_rom_delay_us(100);

    // Configure PLL_F160M clock divider -> bus_freq_hz (default 10 Mwords/s = 160 / 16).
    // Cap PSRAM EDMA rate to <= 13.3 MHz (div_num >= 12) to prevent FIFO underflows.
    uint32_t target_hz = cfg_.bus_freq_hz;
    if (target_hz < 1000000u) target_hz = 1000000u;
    if (target_hz > 20000000u) target_hz = 20000000u;
    uint32_t div_num = (160000000u + target_hz / 2u) / target_hz;
    const uint32_t min_div = use_psram ? 12u : 8u;
    if (div_num < min_div) div_num = min_div;
    if (div_num > 255u) div_num = 255u;

    LCD_CAM.lcd_clock.val = 0;
    LCD_CAM.lcd_clock.lcd_clk_sel = 3;          // PLL_F160M_CLK (160 MHz)
    LCD_CAM.lcd_clock.lcd_clkm_div_num = div_num;
    LCD_CAM.lcd_clock.lcd_clkm_div_a = 1;
    LCD_CAM.lcd_clock.lcd_clkm_div_b = 0;
    LCD_CAM.lcd_clock.lcd_clkcnt_n = 1;         // Must never be 0
    LCD_CAM.lcd_clock.lcd_clk_equ_sysclk = 1;   // PCLK = LCD_CLK / 1
    LCD_CAM.lcd_clock.lcd_ck_idle_edge = 0;
    LCD_CAM.lcd_clock.lcd_ck_out_edge = 0;      // Keep 0; GPIO matrix handles invert_clk once
    LCD_CAM.lcd_clock.clk_en = 1;               // Ungate LCD_CAM module clock!

    LCD_CAM.lcd_ctrl.val = 0;                   // i8080 continuous mode (lcd_rgb_mode_en = 0)
    LCD_CAM.lcd_ctrl1.val = 0;
    LCD_CAM.lcd_ctrl2.val = 0;
    LCD_CAM.lcd_rgb_yuv.val = 0;                // Bypass RGB/YUV converter
    LCD_CAM.lcd_misc.val = 0;
    LCD_CAM.lcd_misc.lcd_next_frame_en = 0;
    LCD_CAM.lcd_misc.lcd_bk_en = 1;
    LCD_CAM.lcd_data_dout_mode.val = 0;         // Zero data output delay

    // Initial dummy cycles are required on ESP32-S3 LCD_CAM so lcd_start reliably triggers GDMA
    LCD_CAM.lcd_user.val = 0;
    LCD_CAM.lcd_user.lcd_2byte_en = 1;          // 16-bit parallel data bus
    LCD_CAM.lcd_user.lcd_always_out_en = 1;     // Continuous streaming until DMA stops
    LCD_CAM.lcd_user.lcd_8bits_order = 0;
    LCD_CAM.lcd_user.lcd_byte_order = 0;
    LCD_CAM.lcd_user.lcd_bit_order = 0;
    LCD_CAM.lcd_user.lcd_dummy = 1;
    LCD_CAM.lcd_user.lcd_dummy_cyclelen = 1;    // 2 dummy clock cycles (1 + 1)
    LCD_CAM.lcd_user.lcd_cmd = 0;
    LCD_CAM.lcd_user.lcd_dout = 1;
    LCD_CAM.lcd_user.lcd_update = 1;

    // Route 16 parallel bus signals via GPIO matrix
    const int8_t data_pins[16] = {
        cfg_.pins.r1, cfg_.pins.g1, cfg_.pins.b1,
        cfg_.pins.r2, cfg_.pins.g2, cfg_.pins.b2,
        cfg_.pins.a,  cfg_.pins.b,  cfg_.pins.c, cfg_.pins.d, cfg_.pins.e,
        cfg_.pins.lat, cfg_.pins.oe,
        (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) ? cfg_.pins.clk : static_cast<int8_t>(-1),
        cfg_.pins.dbg, -1
    };

    for (int i = 0; i < 16; ++i) {
      initGpioOut(data_pins[i], LCD_DATA_OUT0_IDX + i, false);
    }

    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      initGpioOut(cfg_.pins.clk, LCD_PCLK_IDX, cfg_.invert_clk);
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    gdma_channel_alloc_config_t chan_cfg = {};
    if (use_psram) {
      chan_cfg.flags.isr_cache_safe = 1;
    }
    if (gdma_new_ahb_channel(&chan_cfg, &dma_chan_, nullptr) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate AHB GDMA TX channel");
      return false;
    }
#elif ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    gdma_channel_alloc_config_t chan_cfg = {};
    chan_cfg.direction = GDMA_CHANNEL_DIRECTION_TX;
    if (use_psram) {
      chan_cfg.flags.isr_cache_safe = 1;
    }
    if (gdma_new_ahb_channel(&chan_cfg, &dma_chan_) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate AHB GDMA TX channel");
      return false;
    }
#else
    gdma_channel_alloc_config_t chan_cfg = {};
    chan_cfg.direction = GDMA_CHANNEL_DIRECTION_TX;
    if (gdma_new_channel(&chan_cfg, &dma_chan_) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate GDMA TX channel");
      return false;
    }
#endif

    if (gdma_connect(dma_chan_, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0)) != ESP_OK) {
      return false;
    }

    gdma_strategy_config_t strategy_cfg = {};
    strategy_cfg.owner_check = false;
    strategy_cfg.auto_update_desc = false;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    strategy_cfg.eof_till_data_popped = true;
#endif
    gdma_apply_strategy(dma_chan_, &strategy_cfg);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    gdma_transfer_config_t transfer_cfg = {};
    transfer_cfg.max_data_burst_size = use_psram ? 64 : 32;
    transfer_cfg.access_ext_mem = use_psram;
    if (gdma_config_transfer(dma_chan_, &transfer_cfg) != ESP_OK) {
      return false;
    }
#else
    gdma_transfer_ability_t ability = {};
    ability.sram_trans_align = 32;
    ability.psram_trans_align = 64;
    gdma_set_transfer_ability(dma_chan_, &ability);
#endif

    gdma_tx_event_callbacks_t cbs = {};
    cbs.on_trans_eof = &HalS3LcdCam::onTxEof;
    if (gdma_register_tx_event_callbacks(dma_chan_, &cbs, this) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to register GDMA TX EOF callback");
      return false;
    }
    return true;
  }

  bool startDma(dma_descriptor_t *head) {
    LCD_CAM.lcd_user.lcd_start = 0;
    LCD_CAM.lcd_user.lcd_update = 1;
    gdma_stop(dma_chan_);
    gdma_reset(dma_chan_);

    // Reset LCD_CAM state machine + async FIFO so stalled PSRAM transfers recover cleanly
    LCD_CAM.lcd_user.lcd_reset = 1;
    LCD_CAM.lcd_misc.lcd_afifo_reset = 1;
    LCD_CAM.lcd_user.lcd_2byte_en = 1;
    LCD_CAM.lcd_user.lcd_always_out_en = 1;
    LCD_CAM.lcd_user.lcd_dummy = 1;
    LCD_CAM.lcd_user.lcd_dummy_cyclelen = 1;
    LCD_CAM.lcd_user.lcd_cmd = 0;
    LCD_CAM.lcd_user.lcd_dout = 1;
    LCD_CAM.lcd_user.lcd_update = 1;

    if (gdma_start(dma_chan_, reinterpret_cast<intptr_t>(head)) != ESP_OK) {
      return false;
    }
    esp_rom_delay_us(50);
    LCD_CAM.lcd_user.lcd_start = 1;
    return true;
  }

  void stopDma() {
    LCD_CAM.lcd_user.lcd_start = 0;
    LCD_CAM.lcd_user.lcd_reset = 1;
    LCD_CAM.lcd_user.lcd_update = 1;
    if (dma_chan_) {
      gdma_stop(dma_chan_);
      gdma_reset(dma_chan_);
    }
  }

  void armHandoffWait() {
    observed_scan_.store(-1, std::memory_order_release);
    waiting_handoff_.store(true, std::memory_order_release);
    if (eof_sem_) {
      while (xSemaphoreTake(eof_sem_, 0) == pdTRUE) {}
    }
  }

  bool spliceAndWait(DmaChain &prog, uint32_t timeout_ms) {
    const int target_scan = 1 - active_scan_;
    // Ensure target_scan loops on itself BEFORE publishing cross-links
    linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
    linkChain(prog, &scan_[target_scan].desc[0]);

    armHandoffWait();

    // Atomic descriptor splice: active_scan tail -> prog head
    linkChain(scan_[active_scan_], &prog.desc[0]);

    const bool ok = waitScanHandoff(target_scan, timeout_ms);
    waiting_handoff_.store(false, std::memory_order_release);

    if (!ok) {
      // Self-heal stalled PSRAM DMA by restarting cleanly on target_scan
      ESP_LOGW(TAG, "S3 GDMA handoff timeout; restarting scan ring");
      stats_.dma_restarts++;
      linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
      startDma(&scan_[target_scan].desc[0]);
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

  PanelConfig            cfg_{};
  DriverStats            stats_{};
  SpwmEncoder           *encoder_ = nullptr;
  DmaChain               scan_[2]{};
  DmaChain               upload_[2]{};
  DmaChain               cfg_prog_{};
  uint16_t              *slot_buf_[kRingSlots]{};
  dma_descriptor_t      *slot_desc_[kRingSlots]{};
  uint16_t              *scan_template_ = nullptr;
  size_t                 scan_template_cap_ = 0;
  size_t                 scan_template_len_ = 0;
  size_t                 scan_cursor_ = 0;
  uint16_t              *fb_snapshot_ = nullptr;
  size_t                 fb_snapshot_px_ = 0;
  size_t                 upload_total_clks_ = 0;
  size_t                 upload_clk_cursor_ = 0;
  uint16_t              *pending_cfg_buf_ = nullptr;
  size_t                 pending_cfg_len_ = 0;
  size_t                 pending_cfg_cursor_ = 0;
  portMUX_TYPE           cfg_mux_ = portMUX_INITIALIZER_UNLOCKED;
  gdma_channel_handle_t  dma_chan_ = nullptr;
  SemaphoreHandle_t      eof_sem_  = nullptr;
  TaskHandle_t           refresh_task_ = nullptr;
  volatile uint32_t      isr_eof_cnt_ = 0;
  int                    active_scan_ = 0;
  int                    next_upload_ = 0;
  bool                   use_psram_ = false;
  bool                   bounce_mode_ = false;
  volatile bool          flash_paused_ = false;
  std::atomic<bool>      running_{false};
  std::atomic<bool>      waiting_handoff_{false};
  std::atomic<int>       observed_scan_{-1};
  std::atomic<bool>      upload_pending_{false};
  std::atomic<bool>      cfg_pending_{false};
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalS3LcdCam();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32S3
