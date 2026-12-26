// SPDX-License-Identifier: GPL-3.0-or-later
// Classic ESP32 16-bit I2S1 LCD-Mode Multi-Slot Internal-SRAM Bounce-Ring HAL.
//
// Designed for PSRAM-less ESP32-WROOM-32 boards (e.g. ESP32-Trinity + P2.5 FM6373 128x64):
//   - Uses 6 internal-SRAM DMA slots x 4,096 16-bit samples (48 KB total), with
//     no PSRAM required.
//   - Uses hardware I2S1 WS as panel CLK (HARDWARE_PCLK) or embedded bit 13,
//     streaming prebuilt idle scan slices or on-the-fly RGB565 upload slices
//     encoded via SpwmEncoder::encodeUploadSliceRgb565() from a pinned refresh task.

#if defined(CONFIG_IDF_TARGET_ESP32)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_intr_alloc.h>
#include <esp_log.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <rom/lldesc.h>
#include <soc/gpio_sig_map.h>
#include <soc/i2s_reg.h>
#include <soc/i2s_struct.h>

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_esp32";

constexpr uint32_t kRingSlots       = 6;
constexpr uint32_t kSlotSamples     = 2048; // 4,096 bytes per slot -> 24 KB total SRAM ring
constexpr uint32_t kSlotBytes       = kSlotSamples * sizeof(uint16_t);

// Classic ESP32 I2S1 16-bit parallel FIFO swaps adjacent 16-bit halfwords within each 32-bit word.
inline void swapHalfwordsInPlace(uint16_t *buf, size_t count) {
  for (size_t i = 0; i + 1 < count; i += 2) {
    uint16_t tmp = buf[i];
    buf[i] = buf[i + 1];
    buf[i + 1] = tmp;
  }
}

class HalEsp32I2s final : public ISpwmHal {
 public:
  ~HalEsp32I2s() override { end(); }

  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    if (running_) return false;
    cfg_ = cfg;
    encoder_ = &encoder;
    stats_ = DriverStats{};

    // Allocate 6-slot internal-SRAM bounce ring + descriptors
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

    // Pre-build one full idle scan pass in internal SRAM for fast memcpy into ring slots
    const size_t scan_cap = encoder.estimateScanRingWords();
    scan_template_ = static_cast<uint16_t *>(
        heap_caps_calloc(scan_cap, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!scan_template_) {
      end();
      return false;
    }
    scan_template_cap_ = scan_cap;
    stats_.sram_bytes_used += static_cast<uint32_t>(scan_cap * sizeof(uint16_t));

    if (!rebuildScanRing(encoder)) {
      end();
      return false;
    }

    // Link circular ring descriptors (every slot triggers out_eof so refresh task refills behind DMA)
    for (uint32_t s = 0; s < kRingSlots; ++s) {
      fillIdleSlot(s);
      slot_desc_[s]->size = kSlotBytes;
      slot_desc_[s]->length = kSlotBytes;
      slot_desc_[s]->buf = reinterpret_cast<uint8_t *>(slot_buf_[s]);
      slot_desc_[s]->eof = 1;
      slot_desc_[s]->sosf = 0;
      slot_desc_[s]->owner = 1;
      slot_desc_[s]->qe.stqe_next = slot_desc_[(s + 1) % kRingSlots];
    }

    if (!configureI2s1()) {
      end();
      return false;
    }

    running_ = true;
    xTaskCreatePinnedToCore(&HalEsp32I2s::refreshTaskTrampoline, "spwm_i2s_ring",
                            4096, this, configMAX_PRIORITIES - 2, &refresh_task_, 1);

    startI2sDma();
    submitConfigProgram(encoder);
    return true;
  }

  void end() override {
    running_ = false;
    if (refresh_task_) {
      xTaskNotifyGive(refresh_task_);
      vTaskDelay(pdMS_TO_TICKS(20));
      refresh_task_ = nullptr;
    }
    stopI2sDma();
    if (isr_handle_) {
      esp_intr_free(isr_handle_);
      isr_handle_ = nullptr;
    }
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
    sw.reset(scan_template_, scan_template_cap_);
    if (!encoder.encodeScanRing(sw)) return false;
    scan_template_len_ = sw.count;
    return true;
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    if (!running_ || flash_paused_) return false;
    const size_t cap = encoder.estimateConfigProgramWords();
    uint16_t *tmp = static_cast<uint16_t *>(
        heap_caps_calloc(cap, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!tmp) return false;
    StreamWriter sw;
    sw.reset(tmp, cap);
    const bool ok = encoder.encodeFullConfig(sw);
    if (ok) {
      // Queue one-shot config stream into the bounce-ring task
      pending_cfg_buf_ = tmp;
      pending_cfg_len_ = sw.count;
      pending_cfg_cursor_ = 0;
      cfg_pending_.store(true, std::memory_order_release);
      if (refresh_task_) xTaskNotifyGive(refresh_task_);
      const int64_t deadline = esp_timer_get_time() + 500000;
      while (cfg_pending_.load(std::memory_order_acquire) && esp_timer_get_time() < deadline) {
        vTaskDelay(1);
      }
    }
    heap_caps_free(tmp);
    return ok;
  }

  bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) override {
    if (!running_ || !rgb888) return false;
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

  bool submitFrameRgb565(SpwmEncoder &encoder, const uint16_t *rgb565) override {
    if (!running_ || !rgb565) return false;
    const size_t px_count = static_cast<size_t>(cfg_.totalWidth()) * cfg_.totalHeight();
    if (!ensureSnapshot(px_count)) return false;
    memcpy(fb_snapshot_, rgb565, px_count * sizeof(uint16_t));
    return queueSnapshotUpload(encoder);
  }

  bool waitIdle(uint32_t timeout_ms) override {
    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (upload_pending_.load(std::memory_order_acquire) && esp_timer_get_time() < deadline) {
      vTaskDelay(1);
    }
    return !upload_pending_.load(std::memory_order_acquire);
  }

  void pauseForFlash() override { flash_paused_ = true; }
  void resumeFromFlash() override { flash_paused_ = false; }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override { return "Classic ESP32 I2S1 16-bit SRAM Bounce-Ring"; }

 private:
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
    const uint16_t chips = cfg_.chipsPerLane();
    const uint32_t clks_per_ch =
        static_cast<uint32_t>(chips) * encoder.chipSpec().word_bits +
        encoder.chipSpec().post_data_latch_spacer;
    const uint32_t data_clks =
        static_cast<uint32_t>(cfg_.scan_lines) * encoder.chipSpec().channels_per_chip * clks_per_ch;
    const uint32_t pass_clks = encoder.clocksPerScanPass();
    upload_total_clks_ = (pass_clks > 0)
                             ? ((data_clks + encoder.chipSpec().vsync_lat_clks + pass_clks - 1u) / pass_clks) * pass_clks
                             : (data_clks + 16u);
    upload_clk_cursor_ = 0;
    upload_pending_.store(true, std::memory_order_release);
    if (refresh_task_) xTaskNotifyGive(refresh_task_);
    return true;
  }

  void fillIdleSlot(uint32_t slot) {
    uint16_t *dst = slot_buf_[slot];
    if (scan_template_len_ == 0) {
      memset(dst, 0, kSlotBytes);
      return;
    }
    size_t rem = kSlotSamples;
    size_t dst_off = 0;
    while (rem > 0) {
      const size_t avail = scan_template_len_ - scan_cursor_;
      const size_t n = (rem < avail) ? rem : avail;
      memcpy(dst + dst_off, scan_template_ + scan_cursor_, n * sizeof(uint16_t));
      dst_off += n;
      scan_cursor_ = (scan_cursor_ + n) % scan_template_len_;
      rem -= n;
    }
    swapHalfwordsInPlace(dst, kSlotSamples);
  }

  void refillSlot(uint32_t slot) {
    if (cfg_pending_.load(std::memory_order_acquire) && pending_cfg_buf_) {
      uint16_t *dst = slot_buf_[slot];
      const size_t rem = pending_cfg_len_ - pending_cfg_cursor_;
      const size_t n = (rem > kSlotSamples) ? kSlotSamples : rem;
      memcpy(dst, pending_cfg_buf_ + pending_cfg_cursor_, n * sizeof(uint16_t));
      if (n < kSlotSamples) {
        memset(dst + n, 0, (kSlotSamples - n) * sizeof(uint16_t));
      }
      swapHalfwordsInPlace(dst, kSlotSamples);
      pending_cfg_cursor_ += n;
      if (pending_cfg_cursor_ >= pending_cfg_len_) {
        cfg_pending_.store(false, std::memory_order_release);
      }
      return;
    }

    if (upload_pending_.load(std::memory_order_acquire) && fb_snapshot_ && encoder_) {
      const uint8_t wpc = encoder_->wordsPerClock();
      const size_t clks_in_slot = kSlotSamples / wpc;
      const size_t rem = upload_total_clks_ - upload_clk_cursor_;
      const size_t n_clks = (rem > clks_in_slot) ? clks_in_slot : rem;
      encoder_->encodeUploadSliceRgb565(slot_buf_[slot], upload_clk_cursor_, n_clks, fb_snapshot_);
      if (n_clks < clks_in_slot) {
        memset(slot_buf_[slot] + n_clks * wpc, 0, (clks_in_slot - n_clks) * wpc * sizeof(uint16_t));
      }
      swapHalfwordsInPlace(slot_buf_[slot], kSlotSamples);
      upload_clk_cursor_ += n_clks;
      if (upload_clk_cursor_ >= upload_total_clks_) {
        upload_pending_.store(false, std::memory_order_release);
        stats_.frames_uploaded++;
      }
      return;
    }

    fillIdleSlot(slot);
  }

  static void IRAM_ATTR i2sIsr(void *arg) {
    auto *self = static_cast<HalEsp32I2s *>(arg);
    const uint32_t st = I2S1.int_st.val;
    I2S1.int_clr.val = st;
    if (st & I2S_OUT_EOF_INT_ST_M) {
      self->stats_.scan_eofs++;
      self->isr_eof_cnt_++;
      if (self->refresh_task_) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(self->refresh_task_, &woken);
        if (woken) portYIELD_FROM_ISR();
      }
    }
  }

  static void refreshTaskTrampoline(void *arg) {
    static_cast<HalEsp32I2s *>(arg)->refreshLoop();
    vTaskDelete(nullptr);
  }

  void refreshLoop() {
    uint32_t next_fill_slot = 0;
    uint32_t last_seen_eof = 0;
    while (running_) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
      const uint32_t cur_eof = isr_eof_cnt_;
      uint32_t delta = cur_eof - last_seen_eof;
      if (delta >= kRingSlots) {
        stats_.dma_underruns++;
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

  bool configureI2s1() {
    periph_module_enable(PERIPH_I2S1_MODULE);
    I2S1.conf.tx_reset = 1; I2S1.conf.tx_reset = 0;
    I2S1.conf.tx_fifo_reset = 1; I2S1.conf.tx_fifo_reset = 0;
    I2S1.lc_conf.out_rst = 1; I2S1.lc_conf.out_rst = 0;

    I2S1.conf2.val = 0;
    I2S1.conf2.lcd_en = 1;
    I2S1.conf2.lcd_tx_wrx2_en = 0;
    I2S1.conf2.lcd_tx_sdx2_en = 0;

    I2S1.sample_rate_conf.val = 0;
    I2S1.sample_rate_conf.tx_bits_mod = 16;
    I2S1.sample_rate_conf.tx_bck_div_num = 2;

    uint32_t target_hz = cfg_.bus_freq_hz;
    if (target_hz < 1000000u) target_hz = 1000000u;
    if (target_hz > 16000000u) target_hz = 16000000u;
    uint32_t div_num = (80000000u / 2u + target_hz / 2u) / target_hz;
    if (div_num < 2u) div_num = 2u;

    I2S1.clkm_conf.val = 0;
    I2S1.clkm_conf.clka_en = 0;
    I2S1.clkm_conf.clkm_div_a = 1;
    I2S1.clkm_conf.clkm_div_b = 0;
    I2S1.clkm_conf.clkm_div_num = div_num;

    I2S1.fifo_conf.val = 0;
    I2S1.fifo_conf.tx_fifo_mod = 1;
    I2S1.fifo_conf.tx_data_num = 32;
    I2S1.fifo_conf.dscr_en = 1;

    I2S1.conf_chan.val = 0;
    I2S1.conf_chan.tx_chan_mod = 1;

    const int8_t data_pins[16] = {
        cfg_.pins.r1, cfg_.pins.g1, cfg_.pins.b1,
        cfg_.pins.r2, cfg_.pins.g2, cfg_.pins.b2,
        cfg_.pins.a,  cfg_.pins.b,  cfg_.pins.c, cfg_.pins.d, cfg_.pins.e,
        cfg_.pins.lat, cfg_.pins.oe,
        (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) ? cfg_.pins.clk : static_cast<int8_t>(-1),
        cfg_.pins.dbg, -1
    };

    for (int i = 0; i < 16; ++i) {
      if (data_pins[i] >= 0) {
        gpio_reset_pin(static_cast<gpio_num_t>(data_pins[i]));
        gpio_set_direction(static_cast<gpio_num_t>(data_pins[i]), GPIO_MODE_OUTPUT);
        esp_rom_gpio_connect_out_signal(data_pins[i], I2S1O_DATA_OUT8_IDX + i, false, false);
      }
    }
    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      gpio_reset_pin(static_cast<gpio_num_t>(cfg_.pins.clk));
      gpio_set_direction(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_MODE_OUTPUT);
      esp_rom_gpio_connect_out_signal(cfg_.pins.clk, I2S1O_WS_OUT_IDX, !cfg_.invert_clk, false);
    }

    if (esp_intr_alloc(ETS_I2S1_INTR_SOURCE, ESP_INTR_FLAG_IRAM, &HalEsp32I2s::i2sIsr,
                       this, &isr_handle_) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate I2S1 ISR");
      return false;
    }
    I2S1.int_ena.val = 0;
    I2S1.int_clr.val = 0xFFFFFFFFu;
    I2S1.int_ena.out_eof = 1;
    return true;
  }

  void startI2sDma() {
    I2S1.lc_conf.val = I2S_OUT_DATA_BURST_EN | I2S_OUTDSCR_BURST_EN;
    I2S1.out_link.addr = reinterpret_cast<uint32_t>(slot_desc_[0]);
    I2S1.out_link.start = 1;
    I2S1.conf.tx_start = 1;
  }

  void stopI2sDma() {
    I2S1.conf.tx_start = 0;
    I2S1.out_link.stop = 1;
    I2S1.int_ena.val = 0;
  }

  PanelConfig       cfg_{};
  DriverStats       stats_{};
  SpwmEncoder      *encoder_ = nullptr;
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
  intr_handle_t     isr_handle_ = nullptr;
  TaskHandle_t      refresh_task_ = nullptr;
  volatile uint32_t isr_eof_cnt_ = 0;
  volatile bool     flash_paused_ = false;
  bool              running_ = false;
  std::atomic<bool> upload_pending_{false};
  std::atomic<bool> cfg_pending_{false};
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalEsp32I2s();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32
