// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S3 16-bit Parallel LCD_CAM + AHB-GDMA Descriptor-Splice HAL.
//
// Architecture:
//   - Single 16-bit i8080 parallel bus drives all 14 HUB75E signals (6 RGB, 5 A..E,
//     LAT, OE, and software-shaped CLK on bit 13, or hardware PCLK on pin_wr).
//   - Two identical internal-SRAM scan rings (scan_[0], scan_[1]) loop in hardware
//     with 0% CPU and zero PSRAM traffic (immune to Wi-Fi/TLS/flash stalls).
//   - Two double-buffered PSRAM upload programs (prog_[0], prog_[1]) hold full
//     frame uploads; on submit, the inactive program is encoded, cache-flushed
//     via esp_cache_msync(), linked to the opposite scan ring, and atomically
//     spliced into the active scan ring's tail descriptor so handoff occurs
//     tear-free and phase-locked at the exact end of a scan pass.

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_cache.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_private/gdma.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <hal/dma_types.h>
#include <hal/gdma_ll.h>
#include <hal/gpio_ll.h>
#include <soc/gdma_struct.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_struct.h>

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_s3";
constexpr size_t kDescBytes = 4032; // 63 * 64B (aligned to 64B PSRAM EDMA burst, <= 4095B)

struct DmaChain {
  uint16_t         *buf      = nullptr;
  size_t            cap_words = 0;
  size_t            len_words = 0;
  dma_descriptor_t *desc     = nullptr;
  int               max_desc = 0;
  int               num_desc = 0;
  bool              in_psram = false;
};

class HalS3LcdCam final : public ISpwmHal {
 public:
  ~HalS3LcdCam() override { end(); }

  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    if (running_) return false;
    cfg_ = cfg;
    stats_ = DriverStats{};

    const size_t scan_words   = encoder.estimateScanRingWords();
    const size_t cfg_words    = encoder.estimateConfigProgramWords();
    const size_t upload_words = encoder.estimateUploadProgramWords(true);

    // Check if PSRAM is available for upload programs; fall back to internal SRAM if small enough.
    const bool use_psram = (cfg_.transport != TransportMode::SRAM_BOUNCE_RING) &&
                           (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) >
                            (upload_words * 2u + cfg_words) * 2u + 65536u);

    if (!allocChain(scan_[0], scan_words, false) ||
        !allocChain(scan_[1], scan_words, false) ||
        !allocChain(cfg_prog_, cfg_words, use_psram) ||
        !allocChain(upload_[0], upload_words, use_psram) ||
        !allocChain(upload_[1], upload_words, use_psram)) {
      ESP_LOGE(TAG, "DMA buffer allocation failed (scan=%u w, upload=%u w, psram=%d)",
               (unsigned)scan_words, (unsigned)upload_words, (int)use_psram);
      end();
      return false;
    }

    eof_sem_ = xSemaphoreCreateBinary();
    if (!eof_sem_) {
      end();
      return false;
    }

    if (!configureHardware()) {
      end();
      return false;
    }

    if (!rebuildScanRing(encoder)) {
      end();
      return false;
    }

    // Start autonomous idle scan on scan_[0]
    active_scan_ = 0;
    linkChain(scan_[0], &scan_[0].desc[0]);
    if (!startDma(&scan_[0].desc[0])) {
      end();
      return false;
    }

    running_ = true;
    // Send initial chip configuration sequence
    submitConfigProgram(encoder);
    return true;
  }

  void end() override {
    running_ = false;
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
    freeChain(scan_[0]);
    freeChain(scan_[1]);
    freeChain(cfg_prog_);
    freeChain(upload_[0]);
    freeChain(upload_[1]);
  }

  bool rebuildScanRing(SpwmEncoder &encoder) override {
    StreamWriter sw;
    for (int i = 0; i < 2; ++i) {
      sw.reset(scan_[i].buf, scan_[i].cap_words);
      if (!encoder.encodeScanRing(sw)) {
        ESP_LOGE(TAG, "Scan ring %d overflow", i);
        return false;
      }
      finalizeChain(scan_[i], sw.count, true);
    }
    if (running_) {
      // Splice cleanly to the newly encoded opposite scan ring
      const int next_scan = 1 - active_scan_;
      linkChain(scan_[next_scan], &scan_[next_scan].desc[0]);
      linkChain(scan_[active_scan_], &scan_[next_scan].desc[0]);
      waitScanHandoff(next_scan, 100);
      active_scan_ = next_scan;
    }
    return true;
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    if (!running_ || flash_paused_) return false;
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
    if (!running_ || flash_paused_ || !rgb888) return false;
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
    if (!running_ || flash_paused_ || !rgb565) return false;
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
    if (!running_) return true;
    return waitScanHandoff(active_scan_, timeout_ms);
  }

  void pauseForFlash() override {
    if (!running_) return;
    flash_paused_ = true;
    // Wait until DMA is guaranteed to be looping inside internal-SRAM scan_[]
    waitScanHandoff(active_scan_, 100);
  }

  void resumeFromFlash() override {
    flash_paused_ = false;
  }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override { return "ESP32-S3 LCD_CAM 16-bit GDMA (Descriptor-Splice)"; }

 private:
  bool allocChain(DmaChain &c, size_t words, bool psram) {
    c.cap_words = words;
    c.in_psram = psram;
    const size_t bytes = (words + 64u) * sizeof(uint16_t);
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
    // Pad to 32-word (64-byte) multiple for PSRAM EDMA alignment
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
    }
    if (c.in_psram && total_bytes > 0) {
      esp_cache_msync(c.buf, total_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    }
  }

  static inline void linkChain(DmaChain &from, dma_descriptor_t *target) {
    if (from.num_desc > 0) {
      from.desc[from.num_desc - 1].next = target;
    }
  }

  static bool IRAM_ATTR onTxEof(gdma_channel_handle_t, gdma_event_data_t *evt, void *arg) {
    auto *self = static_cast<HalS3LcdCam *>(arg);
    self->stats_.scan_eofs++;
    const uintptr_t addr = evt->tx_eof_desc_addr;
    for (int i = 0; i < 2; ++i) {
      if (self->scan_[i].num_desc > 0 &&
          addr == reinterpret_cast<uintptr_t>(&self->scan_[i].desc[self->scan_[i].num_desc - 1])) {
        self->observed_scan_.store(i, std::memory_order_release);
        if (self->waiting_handoff_.load(std::memory_order_acquire) && self->eof_sem_) {
          BaseType_t woken = pdFALSE;
          xSemaphoreGiveFromISR(self->eof_sem_, &woken);
          return woken == pdTRUE;
        }
      }
    }
    return false;
  }

  bool configureHardware() {
    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    periph_module_reset(PERIPH_LCD_CAM_MODULE);

    // Configure PLL_160M clock divider -> bus_freq_hz (default 10 Mwords/s = 160 / 16)
    uint32_t target_hz = cfg_.bus_freq_hz;
    if (target_hz < 1000000u) target_hz = 1000000u;
    if (target_hz > 20000000u) target_hz = 20000000u;
    uint32_t div_num = (160000000u + target_hz / 2u) / target_hz;
    if (div_num < 8u) div_num = 8u;
    if (div_num > 255u) div_num = 255u;

    LCD_CAM.lcd_clock.val = 0;
    LCD_CAM.lcd_clock.lcd_clk_sel = 3;          // PLL_160M
    LCD_CAM.lcd_clock.lcd_clkm_div_num = div_num;
    LCD_CAM.lcd_clock.lcd_clkm_div_a = 1;
    LCD_CAM.lcd_clock.lcd_clkm_div_b = 0;
    LCD_CAM.lcd_clock.lcd_clkcnt_n = 1;         // PCLK = lcd_clk / 2 if used
    LCD_CAM.lcd_clock.lcd_clk_equ_sysclk = 1;   // 1 word per lcd_clk cycle
    LCD_CAM.lcd_clock.lcd_ck_idle_edge = 0;
    LCD_CAM.lcd_clock.lcd_ck_out_edge = cfg_.invert_clk ? 1 : 0;

    LCD_CAM.lcd_ctrl.val = 0;
    LCD_CAM.lcd_ctrl1.val = 0;
    LCD_CAM.lcd_ctrl2.val = 0;
    LCD_CAM.lcd_rgb_yuv.val = 0;
    LCD_CAM.lcd_misc.val = 0;
    LCD_CAM.lcd_misc.lcd_bk_en = 1;

    LCD_CAM.lcd_user.val = 0;
    LCD_CAM.lcd_user.lcd_2byte_en = 1;          // 16-bit parallel data bus
    LCD_CAM.lcd_user.lcd_always_out_en = 1;     // Continuous streaming until DMA stops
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
      if (data_pins[i] >= 0) {
        gpio_reset_pin(static_cast<gpio_num_t>(data_pins[i]));
        gpio_set_direction(static_cast<gpio_num_t>(data_pins[i]), GPIO_MODE_OUTPUT);
        gpio_set_drive_capability(static_cast<gpio_num_t>(data_pins[i]), GPIO_DRIVE_CAP_3);
        esp_rom_gpio_connect_out_signal(data_pins[i], LCD_DATA_OUT0_IDX + i, false, false);
      }
    }

    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      gpio_reset_pin(static_cast<gpio_num_t>(cfg_.pins.clk));
      gpio_set_direction(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_MODE_OUTPUT);
      gpio_set_drive_capability(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_DRIVE_CAP_3);
      esp_rom_gpio_connect_out_signal(cfg_.pins.clk, LCD_PCLK_IDX, cfg_.invert_clk, false);
    }

    gdma_channel_alloc_config_t chan_cfg = {};
    chan_cfg.direction = GDMA_CHANNEL_DIRECTION_TX;
    if (gdma_new_ahb_channel(&chan_cfg, &dma_chan_) != ESP_OK) {
      ESP_LOGE(TAG, "Failed to allocate AHB GDMA TX channel");
      return false;
    }
    if (gdma_connect(dma_chan_, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0)) != ESP_OK) {
      return false;
    }
    gdma_transfer_ability_t ability = {
        .sram_trans_align = 4,
        .psram_trans_align = 64,
    };
    gdma_set_transfer_ability(dma_chan_, &ability);

    gdma_tx_event_callbacks_t cbs = {.on_trans_eof = &HalS3LcdCam::onTxEof};
    gdma_register_tx_event_callbacks(dma_chan_, &cbs, this);
    return true;
  }

  bool startDma(dma_descriptor_t *head) {
    LCD_CAM.lcd_user.lcd_start = 0;
    LCD_CAM.lcd_user.lcd_update = 1;
    gdma_stop(dma_chan_);
    gdma_reset(dma_chan_);
    LCD_CAM.lcd_misc.lcd_afifo_reset = 1;
    LCD_CAM.lcd_user.lcd_dout = 1;
    LCD_CAM.lcd_user.lcd_update = 1;

    if (gdma_start(dma_chan_, reinterpret_cast<intptr_t>(head)) != ESP_OK) {
      return false;
    }
    esp_rom_delay_us(2);
    LCD_CAM.lcd_user.lcd_start = 1;
    return true;
  }

  void stopDma() {
    LCD_CAM.lcd_user.lcd_start = 0;
    LCD_CAM.lcd_user.lcd_update = 1;
    if (dma_chan_) {
      gdma_stop(dma_chan_);
      gdma_reset(dma_chan_);
    }
  }

  bool spliceAndWait(DmaChain &prog, uint32_t timeout_ms) {
    const int target_scan = 1 - active_scan_;
    // Ensure target_scan loops on itself once entered
    linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
    // Point program tail to target_scan
    linkChain(prog, &scan_[target_scan].desc[0]);

    observed_scan_.store(-1, std::memory_order_release);
    waiting_handoff_.store(true, std::memory_order_release);
    xSemaphoreTake(eof_sem_, 0); // Clear any stale token

    // Atomic descriptor splice: active_scan tail -> prog head
    linkChain(scan_[active_scan_], &prog.desc[0]);

    const bool ok = waitScanHandoff(target_scan, timeout_ms);
    waiting_handoff_.store(false, std::memory_order_release);

    if (!ok) {
      // Self-heal stalled PSRAM DMA by restarting cleanly on target_scan
      ESP_LOGW(TAG, "DMA handoff timeout; restarting scan ring");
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

  PanelConfig            cfg_{};
  DriverStats            stats_{};
  DmaChain               scan_[2]{};
  DmaChain               upload_[2]{};
  DmaChain               cfg_prog_{};
  gdma_channel_handle_t  dma_chan_ = nullptr;
  SemaphoreHandle_t      eof_sem_  = nullptr;
  int                    active_scan_ = 0;
  int                    next_upload_ = 0;
  bool                   running_ = false;
  volatile bool          flash_paused_ = false;
  std::atomic<bool>      waiting_handoff_{false};
  std::atomic<int>       observed_scan_{-1};
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalS3LcdCam();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32S3
