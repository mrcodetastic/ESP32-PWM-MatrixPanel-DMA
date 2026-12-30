// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S2 16-bit I2S0 LCD-Mode Descriptor-Splice / Bounce-Ring HAL.
//
// Builds on the proven I2S0 LCD-mode + PSRAM EDMA + cache-sync plumbing from
// extras/esp32s2_i2s_24bit_dma_platformio_v2, upgraded to 16-bit descriptor
// splicing for all 14-pin HUB75E S-PWM chips (Groups A, B, and C).

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S2)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_cache.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_intr_alloc.h>
#include <esp_log.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <rom/lldesc.h>
#include <soc/gpio_sig_map.h>
#include <soc/i2s_periph.h>
#include <soc/i2s_reg.h>
#include <soc/i2s_struct.h>

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_s2";
constexpr size_t kDescBytes = 4032; // Aligned to 64B PSRAM EDMA burst, <= 4092B

struct S2Chain {
  uint16_t *buf       = nullptr;
  size_t    cap_words = 0;
  lldesc_t *desc      = nullptr;
  int       max_desc  = 0;
  int       num_desc  = 0;
  bool      in_psram  = false;
};

class HalS2I2s final : public ISpwmHal {
 public:
  ~HalS2I2s() override { end(); }

  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    if (running_) return false;
    cfg_ = cfg;
    stats_ = DriverStats{};

    const size_t scan_words   = encoder.estimateScanRingWords();
    const size_t cfg_words    = encoder.estimateConfigProgramWords();
    const size_t upload_words = encoder.estimateUploadProgramWords(true);
    const bool use_psram = (cfg_.transport != TransportMode::SRAM_BOUNCE_RING) &&
                           (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) >
                            (upload_words * 2u + cfg_words) * 2u + 65536u);

    if (!allocChain(scan_[0], scan_words, false) ||
        !allocChain(scan_[1], scan_words, false) ||
        !allocChain(cfg_prog_, cfg_words, use_psram) ||
        !allocChain(upload_[0], upload_words, use_psram) ||
        !allocChain(upload_[1], upload_words, use_psram)) {
      ESP_LOGE(TAG, "S2 DMA allocation failed");
      end();
      return false;
    }

    eof_sem_ = xSemaphoreCreateBinary();
    if (!eof_sem_ || !configureI2s0(use_psram) || !rebuildScanRing(encoder)) {
      end();
      return false;
    }

    active_scan_ = 0;
    linkChain(scan_[0], &scan_[0].desc[0]);
    startDma(&scan_[0].desc[0]);

    running_ = true;
    submitConfigProgram(encoder);
    return true;
  }

  void end() override {
    running_ = false;
    stopDma();
    if (isr_handle_) {
      esp_intr_free(isr_handle_);
      isr_handle_ = nullptr;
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
      if (!encoder.encodeScanRing(sw)) return false;
      finalizeChain(scan_[i], sw.count, true);
    }
    if (running_) {
      const int next_scan = 1 - active_scan_;
      linkChain(scan_[next_scan], &scan_[next_scan].desc[0]);
      linkChain(scan_[active_scan_], &scan_[next_scan].desc[0]);
      waitScanPass(100);
      active_scan_ = next_scan;
    }
    return true;
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    if (!running_ || flash_paused_) return false;
    StreamWriter sw;
    sw.reset(cfg_prog_.buf, cfg_prog_.cap_words);
    if (!encoder.encodeFullConfig(sw)) return false;
    finalizeChain(cfg_prog_, sw.count, false);
    return spliceAndWait(cfg_prog_, 500);
  }

  bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) override {
    if (!running_ || flash_paused_ || !rgb888) return false;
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
    if (!running_ || flash_paused_ || !rgb565) return false;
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

  bool waitIdle(uint32_t timeout_ms) override { return waitScanPass(timeout_ms); }
  void pauseForFlash() override { flash_paused_ = true; waitScanPass(100); }
  void resumeFromFlash() override { flash_paused_ = false; }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override { return "ESP32-S2 I2S0 16-bit LCD DMA (Descriptor-Splice)"; }

 private:
  bool allocChain(S2Chain &c, size_t words, bool psram) {
    c.cap_words = words;
    c.in_psram = psram;
    const size_t bytes = (words + 64u) * sizeof(uint16_t);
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
    if (psram) stats_.psram_bytes_used += static_cast<uint32_t>(bytes);
    else       stats_.sram_bytes_used  += static_cast<uint32_t>(bytes);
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
    }
    if (c.in_psram && total_bytes > 0) {
      esp_cache_msync(c.buf, total_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    }
  }

  static inline void linkChain(S2Chain &from, lldesc_t *target) {
    if (from.num_desc > 0) from.desc[from.num_desc - 1].qe.stqe_next = target;
  }

  static void IRAM_ATTR i2sIsr(void *arg) {
    auto *self = static_cast<HalS2I2s *>(arg);
    const uint32_t st = I2S0.int_st.val;
    I2S0.int_clr.val = st;
    if (st & I2S_OUT_EOF_INT_ST_M) {
      self->stats_.scan_eofs++;
      self->eof_cnt_++;
      if (self->eof_sem_) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(self->eof_sem_, &woken);
        if (woken) portYIELD_FROM_ISR();
      }
    }
  }

  bool configureI2s0(bool use_psram) {
    periph_module_enable(PERIPH_I2S0_MODULE);
    I2S0.conf.tx_reset = 1; I2S0.conf.tx_reset = 0;
    I2S0.conf.tx_fifo_reset = 1; I2S0.conf.tx_fifo_reset = 0;
    I2S0.lc_conf.out_rst = 1; I2S0.lc_conf.out_rst = 0;

    I2S0.conf2.val = 0;
    I2S0.conf2.lcd_en = 1;
    I2S0.conf.tx_dma_equal = 1;
    I2S0.sample_rate_conf.tx_bits_mod = 16;
    I2S0.sample_rate_conf.tx_bck_div_num = 2;

    // Cap S2 PSRAM bus speed cleanly to avoid EDMA stalls
    uint32_t target_hz = cfg_.bus_freq_hz;
    if (use_psram && target_hz > 5000000u) target_hz = 5000000u;
    if (target_hz < 1000000u) target_hz = 1000000u;
    uint32_t div_num = (160000000u / 4u + target_hz / 2u) / target_hz;
    if (div_num < 4u) div_num = 4u;

    I2S0.clkm_conf.val = 0;
    I2S0.clkm_conf.clk_sel = 2; // PLL_160M
    I2S0.clkm_conf.clkm_div_a = 1;
    I2S0.clkm_conf.clkm_div_b = 0;
    I2S0.clkm_conf.clkm_div_num = div_num;

    I2S0.fifo_conf.val = 0;
    I2S0.fifo_conf.tx_fifo_mod = 1;
    I2S0.fifo_conf.dscr_en = 1;
    I2S0.conf_chan.tx_chan_mod = 0;

    I2S0.lc_conf.val = 0;
    I2S0.lc_conf.out_data_burst_en = 1;
    I2S0.lc_conf.outdscr_burst_en = 1;
    I2S0.lc_conf.ext_mem_bk_size = use_psram ? 1 : 0; // 32-byte PSRAM burst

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
        esp_rom_gpio_connect_out_signal(data_pins[i], I2S0O_DATA_OUT8_IDX + i, false, false);
      }
    }
    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      gpio_reset_pin(static_cast<gpio_num_t>(cfg_.pins.clk));
      gpio_set_direction(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_MODE_OUTPUT);
      esp_rom_gpio_connect_out_signal(cfg_.pins.clk, I2S0O_WS_OUT_IDX, !cfg_.invert_clk, false);
    }

    if (esp_intr_alloc(ETS_I2S0_INTR_SOURCE, ESP_INTR_FLAG_IRAM, &HalS2I2s::i2sIsr,
                       this, &isr_handle_) != ESP_OK) {
      return false;
    }
    I2S0.int_clr.val = 0xFFFFFFFFu;
    I2S0.int_ena.out_eof = 1;
    return true;
  }

  void startDma(lldesc_t *head) {
    I2S0.conf.tx_start = 0;
    I2S0.out_link.stop = 1;
    I2S0.out_link.addr = reinterpret_cast<uint32_t>(head);
    I2S0.out_link.start = 1;
    I2S0.conf.tx_start = 1;
  }

  void stopDma() {
    I2S0.conf.tx_start = 0;
    I2S0.out_link.stop = 1;
    I2S0.int_ena.val = 0;
  }

  bool spliceAndWait(S2Chain &prog, uint32_t timeout_ms) {
    const int target_scan = 1 - active_scan_;
    linkChain(scan_[target_scan], &scan_[target_scan].desc[0]);
    linkChain(prog, &scan_[target_scan].desc[0]);

    const uint32_t start_eof = eof_cnt_;
    linkChain(scan_[active_scan_], &prog.desc[0]);

    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (eof_cnt_ < start_eof + 2u) {
      const int64_t rem_us = deadline - esp_timer_get_time();
      if (rem_us <= 0) {
        stats_.dma_restarts++;
        startDma(&scan_[target_scan].desc[0]);
        active_scan_ = target_scan;
        return false;
      }
      xSemaphoreTake(eof_sem_, pdMS_TO_TICKS(5));
    }
    active_scan_ = target_scan;
    return true;
  }

  bool waitScanPass(uint32_t timeout_ms) {
    const uint32_t target = eof_cnt_ + 1u;
    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (eof_cnt_ < target && esp_timer_get_time() < deadline) {
      xSemaphoreTake(eof_sem_, pdMS_TO_TICKS(5));
    }
    return eof_cnt_ >= target;
  }

  PanelConfig       cfg_{};
  DriverStats       stats_{};
  S2Chain           scan_[2]{};
  S2Chain           upload_[2]{};
  S2Chain           cfg_prog_{};
  intr_handle_t     isr_handle_ = nullptr;
  SemaphoreHandle_t eof_sem_ = nullptr;
  volatile uint32_t eof_cnt_ = 0;
  int               active_scan_ = 0;
  int               next_upload_ = 0;
  bool              running_ = false;
  volatile bool     flash_paused_ = false;
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalS2I2s();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32S2
