// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-P4 16-bit PARLIO TX + AXI-GDMA Descriptor-Splice HAL.
//
// Architecture:
//   - Uses ESP32-P4's PARLIO0 TX unit in 16-bit parallel mode fed by an AXI-GDMA
//     channel and `gdma_link_list` descriptors.
//   - Two internal-SRAM scan rings (scan_[0], scan_[1]) loop autonomously at 0% CPU.
//   - Double-buffered PSRAM upload programs (upload_[0], upload_[1]) are cache-flushed
//     with esp_cache_msync() and spliced atomically at the end of a scan pass via
//     gdma_link_concat() / uncached descriptor links.

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32P4)

#include "spwm_hal.h"

#include <string.h>
#include <atomic>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_cache.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_private/esp_clk_tree_common.h>
#include <esp_private/gdma.h>
#include <esp_private/gdma_link.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <hal/dma_types.h>
#include <hal/parlio_hal.h>
#include <hal/parlio_ll.h>
#include <hal/parlio_types.h>
#include <soc/parlio_periph.h>

namespace spwm {
namespace {

static const char *const TAG = "spwm_hal_p4";
constexpr size_t kAlignBytes = 64;
constexpr size_t kNodeBytes  = 4096 - kAlignBytes; // 4032 bytes per AXI-GDMA node

struct P4Chain {
  uint16_t               *buf       = nullptr;
  size_t                  cap_words = 0;
  size_t                  len_words = 0;
  gdma_link_list_handle_t link      = nullptr;
  uint32_t                max_items = 0;
  int                     end_idx   = 0;
  uintptr_t               eof_addr  = 0;
  bool                    in_psram  = false;
};

class HalP4Parlio final : public ISpwmHal {
 public:
  ~HalP4Parlio() override { end(); }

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
      ESP_LOGE(TAG, "P4 DMA buffer allocation failed");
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

    active_scan_ = 0;
    if (!startChain(scan_[0])) {
      end();
      return false;
    }

    running_ = true;
    submitConfigProgram(encoder);
    return true;
  }

  void end() override {
    running_ = false;
    haltHardware();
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
    if (periph_inited_) {
      parlio_hal_deinit(&parlio_hal_);
      PERIPH_RCC_ATOMIC() { parlio_ll_enable_bus_clock(0, false); }
      periph_inited_ = false;
    }
  }

  bool rebuildScanRing(SpwmEncoder &encoder) override {
    StreamWriter sw;
    if (!running_) {
      for (int i = 0; i < 2; ++i) {
        sw.reset(scan_[i].buf, scan_[i].cap_words);
        if (!encoder.encodeScanRing(sw)) return false;
        if (!mountChain(scan_[i], sw.count, true, true)) return false;
      }
      return true;
    }

    // Rebuild inactive scan ring first, splice & hand off to it, then rebuild the old ring
    const int next_scan = 1 - active_scan_;
    sw.reset(scan_[next_scan].buf, scan_[next_scan].cap_words);
    if (!encoder.encodeScanRing(sw)) return false;
    if (!mountChain(scan_[next_scan], sw.count, true, true)) return false;

    armHandoffWait();
    gdma_link_concat(scan_[active_scan_].link, scan_[active_scan_].end_idx,
                     scan_[next_scan].link, 0);
    const bool handed_off = waitScanHandoff(next_scan, 100);
    waiting_handoff_.store(false, std::memory_order_release);
    if (!handed_off) {
      stats_.dma_restarts++;
      startChain(scan_[next_scan]);
    }
    const int prev_scan = active_scan_;
    active_scan_ = next_scan;

    sw.reset(scan_[prev_scan].buf, scan_[prev_scan].cap_words);
    if (!encoder.encodeScanRing(sw)) return false;
    return mountChain(scan_[prev_scan], sw.count, true, true);
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    if (!running_ || flash_paused_) return false;
    StreamWriter sw;
    sw.reset(cfg_prog_.buf, cfg_prog_.cap_words);
    if (!encoder.encodeFullConfig(sw)) return false;
    if (!mountChain(cfg_prog_, sw.count, false, false)) return false;
    return spliceAndWait(cfg_prog_, 500);
  }

  bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) override {
    if (!running_ || flash_paused_ || !rgb888) return false;
    const int64_t t0 = esp_timer_get_time();
    P4Chain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb888(sw, rgb888, true)) return false;
    if (!mountChain(prog, sw.count, false, false)) return false;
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
    P4Chain &prog = upload_[next_upload_];
    StreamWriter sw;
    sw.reset(prog.buf, prog.cap_words);
    if (!encoder.encodeFrameUploadRgb565(sw, rgb565, true)) return false;
    if (!mountChain(prog, sw.count, false, false)) return false;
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
    return waitFreshScanPass(active_scan_, timeout_ms);
  }

  void pauseForFlash() override {
    if (!running_) return;
    flash_paused_ = true;
    waitFreshScanPass(active_scan_, 100);
  }

  void resumeFromFlash() override { flash_paused_ = false; }

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override { return "ESP32-P4 PARLIO 16-bit AXI-GDMA (Descriptor-Splice)"; }

 private:
  bool allocChain(P4Chain &c, size_t words, bool psram) {
    c.in_psram = psram;
    const size_t raw_bytes = (words + 64u) * sizeof(uint16_t);
    const size_t bytes = (raw_bytes + (kAlignBytes - 1u)) & ~(kAlignBytes - 1u);
    c.cap_words = bytes / sizeof(uint16_t);

    const uint32_t caps = psram ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                : (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    c.buf = static_cast<uint16_t *>(heap_caps_aligned_alloc(kAlignBytes, bytes, caps));
    if (!c.buf) return false;
    memset(c.buf, 0, bytes);

    c.max_items = static_cast<uint32_t>((bytes + kNodeBytes - 1u) / kNodeBytes) + 2u;
    gdma_link_list_config_t lcfg = {
        .num_items = c.max_items,
        .item_alignment = 8,
        .flags = {.check_owner = false},
    };
    if (gdma_new_link_list(&lcfg, &c.link) != ESP_OK) {
      heap_caps_free(c.buf);
      c.buf = nullptr;
      return false;
    }

    if (psram) stats_.psram_bytes_used += static_cast<uint32_t>(bytes);
    else       stats_.sram_bytes_used  += static_cast<uint32_t>(bytes);
    return true;
  }

  void freeChain(P4Chain &c) {
    if (c.link) gdma_del_link_list(c.link);
    if (c.buf) heap_caps_free(c.buf);
    c = P4Chain{};
  }

  bool mountChain(P4Chain &c, size_t words, bool loop_back, bool mark_eof) {
    while ((words % 32u) != 0 && words < c.cap_words) {
      c.buf[words] = (words > 0) ? c.buf[words - 1] : 0;
      ++words;
    }
    c.len_words = words;
    const size_t total_bytes = words * sizeof(uint16_t);
    if (total_bytes > 0) {
      const size_t aligned_bytes = (total_bytes + (kAlignBytes - 1u)) & ~(kAlignBytes - 1u);
      esp_cache_msync(c.buf, aligned_bytes,
                      ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    }

    const uint32_t items = static_cast<uint32_t>((total_bytes + kNodeBytes - 1u) / kNodeBytes);
    auto *mounts = static_cast<gdma_buffer_mount_config_t *>(
        heap_caps_calloc(items, sizeof(gdma_buffer_mount_config_t), MALLOC_CAP_8BIT));
    if (!mounts) return false;

    size_t rem = total_bytes;
    uint8_t *ptr = reinterpret_cast<uint8_t *>(c.buf);
    for (uint32_t i = 0; i < items; ++i) {
      const size_t chunk = (rem > kNodeBytes) ? kNodeBytes : rem;
      mounts[i].buffer = ptr;
      mounts[i].buffer_alignment = kAlignBytes;
      mounts[i].length = chunk;
      mounts[i].flags.mark_eof = mark_eof && (i == items - 1u);
      mounts[i].flags.mark_final = (i != items - 1u)
                                       ? GDMA_FINAL_LINK_TO_DEFAULT
                                       : (loop_back ? GDMA_FINAL_LINK_TO_HEAD : GDMA_FINAL_LINK_TO_NULL);
      rem -= chunk;
      ptr += chunk;
    }

    int end_idx = 0;
    const esp_err_t err = gdma_link_mount_buffers(c.link, 0, mounts, items, &end_idx);
    heap_caps_free(mounts);
    if (err != ESP_OK) return false;

    c.end_idx = end_idx;
    c.eof_addr = gdma_link_get_head_addr(c.link) +
                 static_cast<uintptr_t>(end_idx) * sizeof(dma_descriptor_align8_t);
    return true;
  }

  static bool IRAM_ATTR onTxEof(gdma_channel_handle_t, gdma_event_data_t *evt, void *arg) {
    auto *self = static_cast<HalP4Parlio *>(arg);
    self->stats_.scan_eofs++;
    const uintptr_t addr = evt->tx_eof_desc_addr;
    for (int i = 0; i < 2; ++i) {
      if (addr == self->scan_[i].eof_addr) {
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
    PERIPH_RCC_ATOMIC() {
      parlio_ll_enable_bus_clock(0, true);
      parlio_ll_reset_register(0);
    }
    parlio_hal_init(&parlio_hal_);
    periph_inited_ = true;

    esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(PARLIO_CLK_SRC_PLL_F160M), true);
    uint32_t target_hz = cfg_.bus_freq_hz;
    if (target_hz < 1000000u) target_hz = 1000000u;
    if (target_hz > 25000000u) target_hz = 25000000u;
    uint32_t div_int = (160000000u + target_hz / 2u) / target_hz;
    if (div_int < 4u) div_int = 4u;

    PERIPH_RCC_ATOMIC() {
      parlio_ll_tx_set_clock_source(parlio_hal_.regs, PARLIO_CLK_SRC_PLL_F160M);
      hal_utils_clk_div_t clk_div = {.integer = div_int, .denominator = 0, .numerator = 0};
      parlio_ll_tx_set_clock_div(parlio_hal_.regs, &clk_div);
      parlio_ll_tx_enable_clock(parlio_hal_.regs, false);
    }

    parlio_ll_tx_reset_clock(parlio_hal_.regs);
    parlio_ll_tx_reset_fifo(parlio_hal_.regs);
    parlio_ll_tx_set_bus_width(parlio_hal_.regs, 16);
    // Keep PARLIO sample edge POS and handle invert_clk once in the GPIO matrix
    parlio_ll_tx_set_sample_clock_edge(parlio_hal_.regs, PARLIO_SAMPLE_EDGE_POS);
    parlio_ll_tx_set_bit_pack_order(parlio_hal_.regs, PARLIO_BIT_PACK_ORDER_LSB);
    parlio_ll_tx_set_idle_data_value(parlio_hal_.regs, 0);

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
        esp_rom_gpio_connect_out_signal(data_pins[i],
                                        parlio_periph_signals.groups[0].tx_units[0].data_sigs[i],
                                        false, false);
      }
    }
    if (cfg_.clock_mode == ClockMode::HARDWARE_PCLK && cfg_.pins.clk >= 0) {
      gpio_reset_pin(static_cast<gpio_num_t>(cfg_.pins.clk));
      gpio_set_direction(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_MODE_OUTPUT);
      gpio_set_drive_capability(static_cast<gpio_num_t>(cfg_.pins.clk), GPIO_DRIVE_CAP_3);
      esp_rom_gpio_connect_out_signal(cfg_.pins.clk,
                                      parlio_periph_signals.groups[0].tx_units[0].clk_out_sig,
                                      cfg_.invert_clk, false);
    }

    gdma_channel_alloc_config_t chan_cfg = {};
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    chan_cfg.flags.isr_cache_safe = 1;
#endif
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    if (gdma_new_axi_channel(&chan_cfg, &dma_chan_, nullptr) != ESP_OK) return false;
#else
    chan_cfg.direction = GDMA_CHANNEL_DIRECTION_TX;
    if (gdma_new_axi_channel(&chan_cfg, &dma_chan_) != ESP_OK) return false;
#endif
    if (gdma_connect(dma_chan_, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_PARLIO, 0)) != ESP_OK) {
      return false;
    }

    gdma_strategy_config_t strat = {};
    strat.owner_check = false;
    strat.auto_update_desc = false;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    strat.eof_till_data_popped = true;
#endif
    gdma_apply_strategy(dma_chan_, &strat);

    gdma_transfer_config_t tcfg = {
        .max_data_burst_size = 64,
        .access_ext_mem = true,
    };
    gdma_config_transfer(dma_chan_, &tcfg);

    gdma_tx_event_callbacks_t cbs = {.on_trans_eof = &HalP4Parlio::onTxEof};
    gdma_register_tx_event_callbacks(dma_chan_, &cbs, this);
    return true;
  }

  bool startChain(P4Chain &c) {
    haltHardware();
    // ESP-IDF parlio_tx loop_transmission sequence for 16-bit bus width:
    // Use DATA_LEN EOF condition with an odd bit length (0x01) so +16 increments never match
    parlio_ll_tx_set_eof_condition(parlio_hal_.regs, PARLIO_LL_TX_EOF_COND_DATA_LEN);
    parlio_ll_tx_set_trans_bit_len(parlio_hal_.regs, 0x01);
    if (gdma_start(dma_chan_, gdma_link_get_head_addr(c.link)) != ESP_OK) return false;
    for (uint32_t w = 0; !parlio_ll_tx_is_ready(parlio_hal_.regs) && w < 1000u; ++w) {
      esp_rom_delay_us(1);
    }
    parlio_ll_tx_start(parlio_hal_.regs, true);
    PERIPH_RCC_ATOMIC() { parlio_ll_tx_enable_clock(parlio_hal_.regs, true); }
    return true;
  }

  void haltHardware() {
    if (periph_inited_) {
      PERIPH_RCC_ATOMIC() { parlio_ll_tx_enable_clock(parlio_hal_.regs, false); }
      parlio_ll_tx_start(parlio_hal_.regs, false);
      parlio_ll_tx_reset_fifo(parlio_hal_.regs);
    }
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

  bool spliceAndWait(P4Chain &prog, uint32_t timeout_ms) {
    const int target_scan = 1 - active_scan_;
    gdma_link_concat(scan_[target_scan].link, scan_[target_scan].end_idx,
                     scan_[target_scan].link, 0);
    gdma_link_concat(prog.link, prog.end_idx, scan_[target_scan].link, 0);

    armHandoffWait();

    gdma_link_concat(scan_[active_scan_].link, scan_[active_scan_].end_idx, prog.link, 0);

    const bool ok = waitScanHandoff(target_scan, timeout_ms);
    waiting_handoff_.store(false, std::memory_order_release);
    if (!ok) {
      ESP_LOGW(TAG, "P4 DMA handoff timeout; restarting scan ring");
      stats_.dma_restarts++;
      startChain(scan_[target_scan]);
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
  P4Chain                scan_[2]{};
  P4Chain                upload_[2]{};
  P4Chain                cfg_prog_{};
  parlio_hal_context_t   parlio_hal_{};
  gdma_channel_handle_t  dma_chan_ = nullptr;
  SemaphoreHandle_t      eof_sem_  = nullptr;
  int                    active_scan_ = 0;
  int                    next_upload_ = 0;
  bool                   periph_inited_ = false;
  bool                   running_ = false;
  volatile bool          flash_paused_ = false;
  std::atomic<bool>      waiting_handoff_{false};
  std::atomic<int>       observed_scan_{-1};
};

}  // namespace

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalP4Parlio();
}

}  // namespace spwm

#endif  // CONFIG_IDF_TARGET_ESP32P4
