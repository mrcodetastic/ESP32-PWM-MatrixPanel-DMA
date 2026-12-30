#ifndef MATRIX_H
#define MATRIX_H

#include <driver/gpio.h>
#include "Arduino.h"
#include <esp_log.h>
#include <esp_task_wdt.h>

#include <array>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <math.h>

#include "app_constants.hpp"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbi_dma_interface.h"
#include "sdkconfig.h"
#include "spi_dma_seg_tx_loop.h"

#ifndef _swap_int16_t
#define _swap_int16_t(a, b) \
  {                         \
    int16_t t = a;          \
    a = b;                  \
    b = t;                  \
  }
#endif

static const char *TAG = "Matrix.h";

// Use this globally
using RGB = Rgb8;

namespace matrix_detail {
constexpr std::array<uint8_t, PANEL_PHY_RES_Y> makeYToScanRowTable() {
  std::array<uint8_t, PANEL_PHY_RES_Y> table = {};
  for (size_t y = 0; y < PANEL_PHY_RES_Y; ++y) {
    table[y] = static_cast<uint8_t>(y % PANEL_SCAN_LINES);
  }
  return table;
}

inline constexpr std::array<uint8_t, PANEL_PHY_RES_Y> kYToScanRow =
    makeYToScanRowTable();
}  // namespace matrix_detail

/*
  Matrix is the "user facing" layer: a software RGB framebuffer, drawing
  primitives, 2D dirty-quartet tracking, and an asynchronous Core 0 presenter.

  The panel output plumbing is split in two, matching the two hardware buses:

    - MbiDmaInterface (include/mbi_dma_interface.h)
                                    : LCD_CAM parallel bus + GDMA, dual MBI5153
                                      greyscale DMA frame buffers and command
                                      sequences (soft reset / pre-active /
                                      config registers / pre-baked Vsync).
    - GPSPI2  (spi_dma_seg_tx_loop.c): GCLK and address line generation.

  Drawing writes to framebuffer[][] and marks only changed 4-pixel quartets
  dirty. update() skips work entirely if nothing changed, converts only dirty
  quartets into the back DMA buffer on Core 1, then swaps buffers and lets
  Core 0 stream the DMA frame + GPSPI2 stop/Vsync/restart in parallel with the
  next frame's software render.
*/
class Matrix {
 public:
  Matrix() = default;

  ~Matrix() {
    if (_async_present_enabled && _presenter_task != nullptr) {
      xSemaphoreTake(_present_done_sem, portMAX_DELAY);
      _shutdown_presenter = true;
      __sync_synchronize();
      xTaskNotifyGive(_presenter_task);
      xSemaphoreTake(_present_done_sem, portMAX_DELAY);
      _presenter_task = nullptr;
      _async_present_enabled = false;
    }
    if (_present_done_sem != nullptr) {
      vSemaphoreDelete(_present_done_sem);
      _present_done_sem = nullptr;
    }
  }

  /***************************************** PANEL INIT  *****************************************/

  esp_err_t start() {
    // Bring up the LCD_CAM/GDMA parallel bus and its MBI greyscale buffers.
    const esp_err_t lcd_setup_result = mbi_dma_interface.begin();
    if (lcd_setup_result != ESP_OK) {
      ESP_LOGE(TAG, "LCD_CAM/GDMA setup failed: %s (%d)",
               esp_err_to_name(lcd_setup_result), (int)lcd_setup_result);
      return lcd_setup_result;
    }

    // Setup SPI DMA Output for GCLK and Address Lines
    const esp_err_t spi_setup_result = spi_setup();
    if (spi_setup_result != ESP_OK) {
      ESP_LOGE(TAG, "GPSPI2 setup failed: %s (%d)",
               esp_err_to_name(spi_setup_result), (int)spi_setup_result);
      return spi_setup_result;
    }

    delay(100);

    // Need to have started GCLK before sending the MBI configuration sequence,
    // or the MBI chips will ignore it.
    spi_transfer_loop_start();

    // Send the MBI configuration sequence to the panel.
    mbi_dma_interface.configurePanel();
    mbi_dma_interface.resetFrameBuffer();

    // Clear software framebuffer and dirty masks so software and DMA state match.
    memset(framebuffer, 0, sizeof(framebuffer));
    _staging_dirty.clear();
    _dirty_for_buf[0].clear();
    _dirty_for_buf[1].clear();
    _has_pending_changes = false;

    // Spin up the Core 0 background presenter when dual DMA buffers are available.
    if (mbi_dma_interface.bufferCount() >= 2 && _present_done_sem == nullptr) {
      _present_done_sem = xSemaphoreCreateBinary();
      if (_present_done_sem != nullptr) {
        xSemaphoreGive(_present_done_sem);  // Ready to accept first frame swap
        _shutdown_presenter = false;
        const BaseType_t task_ok = xTaskCreatePinnedToCore(
            &Matrix::presenterTaskEntry,
            "mbi_present",
            4096,
            this,
            2,
            &_presenter_task,
            0 /* Core 0 */);
        if (task_ok == pdPASS) {
          _async_present_enabled = true;
          ESP_LOGI(TAG, "Async Core 0 DMA presenter enabled (double-buffered)");
        } else {
          vSemaphoreDelete(_present_done_sem);
          _present_done_sem = nullptr;
          ESP_LOGW(TAG, "Could not create Core 0 presenter task; falling back to sync update()");
        }
      }
    }

    _ready = true;
    return ESP_OK;
  }

  /***************************************** FRAME OUTPUT  *****************************************/

  void update() {
    if (!_ready) {
      ESP_LOGE(TAG, "update() called before start()");
      return;
    }

    foldStagingDirty();

    // Fast 0-us exit: GPSPI2 is already refreshing the panel's internal PWM SRAM,
    // so if zero pixels changed since the last update(), avoid unnecessary DMA
    // traffic and avoid interrupting GCLK for Vsync.
    if (!_has_pending_changes) {
      return;
    }

#if defined(UPDATE_PROFILE)
    const int64_t update_start_us = esp_timer_get_time();
#endif

    // Convert only dirty 4-pixel quartets into the CPU-owned back DMA buffer.
    // In async double-buffered mode, Core 1 performs this conversion concurrently
    // while Core 0 may still be finishing the previous frame's DMA/Vsync!
    flushFramebuffer();
    _has_pending_changes = false;

#if defined(UPDATE_PROFILE)
    const int64_t flush_done_us = esp_timer_get_time();
#endif

    if (_async_present_enabled) {
      // Wait for Core 0 to finish transmitting the previous front buffer (if still busy).
      xSemaphoreTake(_present_done_sem, portMAX_DELAY);
#if defined(UPDATE_PROFILE)
      const int64_t sync_wait_done_us = esp_timer_get_time();
      const PresentProfileStats prev_hw = _last_present_stats;
#endif
      _tx_buf_idx = mbi_dma_interface.swapBuffers();
      __sync_synchronize();
      xTaskNotifyGive(_presenter_task);

#if defined(UPDATE_PROFILE)
      const int64_t handoff_done_us = esp_timer_get_time();
      ESP_LOGW(TAG,
               "update() async timing: dirty flush=%lld us, Core0 sync wait=%lld us, total Core1=%lld us "
               "(prev Core0 HW: DMA=%lld us, GPSPI2 stop=%lld us, VSYNC=%lld us, GPSPI2 start=%lld us)",
               (long long)(flush_done_us - update_start_us),
               (long long)(sync_wait_done_us - flush_done_us),
               (long long)(handoff_done_us - update_start_us),
               (long long)prev_hw.frame_dma_us,
               (long long)prev_hw.spi_stop_us,
               (long long)prev_hw.vsync_us,
               (long long)prev_hw.spi_start_us);
#endif
    } else {
      presentFrameSync(mbi_dma_interface.backBufferIndex());
#if defined(UPDATE_PROFILE)
      const int64_t update_done_us = esp_timer_get_time();
      ESP_LOGW(TAG,
               "update() sync timing: framebuffer flush=%lld us, greyscale DMA frame=%lld us, "
               "GPSPI2 stop=%lld us, VSYNC=%lld us, GPSPI2 start=%lld us, recovery=%lld us, total=%lld us",
               (long long)(flush_done_us - update_start_us),
               (long long)_last_present_stats.frame_dma_us,
               (long long)_last_present_stats.spi_stop_us,
               (long long)_last_present_stats.vsync_us,
               (long long)_last_present_stats.spi_start_us,
               (long long)_last_present_stats.recovery_us,
               (long long)(update_done_us - update_start_us));
#endif
    }
  }

  /***************************************** DRAWING STUFF  *****************************************/
  void setBrightness(uint8_t newBrightness) { (void)newBrightness; }

  uint8_t getBrightness() const {
    return 255;
  }

  uint8_t getXResolution() const {
    return PANEL_PHY_RES_X;
  }

  uint8_t getYResolution() const {
    return PANEL_PHY_RES_Y;
  }

#ifdef OPTIMIZE_FOR_SPEED

  // Unchecked fast path for callers that guarantee 0 <= x < PANEL_PHY_RES_X
  // and 0 <= y < PANEL_PHY_RES_Y.
  inline void __attribute__((always_inline))
  setPixelUnchecked(uint8_t x, uint8_t y, RGB colour) {
    const uint8_t target_x = x + 2U;
    RGB &dst = framebuffer[y][target_x];
    if (dst == colour) {
      return;
    }
    dst = colour;
    _staging_dirty.markQuartet(matrix_detail::kYToScanRow[y], target_x);
  }

  // Internal function to set software framebuffer value and mark its 4-pixel DMA quartet dirty.
  inline void __attribute__((always_inline))
  setPixel(int16_t x, int16_t y, RGB colour) {
    if (static_cast<uint16_t>(x) >= PANEL_PHY_RES_X ||
        static_cast<uint16_t>(y) >= PANEL_PHY_RES_Y) {
      return;
    }
    setPixelUnchecked(static_cast<uint8_t>(x), static_cast<uint8_t>(y), colour);
  }

  inline void drawPixel(int16_t x, int16_t y, RGB color) {
    setPixel(x, y, color);
  }

  inline void drawPixel(int16_t x, int16_t y, uint8_t r_data, uint8_t g_data, uint8_t b_data) {
    setPixel(x, y, RGB(r_data, g_data, b_data));
  }

  // includes 565 to 888 conversion
  inline void drawPixel(int16_t x, int16_t y, uint16_t color) {
    uint8_t r = (color >> 8) & 0xf8;
    uint8_t g = (color >> 3) & 0xfc;
    uint8_t b = (color << 3);
    r |= r >> 5;
    g |= g >> 6;
    b |= b >> 5;

    setPixel(x, y, RGB(r, g, b));
  }

#else

  inline void setPixel(int16_t x, int16_t y, RGB color) {
    if (static_cast<uint16_t>(x) >= PANEL_PHY_RES_X ||
        static_cast<uint16_t>(y) >= PANEL_PHY_RES_Y) {
      return;
    }
    RGB &dst = framebuffer[y][x];
    if (dst == color) {
      return;
    }
    dst = color;
    _staging_dirty.markQuartet(matrix_detail::kYToScanRow[y], static_cast<uint8_t>(x) + 2U);
  }

  inline void setPixelUnchecked(uint8_t x, uint8_t y, RGB color) {
    RGB &dst = framebuffer[y][x];
    if (dst == color) {
      return;
    }
    dst = color;
    _staging_dirty.markQuartet(matrix_detail::kYToScanRow[y], x + 2U);
  }

  inline void drawPixel(int16_t x, int16_t y, RGB color) {
    setPixel(x, y, color);
  }

  inline void drawPixel(int16_t x, int16_t y, uint8_t r_data, uint8_t g_data, uint8_t b_data) {
    setPixel(x, y, RGB(r_data, g_data, b_data));
  }

  inline void drawPixel(int16_t x, int16_t y, uint16_t color) {
    uint8_t r = (color >> 8) & 0xf8;
    uint8_t g = (color >> 3) & 0xfc;
    uint8_t b = (color << 3);
    r |= r >> 5;
    g |= g >> 6;
    b |= b >> 5;

    setPixel(x, y, RGB(r, g, b));
  }

#endif

  void drawFastHLine(int16_t x, int16_t y, int16_t w, RGB color) {
    if (y < 0 || y >= PANEL_PHY_RES_Y || w <= 0) {
      return;
    }
    if (x < 0) {
      w += x;
      x = 0;
    }
    if (x + w > PANEL_PHY_RES_X) {
      w = PANEL_PHY_RES_X - x;
    }
    if (w <= 0) {
      return;
    }

#ifdef OPTIMIZE_FOR_SPEED
    RGB * __restrict row_ptr = framebuffer[y];
    uint64_t dirty_lo = 0;
    uint32_t dirty_hi = 0;
    const uint8_t start_mx = static_cast<uint8_t>(x) + 2U;
    const uint8_t end_mx = start_mx + static_cast<uint8_t>(w);
    for (uint8_t mx = start_mx; mx < end_mx; ++mx) {
      if (row_ptr[mx] != color) {
        row_ptr[mx] = color;
        if (mx < 64) {
          dirty_lo |= (1ULL << mx);
        } else {
          dirty_hi |= (1U << (mx - 64));
        }
      }
    }
    _staging_dirty.markRowSpan(matrix_detail::kYToScanRow[y], dirty_lo, dirty_hi);
#else
    for (int16_t i = 0; i < w; i++) {
      setPixelUnchecked(static_cast<uint8_t>(x + i), static_cast<uint8_t>(y), color);
    }
#endif
  }

  void drawFastVLine(int16_t x, int16_t y, int16_t h, RGB color) {
    if (x < 0 || x >= PANEL_PHY_RES_X || h <= 0) {
      return;
    }
    if (y < 0) {
      h += y;
      y = 0;
    }
    if (y + h > PANEL_PHY_RES_Y) {
      h = PANEL_PHY_RES_Y - y;
    }
    for (int16_t i = 0; i < h; i++) {
      setPixelUnchecked(static_cast<uint8_t>(x), static_cast<uint8_t>(y + i), color);
    }
  }

  void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, RGB color) {
    if (x0 == x1) {
      if (y0 > y1) {
        _swap_int16_t(y0, y1);
      }
      drawFastVLine(x0, y0, y1 - y0 + 1, color);
      return;
    }
    if (y0 == y1) {
      if (x0 > x1) {
        _swap_int16_t(x0, x1);
      }
      drawFastHLine(x0, y0, x1 - x0 + 1, color);
      return;
    }

    bool steep = abs(y1 - y0) > abs(x1 - x0);
    if (steep) {
      _swap_int16_t(x0, y0);
      _swap_int16_t(x1, y1);
    }
    if (x0 > x1) {
      _swap_int16_t(x0, x1);
      _swap_int16_t(y0, y1);
    }

    int16_t dx = x1 - x0;
    int16_t dy = abs(y1 - y0);
    int16_t err = dx / 2;
    int16_t ystep = (y0 < y1) ? 1 : -1;

    for (; x0 <= x1; x0++) {
      if (steep) {
        drawPixel(y0, x0, color);
      } else {
        drawPixel(x0, y0, color);
      }
      err -= dy;
      if (err < 0) {
        y0 += ystep;
        err += dx;
      }
    }
  }

  void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, RGB color) {
    drawFastHLine(x, y, w, color);
    drawFastHLine(x, y + h - 1, w, color);
    drawFastVLine(x, y, h, color);
    drawFastVLine(x + w - 1, y, h, color);
  }

  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, RGB color) {
    if (x < 0) {
      w += x;
      x = 0;
    }
    if (y < 0) {
      h += y;
      y = 0;
    }
    if (x + w > PANEL_PHY_RES_X) {
      w = PANEL_PHY_RES_X - x;
    }
    if (y + h > PANEL_PHY_RES_Y) {
      h = PANEL_PHY_RES_Y - y;
    }
    for (int16_t row = 0; row < h; row++) {
      drawFastHLine(x, y + row, w, color);
    }
  }

  void fillScreen(RGB color) {
    fillRect(0, 0, PANEL_PHY_RES_X, PANEL_PHY_RES_Y, color);
  }

  void drawCircle(int16_t x0, int16_t y0, int16_t r, RGB color) {
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    drawPixel(x0, y0 + r, color);
    drawPixel(x0, y0 - r, color);
    drawPixel(x0 + r, y0, color);
    drawPixel(x0 - r, y0, color);

    while (x < y) {
      if (f >= 0) {
        y--;
        ddF_y += 2;
        f += ddF_y;
      }
      x++;
      ddF_x += 2;
      f += ddF_x;

      drawPixel(x0 + x, y0 + y, color);
      drawPixel(x0 - x, y0 + y, color);
      drawPixel(x0 + x, y0 - y, color);
      drawPixel(x0 - x, y0 - y, color);
      drawPixel(x0 + y, y0 + x, color);
      drawPixel(x0 - y, y0 + x, color);
      drawPixel(x0 + y, y0 - x, color);
      drawPixel(x0 - y, y0 - x, color);
    }
  }

  void fillCircle(int16_t x0, int16_t y0, int16_t r, RGB color) {
    if (r < 0) {
      return;
    }
    int16_t r2 = r * r;
    for (int16_t dy = -r; dy <= r; dy++) {
      int16_t dx = (int16_t)sqrtf((float)(r2 - dy * dy));
      drawFastHLine(x0 - dx, y0 + dy, 2 * dx + 1, color);
    }
  }

  // Push only dirty 4-pixel quartets from the local software framebuffer into
  // the current back greyscale DMA buffer.
  void flushFramebuffer() {
    if (!_ready) {
      return;
    }
    foldStagingDirty();
    const uint8_t back_idx = mbi_dma_interface.backBufferIndex();

#ifdef OPTIMIZE_FOR_SPEED
    mbi_dma_interface.renderDirtyToDMA_14bit(
        framebuffer, back_idx, _dirty_for_buf[back_idx]);
#else
    MbiDirtyMask &mask = _dirty_for_buf[back_idx];
    uint32_t rows = mask.scan_rows;
    mask.scan_rows = 0;
    while (rows != 0) {
      const int sr = __builtin_ctz(rows);
      rows &= (rows - 1U);
      uint64_t lo = mask.lo[sr];
      uint32_t hi = mask.hi[sr];
      mask.lo[sr] = 0;
      mask.hi[sr] = 0;

      auto flushQuartetFallback = [&](int mx) {
        const int px = mx - 2;
        if (px < 0 || px >= PANEL_PHY_RES_X) return;
        for (int y = sr; y < PANEL_PHY_RES_Y; y += PANEL_SCAN_LINES) {
          const RGB &p = framebuffer[y][px];
          mbi_dma_interface.setPixel(static_cast<uint8_t>(px),
                                     static_cast<uint8_t>(y),
                                     p.r, p.g, p.b);
        }
      };

      while (lo != 0) {
        const int mx = __builtin_ctzll(lo);
        lo &= (lo - 1ULL);
        flushQuartetFallback(mx);
      }
      while (hi != 0) {
        const int mx = 64 + __builtin_ctz(hi);
        hi &= (hi - 1U);
        flushQuartetFallback(mx);
      }
    }
#endif
  }

 protected:
  struct PresentProfileStats {
    int64_t frame_dma_us = 0;
    int64_t spi_stop_us = 0;
    int64_t vsync_us = 0;
    int64_t spi_start_us = 0;
    int64_t recovery_us = 0;
  };

  inline void foldStagingDirty() {
    if (_staging_dirty.scan_rows != 0) {
      _dirty_for_buf[0].mergeFrom(_staging_dirty);
      if (mbi_dma_interface.bufferCount() > 1) {
        _dirty_for_buf[1].mergeFrom(_staging_dirty);
      }
      _staging_dirty.clear();
      _has_pending_changes = true;
    }
  }

  void presentFrameSync(uint8_t buf_idx) {
#if defined(UPDATE_PROFILE)
    const int64_t t0 = esp_timer_get_time();
#endif
    mbi_dma_interface.sendFrameBuffer(buf_idx);
#if defined(UPDATE_PROFILE)
    const int64_t t1 = esp_timer_get_time();
#endif
    const esp_err_t stop_err = spi_transfer_loop_stop();
#if defined(UPDATE_PROFILE)
    const int64_t t2 = esp_timer_get_time();
#endif
    if (stop_err != ESP_OK) {
      ESP_LOGE(TAG, "GPSPI2 stop failed: %s (%d)", esp_err_to_name(stop_err), (int)stop_err);
    }
    mbi_dma_interface.sendVsync();
#if defined(UPDATE_PROFILE)
    const int64_t t3 = esp_timer_get_time();
#endif
    esp_err_t start_err = spi_transfer_loop_start();
#if defined(UPDATE_PROFILE)
    const int64_t t4 = esp_timer_get_time();
    int64_t rec_start = t4;
    int64_t rec_end = t4;
#endif
    if (start_err != ESP_OK) {
      ESP_LOGE(TAG, "GPSPI2 start failed: %s (%d)", esp_err_to_name(start_err), (int)start_err);
#if defined(UPDATE_PROFILE)
      rec_start = esp_timer_get_time();
#endif
      (void)spi_transfer_loop_stop();
      start_err = spi_transfer_loop_start();
#if defined(UPDATE_PROFILE)
      rec_end = esp_timer_get_time();
#endif
      if (start_err != ESP_OK) {
        ESP_LOGE(TAG, "GPSPI2 recovery start failed: %s (%d)",
                 esp_err_to_name(start_err), (int)start_err);
      }
    }
#if defined(UPDATE_PROFILE)
    _last_present_stats.frame_dma_us = t1 - t0;
    _last_present_stats.spi_stop_us = t2 - t1;
    _last_present_stats.vsync_us = t3 - t2;
    _last_present_stats.spi_start_us = t4 - t3;
    _last_present_stats.recovery_us = rec_end - rec_start;
#endif
  }

  static void presenterTaskEntry(void *arg) {
    static_cast<Matrix *>(arg)->presenterTaskLoop();
  }

  void presenterTaskLoop() {
    for (;;) {
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      if (_shutdown_presenter) {
        xSemaphoreGive(_present_done_sem);
        vTaskDelete(nullptr);
        return;
      }
      presentFrameSync(_tx_buf_idx);
      xSemaphoreGive(_present_done_sem);
    }
  }

  bool _ready = false;
  bool _has_pending_changes = false;
  bool _async_present_enabled = false;
  volatile bool _shutdown_presenter = false;
  volatile uint8_t _tx_buf_idx = 0;

  TaskHandle_t _presenter_task = nullptr;
  SemaphoreHandle_t _present_done_sem = nullptr;
  PresentProfileStats _last_present_stats = {};

  // Dirty-quartet masks: _staging_dirty records draws in the active frame and
  // folds into per-DMA-buffer owed masks (_dirty_for_buf[0..1]) so double
  // buffering stays consistent across arbitrary partial-update sequences.
  MbiDirtyMask _staging_dirty;
  MbiDirtyMask _dirty_for_buf[2];

#ifdef OPTIMIZE_FOR_SPEED
  RGB framebuffer[PANEL_PHY_RES_Y][PANEL_PHY_RES_X + 2] = {};  // Two leading offset pixels retained for MBI layout.
#else
  RGB framebuffer[PANEL_PHY_RES_Y][PANEL_PHY_RES_X] = {};
#endif

  /***************************************** PANEL OUTPUT  *****************************************/
  MbiDmaInterface mbi_dma_interface;
};

#endif  // MATRIX_H
