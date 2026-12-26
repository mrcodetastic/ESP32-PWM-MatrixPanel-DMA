// SPDX-License-Identifier: GPL-3.0-or-later
// Optional Adafruit_GFX adapter for SpwmMatrixPanel.
// Include <spwm_gfx.h> in sketches that have Adafruit_GFX installed.
#pragma once

#include "ESP32-SPWM-MatrixPanel-DMA.h"

#if __has_include(<Adafruit_GFX.h>)
#include <Adafruit_GFX.h>

namespace spwm {

class SpwmMatrixPanelGFX : public Adafruit_GFX {
 public:
  explicit SpwmMatrixPanelGFX(const PanelConfig &cfg)
      : Adafruit_GFX(cfg.totalWidth(), cfg.totalHeight()), initial_cfg_(cfg) {}

  bool begin() { return panel_.begin(initial_cfg_); }
  void end() { panel_.end(); }

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (x < 0 || y < 0 || x >= _width || y >= _height) return;
    int16_t tx = x, ty = y;
    switch (rotation) {
      case 1: tx = WIDTH - 1 - y; ty = x; break;
      case 2: tx = WIDTH - 1 - x; ty = HEIGHT - 1 - y; break;
      case 3: tx = y; ty = HEIGHT - 1 - x; break;
      default: break;
    }
    panel_.drawPixelRGB565(tx, ty, color);
  }

  void fillScreen(uint16_t color) override { panel_.fillScreen(color); }
  bool show() { return panel_.show(); }
  bool flipDMABuffer() { return panel_.flipDMABuffer(); }
  void setBrightness(uint8_t b) { panel_.setBrightness(b); }

  SpwmMatrixPanel &panel() { return panel_; }

 private:
  PanelConfig     initial_cfg_{};
  SpwmMatrixPanel panel_{};
};

}  // namespace spwm

#endif  // __has_include(<Adafruit_GFX.h>)
