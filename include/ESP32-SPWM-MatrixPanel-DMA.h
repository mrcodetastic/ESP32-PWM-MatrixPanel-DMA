// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-PWM-MatrixPanel-DMA — Main public header.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "spwm_chip_specs.h"
#include "spwm_cie_lut.h"
#include "spwm_encoder.h"
#include "spwm_hal.h"
#include "spwm_profiles.h"
#include "spwm_register_finder.h"
#include "spwm_types.h"

namespace spwm {

class SpwmMatrixPanel {
 public:
  SpwmMatrixPanel() = default;
  ~SpwmMatrixPanel();

  SpwmMatrixPanel(const SpwmMatrixPanel &) = delete;
  SpwmMatrixPanel &operator=(const SpwmMatrixPanel &) = delete;

  // Initialize framebuffer, protocol encoder, and hardware DMA engine.
  // Optional `custom_hal` lets tests inject a loopback HAL.
  bool begin(const PanelConfig &cfg, ISpwmHal *custom_hal = nullptr);

  // Stop DMA and release all memory.
  void end();

  bool ready() const { return ready_; }
  uint16_t width() const { return cfg_.totalWidth(); }
  uint16_t height() const { return cfg_.totalHeight(); }

  // Drawing primitives (write to internal RGB888 framebuffer; call show() / flipDMABuffer() to display)
  void drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b);
  void drawPixelRGB565(int16_t x, int16_t y, uint16_t color565);
  void drawPixel(int16_t x, int16_t y, uint16_t color565) { drawPixelRGB565(x, y, color565); }
  void fillScreenRGB888(uint8_t r, uint8_t g, uint8_t b);
  void fillScreen(uint16_t color565);
  void clear() { fillScreenRGB888(0, 0, 0); }

  static constexpr uint16_t color565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
  }

  // Raw RGB888 framebuffer pointer (width() * height() * 3 bytes, row-major)
  uint8_t *framebufferRGB888() { return fb_rgb888_; }
  const uint8_t *framebufferRGB888() const { return fb_rgb888_; }

  // Encode and commit the framebuffer to the panel (tear-free descriptor splice or bounce ring).
  bool show();
  bool flipDMABuffer() { return show(); }

  // Wait for in-flight frame handoff to complete.
  bool waitIdle(uint32_t timeout_ms = 500);

  // Runtime brightness (0..255 CIE-1931 scaled)
  void setBrightness(uint8_t brightness);
  uint8_t getBrightness() const { return cfg_.brightness; }

  // Runtime reconfiguration (used by SpwmRegisterFinder & Web Studio)
  bool setChipType(ChipType chip);
  bool setRegisterProfile(const RegisterProfile &profile, bool send_now = true);
  bool setRowMux(RowMuxType mux);
  bool setMuxLookAhead(uint16_t clks);
  void setMsbBit(uint8_t msb_bit);
  bool setUseRgbChannelRegs(bool enable);
  bool sendConfigNow();

  // Flash/OTA safety hooks (keeps internal-SRAM scan alive while pausing PSRAM uploads)
  void pauseForFlash();
  void resumeFromFlash();

  // Diagnostics & accessors
  DriverStats stats() const;
  const char *backendName() const;
  const PanelConfig &config() const { return cfg_; }
  const SpwmEncoder &encoder() const { return encoder_; }
  ISpwmHal *hal() const { return hal_; }

 private:
  PanelConfig  cfg_{};
  SpwmEncoder  encoder_{};
  ISpwmHal    *hal_        = nullptr;
  bool         owns_hal_   = false;
  uint8_t     *fb_rgb888_  = nullptr;
  size_t       fb_bytes_   = 0;
  bool         ready_      = false;
};

}  // namespace spwm
