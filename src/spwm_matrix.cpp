// SPDX-License-Identifier: GPL-3.0-or-later
// High-level SpwmMatrixPanel implementation.

#include "ESP32-SPWM-MatrixPanel-DMA.h"

#include <stdlib.h>
#include <string.h>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include <esp_heap_caps.h>
#endif

namespace spwm {

SpwmMatrixPanel::~SpwmMatrixPanel() {
  end();
}

bool SpwmMatrixPanel::begin(const PanelConfig &cfg, ISpwmHal *custom_hal) {
  if (ready_) end();
  cfg_ = cfg;

  const uint16_t w = cfg_.totalWidth();
  const uint16_t h = cfg_.totalHeight();
  if (w == 0 || h == 0 || cfg_.scan_lines == 0) return false;

  fb_bytes_ = static_cast<size_t>(w) * h * 3u;
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
  // Keep drawing framebuffer in fast internal SRAM whenever possible
  fb_rgb888_ = static_cast<uint8_t *>(
      heap_caps_calloc(1, fb_bytes_, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (!fb_rgb888_) {
    fb_rgb888_ = static_cast<uint8_t *>(heap_caps_calloc(1, fb_bytes_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
#else
  fb_rgb888_ = static_cast<uint8_t *>(calloc(1, fb_bytes_));
#endif
  if (!fb_rgb888_) return false;

  const ChipSpec &spec = getChipSpec(cfg_.chip);
  const RegisterProfile *prof = findBuiltInProfile(cfg_.chip, cfg_.scan_lines, cfg_.profile_reg_id);
  RegisterProfile default_prof{};
  if (prof) {
    default_prof = *prof;
  } else {
    default_prof.chip = cfg_.chip;
    default_prof.scan_lines = cfg_.scan_lines;
    default_prof.msb_bit_pos = spec.default_msb_bit;
  }

  encoder_.configure(cfg_, spec, default_prof);

  if (custom_hal) {
    hal_ = custom_hal;
    owns_hal_ = false;
  } else {
    hal_ = createPlatformHal(cfg_);
    owns_hal_ = true;
  }

  if (!hal_ || !hal_->begin(cfg_, encoder_)) {
    end();
    return false;
  }

  ready_ = true;
  return true;
}

void SpwmMatrixPanel::end() {
  ready_ = false;
  if (hal_) {
    hal_->end();
    if (owns_hal_) delete hal_;
    hal_ = nullptr;
    owns_hal_ = false;
  }
  if (fb_rgb888_) {
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
    heap_caps_free(fb_rgb888_);
#else
    free(fb_rgb888_);
#endif
    fb_rgb888_ = nullptr;
    fb_bytes_ = 0;
  }
}

void SpwmMatrixPanel::drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b) {
  if (!fb_rgb888_ || x < 0 || y < 0 || x >= width() || y >= height()) return;
  const size_t idx = (static_cast<size_t>(y) * width() + static_cast<size_t>(x)) * 3u;
  fb_rgb888_[idx + 0] = r;
  fb_rgb888_[idx + 1] = g;
  fb_rgb888_[idx + 2] = b;
}

void SpwmMatrixPanel::drawPixelRGB565(int16_t x, int16_t y, uint16_t c) {
  uint8_t r5 = static_cast<uint8_t>((c >> 11) & 0x1Fu);
  uint8_t g6 = static_cast<uint8_t>((c >> 5) & 0x3Fu);
  uint8_t b5 = static_cast<uint8_t>(c & 0x1Fu);
  drawPixelRGB888(x, y,
                  static_cast<uint8_t>((r5 << 3) | (r5 >> 2)),
                  static_cast<uint8_t>((g6 << 2) | (g6 >> 4)),
                  static_cast<uint8_t>((b5 << 3) | (b5 >> 2)));
}

void SpwmMatrixPanel::fillScreenRGB888(uint8_t r, uint8_t g, uint8_t b) {
  if (!fb_rgb888_) return;
  if (r == 0 && g == 0 && b == 0) {
    memset(fb_rgb888_, 0, fb_bytes_);
    return;
  }
  const size_t total = static_cast<size_t>(width()) * height();
  for (size_t i = 0; i < total; ++i) {
    fb_rgb888_[i * 3 + 0] = r;
    fb_rgb888_[i * 3 + 1] = g;
    fb_rgb888_[i * 3 + 2] = b;
  }
}

void SpwmMatrixPanel::fillScreen(uint16_t c) {
  uint8_t r5 = static_cast<uint8_t>((c >> 11) & 0x1Fu);
  uint8_t g6 = static_cast<uint8_t>((c >> 5) & 0x3Fu);
  uint8_t b5 = static_cast<uint8_t>(c & 0x1Fu);
  fillScreenRGB888(static_cast<uint8_t>((r5 << 3) | (r5 >> 2)),
                   static_cast<uint8_t>((g6 << 2) | (g6 >> 4)),
                   static_cast<uint8_t>((b5 << 3) | (b5 >> 2)));
}

bool SpwmMatrixPanel::show() {
  if (!ready_ || !hal_ || !fb_rgb888_) return false;
  return hal_->submitFrameRgb888(encoder_, fb_rgb888_);
}

bool SpwmMatrixPanel::waitIdle(uint32_t timeout_ms) {
  return hal_ ? hal_->waitIdle(timeout_ms) : true;
}

void SpwmMatrixPanel::setBrightness(uint8_t brightness) {
  cfg_.brightness = brightness;
  encoder_.setBrightness(brightness);
}

bool SpwmMatrixPanel::setChipType(ChipType chip) {
  cfg_.chip = chip;
  const ChipSpec &spec = getChipSpec(chip);
  const RegisterProfile *prof = findBuiltInProfile(chip, cfg_.scan_lines, 0);
  RegisterProfile next_prof = prof ? *prof : RegisterProfile{};
  if (!prof) {
    next_prof.chip = chip;
    next_prof.scan_lines = cfg_.scan_lines;
    next_prof.msb_bit_pos = spec.default_msb_bit;
  }
  encoder_.configure(cfg_, spec, next_prof);
  if (!ready_ || !hal_) return true;
  return hal_->rebuildScanRing(encoder_) && hal_->submitConfigProgram(encoder_);
}

bool SpwmMatrixPanel::setRegisterProfile(const RegisterProfile &profile, bool send_now) {
  cfg_.profile_reg_id = profile.reg_id;
  encoder_.setRegisterProfile(profile);
  if (ready_ && hal_ && send_now) {
    return hal_->submitConfigProgram(encoder_);
  }
  return true;
}

bool SpwmMatrixPanel::setRowMux(RowMuxType mux) {
  cfg_.row_mux = mux;
  encoder_.setRowMux(mux);
  return (ready_ && hal_) ? hal_->rebuildScanRing(encoder_) : true;
}

bool SpwmMatrixPanel::setMuxLookAhead(uint16_t clks) {
  cfg_.override_mux_look_ahead = static_cast<int16_t>(clks);
  encoder_.setMuxLookAhead(clks);
  return (ready_ && hal_) ? hal_->rebuildScanRing(encoder_) : true;
}

void SpwmMatrixPanel::setMsbBit(uint8_t msb_bit) {
  cfg_.override_msb_bit = msb_bit;
  encoder_.setMsbBit(msb_bit);
}

bool SpwmMatrixPanel::setUseRgbChannelRegs(bool enable) {
  cfg_.use_rgb_channel_regs = enable;
  encoder_.setUseRgbChannelRegs(enable);
  return (ready_ && hal_) ? hal_->submitConfigProgram(encoder_) : true;
}

bool SpwmMatrixPanel::sendConfigNow() {
  return (ready_ && hal_) ? hal_->submitConfigProgram(encoder_) : false;
}

void SpwmMatrixPanel::pauseForFlash() {
  if (hal_) hal_->pauseForFlash();
}

void SpwmMatrixPanel::resumeFromFlash() {
  if (hal_) hal_->resumeFromFlash();
}

DriverStats SpwmMatrixPanel::stats() const {
  return hal_ ? hal_->stats() : DriverStats{};
}

const char *SpwmMatrixPanel::backendName() const {
  return hal_ ? hal_->backendName() : "None";
}

}  // namespace spwm
