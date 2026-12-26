// SPDX-License-Identifier: GPL-3.0-or-later
// Interactive S-PWM Register & Timing Finder implementation.

#include "spwm_register_finder.h"
#include "ESP32-SPWM-MatrixPanel-DMA.h"
#include "spwm_chip_specs.h"
#include "spwm_profiles.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include <nvs.h>
#include <nvs_flash.h>
#endif

namespace spwm {

namespace {
const char *patternName(TestPattern p) {
  switch (p) {
    case TestPattern::GRADIENT:   return "GRADIENT";
    case TestPattern::ALIGN:      return "ALIGN";
    case TestPattern::TEXTSCROLL: return "TEXTSCROLL";
    case TestPattern::TEAR:       return "TEAR";
    default:                      return "UNKNOWN";
  }
}
}  // namespace

SpwmRegisterFinder::SpwmRegisterFinder(SpwmMatrixPanel &panel) : panel_(panel) {}

void SpwmRegisterFinder::setExtraProfiles(const RegisterProfile *profiles, size_t count) {
  extra_profiles_ = profiles;
  extra_count_ = count;
}

void SpwmRegisterFinder::emitLine(const char *fmt, ...) const {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (print_fn_) {
    print_fn_(buf, print_ctx_);
  }
}

size_t SpwmRegisterFinder::totalProfilesForChip(ChipType chip) const {
  size_t n = countProfilesForChip(chip, 0);
  if (extra_profiles_) {
    for (size_t i = 0; i < extra_count_; ++i) {
      if (extra_profiles_[i].chip == chip) ++n;
    }
  }
  return n;
}

const RegisterProfile *SpwmRegisterFinder::resolveProfileForChip(ChipType chip, size_t idx) const {
  const size_t built_in = countProfilesForChip(chip, 0);
  if (idx < built_in) {
    return getProfileForChip(chip, idx, 0);
  }
  size_t rem = idx - built_in;
  if (extra_profiles_) {
    for (size_t i = 0; i < extra_count_; ++i) {
      if (extra_profiles_[i].chip == chip) {
        if (rem == 0) return &extra_profiles_[i];
        --rem;
      }
    }
  }
  return nullptr;
}

void SpwmRegisterFinder::begin() {
  active_profile_ = panel_.encoder().profile();
  profile_idx_ = 0;
  anim_frame_ = 0;
  printHelp();
  printStatus();
  renderPattern(pattern_, 0);
  panel_.show();
}

void SpwmRegisterFinder::applyActiveProfile() {
  panel_.setRegisterProfile(active_profile_, true);
  renderPattern(pattern_, anim_frame_);
  panel_.show();
  printStatus();
}

bool SpwmRegisterFinder::applyCustomProfile(const RegisterProfile &profile) {
  if (profile.word_count == 0 || profile.word_count > MAX_CONFIG_REGS) return false;
  active_profile_ = profile;
  applyActiveProfile();
  return true;
}

bool SpwmRegisterFinder::handleKey(char key) {
  const ChipType chip = panel_.config().chip;
  const size_t total = totalProfilesForChip(chip);

  switch (key) {
    case 'n':
    case 'N':
      if (total > 0) {
        profile_idx_ = (profile_idx_ + 1u) % total;
        if (const RegisterProfile *p = resolveProfileForChip(chip, profile_idx_)) {
          active_profile_ = *p;
          applyActiveProfile();
        }
      }
      return true;

    case 'p':
    case 'P':
      if (total > 0) {
        profile_idx_ = (profile_idx_ == 0) ? (total - 1u) : (profile_idx_ - 1u);
        if (const RegisterProfile *p = resolveProfileForChip(chip, profile_idx_)) {
          active_profile_ = *p;
          applyActiveProfile();
        }
      }
      return true;

    case 'd':
    case 'D': {
      const uint8_t next_chip =
          static_cast<uint8_t>((static_cast<uint8_t>(chip) + 1u) % static_cast<uint8_t>(ChipType::COUNT));
      panel_.setChipType(static_cast<ChipType>(next_chip));
      profile_idx_ = 0;
      active_profile_ = panel_.encoder().profile();
      renderPattern(pattern_, anim_frame_);
      panel_.show();
      printStatus();
      return true;
    }

    case 'm':
    case 'M': {
      const uint8_t next_mux = static_cast<uint8_t>((static_cast<uint8_t>(panel_.config().row_mux) + 1u) % 4u);
      panel_.setRowMux(static_cast<RowMuxType>(next_mux));
      renderPattern(pattern_, anim_frame_);
      panel_.show();
      printStatus();
      return true;
    }

    case '[': {
      uint16_t cur = panel_.encoder().muxLookAhead();
      uint16_t nxt = (cur >= 2u) ? static_cast<uint16_t>(cur - 2u) : 0u;
      panel_.setMuxLookAhead(nxt);
      printStatus();
      return true;
    }

    case ']': {
      uint16_t cur = panel_.encoder().muxLookAhead();
      uint16_t max_la = (panel_.encoder().clksPerRow() > 4u)
                            ? static_cast<uint16_t>(panel_.encoder().clksPerRow() - 4u)
                            : 0u;
      uint16_t nxt = (cur + 2u <= max_la) ? static_cast<uint16_t>(cur + 2u) : max_la;
      panel_.setMuxLookAhead(nxt);
      printStatus();
      return true;
    }

    case '-': {
      uint8_t cur = active_profile_.msb_bit_pos;
      if (cur > 11) {
        active_profile_.msb_bit_pos = static_cast<uint8_t>(cur - 1u);
        panel_.setMsbBit(active_profile_.msb_bit_pos);
        renderPattern(pattern_, anim_frame_);
        panel_.show();
        printStatus();
      }
      return true;
    }

    case '+':
    case '=': {
      uint8_t cur = active_profile_.msb_bit_pos;
      if (cur < 16) {
        active_profile_.msb_bit_pos = static_cast<uint8_t>(cur + 1u);
        panel_.setMsbBit(active_profile_.msb_bit_pos);
        renderPattern(pattern_, anim_frame_);
        panel_.show();
        printStatus();
      }
      return true;
    }

    case 'c':
    case 'C': {
      const bool next_rgb = !panel_.config().use_rgb_channel_regs;
      panel_.setUseRgbChannelRegs(next_rgb);
      printStatus();
      return true;
    }

    case 't':
    case 'T':
      pattern_ = static_cast<TestPattern>((static_cast<uint8_t>(pattern_) + 1u) %
                                          static_cast<uint8_t>(TestPattern::COUNT));
      anim_frame_ = 0;
      renderPattern(pattern_, anim_frame_);
      panel_.show();
      printStatus();
      return true;

    case 'r':
    case 'R':
      panel_.sendConfigNow();
      emitLine("[FINDER] Re-sent full register config.\n");
      return true;

    case 's':
    case 'S':
      emitLine("[FINDER] Save to NVS: %s\n", saveToNvs() ? "OK" : "FAILED/UNAVAILABLE");
      return true;

    case 'e':
    case 'E':
      exportCppPreset();
      return true;

    case 'h':
    case 'H':
    case '?':
      printHelp();
      return true;

    default:
      return false;
  }
}

void SpwmRegisterFinder::tick(uint32_t now_ms) {
  if (pattern_ != TestPattern::TEXTSCROLL && pattern_ != TestPattern::TEAR) {
    return;
  }
  if (now_ms - last_tick_ms_ < 33u) return; // ~30 FPS diagnostic motion
  last_tick_ms_ = now_ms;
  ++anim_frame_;
  renderPattern(pattern_, anim_frame_);
  panel_.show();
}

void SpwmRegisterFinder::renderPattern(TestPattern pattern, uint32_t frame_idx) {
  const uint16_t w = panel_.width();
  const uint16_t h = panel_.height();
  panel_.clear();

  switch (pattern) {
    case TestPattern::GRADIENT: {
      // 4 horizontal bands: Red, Green, Blue, White ramps (0..255 across width)
      const uint16_t band_h = (h >= 4) ? static_cast<uint16_t>(h / 4u) : 1u;
      for (uint16_t y = 0; y < h; ++y) {
        const uint8_t band = static_cast<uint8_t>((y / band_h) & 3u);
        for (uint16_t x = 0; x < w; ++x) {
          const uint8_t v = static_cast<uint8_t>((static_cast<uint32_t>(x) * 255u) / (w > 1 ? w - 1 : 1));
          uint8_t r = (band == 0 || band == 3) ? v : 0;
          uint8_t g = (band == 1 || band == 3) ? v : 0;
          uint8_t b = (band == 2 || band == 3) ? v : 0;
          panel_.drawPixelRGB888(x, y, r, g, b);
        }
      }
      break;
    }

    case TestPattern::ALIGN: {
      // Outer white border, red top-left corner, green top-right, blue bottom-left, diagonal cross
      for (uint16_t x = 0; x < w; ++x) {
        panel_.drawPixelRGB888(x, 0, 255, 255, 255);
        panel_.drawPixelRGB888(x, static_cast<uint16_t>(h - 1), 255, 255, 255);
      }
      for (uint16_t y = 0; y < h; ++y) {
        panel_.drawPixelRGB888(0, y, 255, 255, 255);
        panel_.drawPixelRGB888(static_cast<uint16_t>(w - 1), y, 255, 255, 255);
        const uint16_t dx = static_cast<uint16_t>((static_cast<uint32_t>(y) * (w - 1)) / (h > 1 ? h - 1 : 1));
        panel_.drawPixelRGB888(dx, y, 255, 180, 0);
        panel_.drawPixelRGB888(static_cast<uint16_t>(w - 1 - dx), y, 0, 200, 255);
      }
      // 4x4 colored corner markers
      for (uint16_t y = 1; y < 5 && y < h; ++y) {
        for (uint16_t x = 1; x < 5 && x < w; ++x) {
          panel_.drawPixelRGB888(x, y, 255, 0, 0);
          panel_.drawPixelRGB888(static_cast<uint16_t>(w - 1 - x), y, 0, 255, 0);
          panel_.drawPixelRGB888(x, static_cast<uint16_t>(h - 1 - y), 0, 0, 255);
        }
      }
      break;
    }

    case TestPattern::TEXTSCROLL: {
      // Scrolling high-contrast chevron/block marquee cycling across top/middle/bottom bands
      const uint16_t band_h = (h >= 3) ? static_cast<uint16_t>(h / 3u) : h;
      const uint8_t active_band = static_cast<uint8_t>((frame_idx / (w > 0 ? w : 64)) % 3u);
      const uint16_t y0 = static_cast<uint16_t>(active_band * band_h);
      for (uint16_t y = y0; y < y0 + band_h && y < h; ++y) {
        for (uint16_t x = 0; x < w; ++x) {
          const uint32_t sx = (x + frame_idx) & 15u;
          if (sx < 8u) {
            panel_.drawPixelRGB888(x, y, 220, 220, 40);
          } else if (sx == 8u) {
            panel_.drawPixelRGB888(x, y, 0, 180, 255);
          }
        }
      }
      break;
    }

    case TestPattern::TEAR: {
      // Single-pixel moving vertical bar across full height to expose any scan/upload tearing
      const uint16_t bar_x = static_cast<uint16_t>(frame_idx % (w > 0 ? w : 1));
      for (uint16_t y = 0; y < h; ++y) {
        panel_.drawPixelRGB888(bar_x, y, 255, 255, 255);
        if (bar_x > 0) panel_.drawPixelRGB888(static_cast<uint16_t>(bar_x - 1), y, 64, 0, 0);
        if (bar_x + 1 < w) panel_.drawPixelRGB888(static_cast<uint16_t>(bar_x + 1), y, 0, 0, 64);
      }
      break;
    }

    default:
      break;
  }
}

void SpwmRegisterFinder::printStatus() const {
  const PanelConfig &c = panel_.config();
  emitLine("[FINDER] Chip=%s (%s) | Reg=%u (%s) | Mux=%s | LookAhead=%u | MSB=%u | RGBRegs=%s | Pattern=%s\n",
           chipName(c.chip),
           timingGroupName(panel_.encoder().chipSpec().group),
           static_cast<unsigned>(active_profile_.reg_id),
           active_profile_.label ? active_profile_.label : "custom",
           rowMuxName(c.row_mux),
           static_cast<unsigned>(panel_.encoder().muxLookAhead()),
           static_cast<unsigned>(active_profile_.msb_bit_pos),
           c.use_rgb_channel_regs ? "PER-LANE" : "BROADCAST",
           patternName(pattern_));
}

void SpwmRegisterFinder::printHelp() const {
  emitLine("\n=== ESP32 S-PWM Interactive Register Finder ===\n");
  emitLine("  n / p : Next / Previous register profile (regtypeN)\n");
  emitLine("  d     : Cycle S-PWM chip driver family\n");
  emitLine("  m     : Cycle Row Mux (BINARY_ABCDE / SHIFTREG_TYPE1 / TYPE2 / 2WIRE)\n");
  emitLine("  [ / ] : Decrease / Increase OE look-ahead clocks (-2 / +2)\n");
  emitLine("  - / + : Decrease / Increase grayscale MSB bit (11..16)\n");
  emitLine("  c     : Toggle Per-Lane R/G/B registers vs Broadcast Red\n");
  emitLine("  t     : Cycle Test Pattern (GRADIENT / ALIGN / TEXTSCROLL / TEAR)\n");
  emitLine("  r     : Re-send full configuration sequence\n");
  emitLine("  s     : Save winning configuration to NVS\n");
  emitLine("  e     : Export C++ PanelConfig preset snippet\n");
  emitLine("  h     : Print this help menu\n\n");
}

void SpwmRegisterFinder::exportCppPreset() const {
  const PanelConfig &c = panel_.config();
  emitLine("\n// ---- Copy-paste into your sketch ----\n");
  emitLine("spwm::PanelConfig cfg;\n");
  emitLine("cfg.chip = spwm::ChipType::%s;\n", chipName(c.chip));
  emitLine("cfg.row_mux = spwm::RowMuxType::%s;\n", rowMuxName(c.row_mux));
  emitLine("cfg.panel_width = %u; cfg.panel_height = %u; cfg.scan_lines = %u;\n",
           c.panel_width, c.panel_height, c.scan_lines);
  emitLine("cfg.profile_reg_id = %u;\n", static_cast<unsigned>(active_profile_.reg_id));
  emitLine("cfg.use_rgb_channel_regs = %s;\n", c.use_rgb_channel_regs ? "true" : "false");
  emitLine("cfg.override_mux_look_ahead = %u;\n", static_cast<unsigned>(panel_.encoder().muxLookAhead()));
  emitLine("cfg.override_msb_bit = %u;\n", static_cast<unsigned>(active_profile_.msb_bit_pos));
  emitLine("// -------------------------------------\n\n");
}

bool SpwmRegisterFinder::saveToNvs() const {
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
  nvs_handle_t h;
  if (nvs_open("spwm_finder", NVS_READWRITE, &h) != ESP_OK) return false;
  const PanelConfig &c = panel_.config();
  nvs_set_u8(h, "chip", static_cast<uint8_t>(c.chip));
  nvs_set_u8(h, "mux", static_cast<uint8_t>(c.row_mux));
  nvs_set_u16(h, "reg_id", active_profile_.reg_id);
  nvs_set_u16(h, "lookahead", panel_.encoder().muxLookAhead());
  nvs_set_u8(h, "msb", active_profile_.msb_bit_pos);
  nvs_set_u8(h, "rgb_regs", c.use_rgb_channel_regs ? 1 : 0);
  const esp_err_t err = nvs_commit(h);
  nvs_close(h);
  return err == ESP_OK;
#else
  return false;
#endif
}

bool SpwmRegisterFinder::loadFromNvs() {
#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
  nvs_handle_t h;
  if (nvs_open("spwm_finder", NVS_READONLY, &h) != ESP_OK) return false;
  uint8_t chip_u8 = 0, mux_u8 = 0, msb = 14, rgb_regs = 1;
  uint16_t reg_id = 0, lookahead = 16;
  bool ok = (nvs_get_u8(h, "chip", &chip_u8) == ESP_OK);
  nvs_get_u8(h, "mux", &mux_u8);
  nvs_get_u16(h, "reg_id", &reg_id);
  nvs_get_u16(h, "lookahead", &lookahead);
  nvs_get_u8(h, "msb", &msb);
  nvs_get_u8(h, "rgb_regs", &rgb_regs);
  nvs_close(h);
  if (!ok) return false;

  if (chip_u8 < static_cast<uint8_t>(ChipType::COUNT)) {
    panel_.setChipType(static_cast<ChipType>(chip_u8));
  }
  if (mux_u8 < 4) panel_.setRowMux(static_cast<RowMuxType>(mux_u8));
  if (const RegisterProfile *p = findBuiltInProfile(panel_.config().chip, panel_.config().scan_lines, reg_id)) {
    active_profile_ = *p;
    active_profile_.msb_bit_pos = msb;
    panel_.setRegisterProfile(active_profile_, true);
  }
  panel_.setMuxLookAhead(lookahead);
  panel_.setUseRgbChannelRegs(rgb_regs != 0);
  return true;
#else
  return false;
#endif
}

}  // namespace spwm
