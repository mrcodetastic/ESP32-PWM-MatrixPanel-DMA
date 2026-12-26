// SPDX-License-Identifier: GPL-3.0-or-later
// Interactive S-PWM Register & Timing Finder (Serial CLI, button cycler,
// diagnostic scenes, NVS persistence, and C++ preset exporter).
// Inspired by board707/DMD_STM32 register_test and kingdo9 Demo 15.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "spwm_types.h"

namespace spwm {

class SpwmMatrixPanel;

enum class TestPattern : uint8_t {
  GRADIENT = 0,   // RGB + White luminance ramps (checks banding, dark flicker, gamma)
  ALIGN,          // Border frame, corner markers, diagonals (checks scan/row/col mapping)
  TEXTSCROLL,     // Moving horizontal bar/checker marquee (checks animated stability)
  TEAR,           // Center vertical moving seam (checks frame tearing & phase lock)
  COUNT
};

// Lightweight printf-style output callback so the finder works over Serial, Web UI, or stdout.
using FinderPrintFn = void (*)(const char *text, void *ctx);

class SpwmRegisterFinder {
 public:
  explicit SpwmRegisterFinder(SpwmMatrixPanel &panel);

  // Attach an optional custom profile catalog in addition to the built-in catalog.
  void setExtraProfiles(const RegisterProfile *profiles, size_t count);

  // Set output sink for interactive status / exported C++ snippets.
  void setPrinter(FinderPrintFn fn, void *ctx = nullptr) {
    print_fn_ = fn;
    print_ctx_ = ctx;
  }

  // Initialize finder state from panel's current configuration and render initial scene.
  void begin();

  // Process one ASCII command character from Serial / Web UI:
  //   'n' / 'p' : next / previous register profile for current chip
  //   'd'       : cycle chip driver family (FM6373, SM16380, DP3264, ...)
  //   'm'       : cycle row mux type (BINARY_ABCDE, SHIFTREG_ABC_TYPE1/2, 2WIRE)
  //   '[' / ']' : decrease / increase OE look-ahead clocks (-2 / +2)
  //   '-' / '+' : decrease / increase grayscale MSB bit (11..16)
  //   'c'       : toggle per-channel R/G/B regs vs broadcast R
  //   't'       : cycle diagnostic pattern (GRADIENT, ALIGN, TEXTSCROLL, TEAR)
  //   'r'       : force full config re-transmission
  //   's'       : save winning config to NVS (ESP32)
  //   'e'       : export C++ PanelConfig & RegisterProfile preset snippet
  //   'h' / '?' : print help menu
  bool handleKey(char key);

  // Advance animated test patterns (TEXTSCROLL / TEAR) and push frame.
  void tick(uint32_t now_ms);

  // Apply a custom register profile uploaded live (e.g. from Web Studio .rcfgx parser).
  bool applyCustomProfile(const RegisterProfile &profile);

  // Render the selected diagnostic test pattern into the panel framebuffer.
  void renderPattern(TestPattern pattern, uint32_t frame_idx);

  // Print current status or copy-pasteable C++ preset header.
  void printStatus() const;
  void printHelp() const;
  void exportCppPreset() const;

  // Save/load winning finder parameters to ESP32 NVS ("spwm_finder" namespace).
  bool saveToNvs() const;
  bool loadFromNvs();

  TestPattern currentPattern() const { return pattern_; }
  size_t activeProfileIndex() const { return profile_idx_; }
  const RegisterProfile &activeProfile() const { return active_profile_; }

 private:
  void applyActiveProfile();
  size_t totalProfilesForChip(ChipType chip) const;
  const RegisterProfile *resolveProfileForChip(ChipType chip, size_t idx) const;
  void emitLine(const char *fmt, ...) const;

  SpwmMatrixPanel       &panel_;
  const RegisterProfile *extra_profiles_ = nullptr;
  size_t                 extra_count_    = 0;

  RegisterProfile        active_profile_{};
  size_t                 profile_idx_    = 0;
  TestPattern            pattern_        = TestPattern::GRADIENT;
  uint32_t               anim_frame_     = 0;
  uint32_t               last_tick_ms_   = 0;

  FinderPrintFn          print_fn_       = nullptr;
  void                  *print_ctx_      = nullptr;
};

}  // namespace spwm
