// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "spwm_types.h"

namespace spwm {

// ---------------------------------------------------------------------------
// Lightweight bounds-checked writer for 16-bit DMA parallel word streams
// ---------------------------------------------------------------------------
struct StreamWriter {
  uint16_t *buf      = nullptr;
  size_t    capacity = 0;
  size_t    count    = 0;
  bool      overflow = false;

  void reset(uint16_t *target, size_t cap) {
    buf = target;
    capacity = cap;
    count = 0;
    overflow = false;
  }

  inline void push(uint16_t word) {
    if (count < capacity) {
      buf[count++] = word;
    } else {
      overflow = true;
    }
  }

  // Pad to a multiple of `align_words` (e.g., 32 words = 64 bytes for PSRAM EDMA)
  // by repeating the final sample (or idle word if empty).
  void padToAlignment(size_t align_words, uint16_t idle_word = 0) {
    if (align_words == 0) return;
    uint16_t fill = (count > 0) ? buf[count - 1] : idle_word;
    while ((count % align_words) != 0) {
      push(fill);
    }
  }
};

// ---------------------------------------------------------------------------
// Scan phase state tracker (keeps external row mux & chip OE counter locked)
// ---------------------------------------------------------------------------
struct ScanPhaseState {
  uint16_t row           = 0;   // Current physical scan row (0 .. scan_lines - 1)
  uint16_t clk_in_row    = 0;   // Clock index inside current row (0 .. clks_per_row - 1)
  uint32_t total_clks    = 0;   // Total clocks emitted in current pass/upload
  uint32_t oe_pulse_cnt  = 0;   // Total OE pulses emitted
};

// ---------------------------------------------------------------------------
// Declarative S-PWM Waveform & Protocol Encoder (100% portable C++17)
// ---------------------------------------------------------------------------
class SpwmEncoder {
 public:
  SpwmEncoder() = default;

  // Bind panel configuration, chip spec, and register profile.
  void configure(const PanelConfig &cfg,
                 const ChipSpec &spec,
                 const RegisterProfile &profile);

  // Update brightness (rebuilds fast 256-entry grayscale LUT).
  void setBrightness(uint8_t brightness);

  // Update active register profile at runtime (used by Register Finder).
  void setRegisterProfile(const RegisterProfile &profile);

  // Update row mux / look-ahead / MSB bit live (used by Register Finder).
  void setRowMux(RowMuxType mux) { cfg_.row_mux = mux; }
  void setMuxLookAhead(uint16_t clks) { mux_look_ahead_ = clks; }
  void setMsbBit(uint8_t msb_bit);
  void setUseRgbChannelRegs(bool enable) { cfg_.use_rgb_channel_regs = enable; }

  // Buffer sizing helpers (in 16-bit DMA words, including alignment margin)
  size_t estimateScanRingWords() const;
  size_t estimateConfigProgramWords() const;
  size_t estimateSingleConfigPassWords() const;
  size_t estimateUploadProgramWords(bool include_frame_header) const;
  uint32_t uploadSliceTotalClocks() const;

  // Effective timing parameters after config overrides
  uint16_t clksPerRow() const { return clks_per_row_; }
  uint16_t muxLookAhead() const { return mux_look_ahead_; }
  uint32_t clocksPerScanPass() const {
    return static_cast<uint32_t>(cfg_.scan_lines) * clks_per_row_;
  }
  uint8_t wordsPerClock() const {
    return (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) ? 2u : 1u;
  }

  // Compute the (OE | ABCDE) control bits for a specific (row, clk_in_row).
  // Works for Group A, Group B, Group C and all Binary/ShiftReg row mux types.
  uint16_t computeControlBits(uint16_t row, uint16_t clk_in_row) const;

  // Emit 1 panel clock cycle with given data/ctrl bits (respects ClockMode & stretch).
  void emitClock(StreamWriter &out, uint16_t bus_bits, uint8_t half_stretch = 1) const;

  // 1. Build the continuous free-running idle scan ring (1 full pass = scan_lines rows).
  //    Lives in internal SRAM and loops forever with 0% CPU.
  bool encodeScanRing(StreamWriter &out) const;

  // 2. Build a full boot/refresh configuration sequence (all registers in profile),
  //    or stream one init pass at a time on SRAM-constrained targets (Classic ESP32).
  bool encodeFullConfig(StreamWriter &out) const;
  uint8_t configPassCount() const;
  bool encodeConfigPass(StreamWriter &out, uint8_t pass_index) const;

  // 3. Build a single frame upload program from an RGB888 framebuffer (3 bytes/pixel,
  //    row-major, totalWidth() x totalHeight()).
  //    - For Group C with seamless_scan_during_upload: interleaves OE & look-ahead mux
  //      every clks_per_row and pads to an exact integer multiple of full scan passes.
  //    - Advances rotating_reg_index_ automatically when rotating_reg_per_frame is true.
  bool encodeFrameUploadRgb888(StreamWriter &out,
                               const uint8_t *rgb888,
                               bool include_rotating_reg_header = true);

  // 4. Same as above, from an RGB565 framebuffer (2 bytes/pixel, row-major).
  bool encodeFrameUploadRgb565(StreamWriter &out,
                               const uint16_t *rgb565,
                               bool include_rotating_reg_header = true);

  // 5. Render a single chunk of a frame (for Internal-SRAM Bounce-Ring HAL).
  //    Fills `clk_count * wordsPerClock()` 16-bit bus words starting at clock index
  //    `start_clk` within the current upload frame (0 .. uploadSliceTotalClocks()).
  void encodeUploadSliceRgb565(uint16_t *dst,
                               size_t start_clk,
                               size_t clk_count,
                               const uint16_t *rgb565) const;

  // Map a physical (chain_col, row, half) slot back to virtual (x, y) in framebuffer.
  // Returns false if `chain_col` is an unbonded/sparse column.
  bool mapChainToVirtual(uint16_t chain_col,
                         uint16_t scan_row,
                         uint8_t half,
                         int16_t &out_x,
                         int16_t &out_y) const;

  uint8_t currentRotatingRegIndex() const { return rotating_reg_index_; }
  void resetRotatingRegIndex() { rotating_reg_index_ = 0; }

  const PanelConfig &config() const { return cfg_; }
  const ChipSpec &chipSpec() const { return spec_; }
  const RegisterProfile &profile() const { return profile_; }

 private:
  void rebuildGrayscaleLut();
  void emitLatBurst(StreamWriter &out, uint16_t pulses, uint8_t spacer_clks, uint8_t stretch) const;
  void emitRegisterWord(StreamWriter &out,
                        uint16_t r_word,
                        uint16_t g_word,
                        uint16_t b_word,
                        uint8_t lat_clks,
                        uint8_t spacer_clks,
                        uint8_t stretch) const;
  void emitInitSequence(StreamWriter &out, bool full_all_regs, uint8_t reg_idx_for_rotating) const;
  uint16_t computeRowMuxBits(uint16_t row, uint16_t clk_in_row) const;
  uint16_t applyPolarities(uint16_t word) const;
  uint16_t patchScanWord(uint16_t word, uint8_t reg_index) const;
  bool isSparseColumn(uint16_t local_col) const;

  template <typename PixelFetcher>
  bool encodeFrameUploadImpl(StreamWriter &out,
                             PixelFetcher fetch_rgb8,
                             bool include_rotating_reg_header);

  PanelConfig     cfg_{};
  ChipSpec        spec_{};
  RegisterProfile profile_{};

  uint16_t        clks_per_row_   = 112;
  uint16_t        mux_look_ahead_ = 16;
  uint8_t         msb_bit_        = 14;
  uint8_t         rotating_reg_index_ = 0;
  uint16_t        gray_lut_[256]  = {};
};

}  // namespace spwm
