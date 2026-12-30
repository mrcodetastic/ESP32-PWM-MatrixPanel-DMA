// SPDX-License-Identifier: GPL-3.0-or-later
// Platform-independent S-PWM waveform & protocol encoder (Groups A, B, and C).

#include "spwm_encoder.h"
#include "spwm_cie_lut.h"

#include <string.h>

namespace spwm {

namespace {

inline void reorderRgb(RgbOrder order, uint8_t r, uint8_t g, uint8_t b,
                       uint8_t &o_r, uint8_t &o_g, uint8_t &o_b) {
  switch (order) {
    case RgbOrder::RGB: o_r = r; o_g = g; o_b = b; break;
    case RgbOrder::RBG: o_r = r; o_g = b; o_b = g; break;
    case RgbOrder::GRB: o_r = g; o_g = r; o_b = b; break;
    case RgbOrder::GBR: o_r = g; o_g = b; o_b = r; break;
    case RgbOrder::BRG: o_r = b; o_g = r; o_b = g; break;
    case RgbOrder::BGR: o_r = b; o_g = g; o_b = r; break;
    default:            o_r = r; o_g = g; o_b = b; break;
  }
}

inline void rgb565To888(uint16_t c, uint8_t &r, uint8_t &g, uint8_t &b) {
  uint8_t r5 = static_cast<uint8_t>((c >> 11) & 0x1Fu);
  uint8_t g6 = static_cast<uint8_t>((c >> 5) & 0x3Fu);
  uint8_t b5 = static_cast<uint8_t>(c & 0x1Fu);
  r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
  g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
  b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
}

}  // namespace

void SpwmEncoder::configure(const PanelConfig &cfg,
                            const ChipSpec &spec,
                            const RegisterProfile &profile) {
  cfg_ = cfg;
  spec_ = spec;
  profile_ = profile;

  clks_per_row_ = (cfg_.override_clks_per_row > 0)
                      ? cfg_.override_clks_per_row
                      : spec_.clks_per_row;
  mux_look_ahead_ = (cfg_.override_mux_look_ahead >= 0)
                        ? static_cast<uint16_t>(cfg_.override_mux_look_ahead)
                        : spec_.mux_look_ahead_clks;
  if (mux_look_ahead_ >= clks_per_row_) {
    mux_look_ahead_ = clks_per_row_ / 4;
  }

  msb_bit_ = (cfg_.override_msb_bit >= 11 && cfg_.override_msb_bit <= 16)
                 ? cfg_.override_msb_bit
                 : (profile_.msb_bit_pos >= 11 && profile_.msb_bit_pos <= 16
                        ? profile_.msb_bit_pos
                        : spec_.default_msb_bit);

  rotating_reg_index_ = 0;
  rebuildGrayscaleLut();
}

void SpwmEncoder::setBrightness(uint8_t brightness) {
  cfg_.brightness = brightness;
  rebuildGrayscaleLut();
}

void SpwmEncoder::setRegisterProfile(const RegisterProfile &profile) {
  profile_ = profile;
  if (cfg_.override_msb_bit == 0 && profile_.msb_bit_pos >= 11 && profile_.msb_bit_pos <= 16) {
    msb_bit_ = profile_.msb_bit_pos;
  }
  rotating_reg_index_ = 0;
  rebuildGrayscaleLut();
}

void SpwmEncoder::setMsbBit(uint8_t msb_bit) {
  if (msb_bit >= 11 && msb_bit <= 16) {
    msb_bit_ = msb_bit;
    cfg_.override_msb_bit = msb_bit;
    rebuildGrayscaleLut();
  }
}

void SpwmEncoder::rebuildGrayscaleLut() {
  for (int i = 0; i < 256; ++i) {
    gray_lut_[i] = mapColorToGrayscale16(static_cast<uint8_t>(i),
                                         cfg_.brightness,
                                         msb_bit_,
                                         spec_.msb_left_aligned);
  }
}

uint16_t SpwmEncoder::applyPolarities(uint16_t word) const {
  if (cfg_.invert_oe) {
    word ^= BIT_OE;
  }
  if (cfg_.invert_clk && cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) {
    word ^= BIT_CLK;
  }
  return word;
}

uint16_t SpwmEncoder::patchScanWord(uint16_t word, uint8_t reg_index) const {
  if (reg_index == spec_.scan_patch_word_index && cfg_.scan_lines > 0) {
    const uint16_t scan_val =
        static_cast<uint16_t>((cfg_.scan_lines - 1u) << spec_.scan_patch_shift) &
        spec_.scan_patch_mask;
    word = static_cast<uint16_t>((word & ~spec_.scan_patch_mask) | scan_val);
  }
  return word;
}

bool SpwmEncoder::isSparseColumn(uint16_t local_col) const {
  for (uint8_t i = 0; i < cfg_.sparse_col_count && i < MAX_SPARSE_COLUMNS; ++i) {
    if (cfg_.sparse_cols[i] == local_col) return true;
  }
  return false;
}

void SpwmEncoder::emitClock(StreamWriter &out, uint16_t bus_bits, uint8_t half_stretch) const {
  if (half_stretch == 0) half_stretch = 1;
  const uint16_t base = bus_bits & ~BIT_CLK;
  if (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) {
    const uint16_t lo = applyPolarities(base);
    const uint16_t hi = applyPolarities(base | BIT_CLK);
    for (uint8_t i = 0; i < half_stretch; ++i) out.push(lo);
    for (uint8_t i = 0; i < half_stretch; ++i) out.push(hi);
  } else {
    // Hardware PCLK emits 1 sample per panel clock
    out.push(applyPolarities(base));
  }
}

uint16_t SpwmEncoder::computeRowMuxBits(uint16_t row, uint16_t clk_in_row) const {
  const uint16_t n_rows = (cfg_.scan_lines > 0) ? cfg_.scan_lines : 32;
  const uint16_t advance_phase = (clks_per_row_ > mux_look_ahead_)
                                     ? static_cast<uint16_t>(clks_per_row_ - mux_look_ahead_)
                                     : 0u;
  const uint16_t next_row = static_cast<uint16_t>((row + 1u) % n_rows);

  switch (cfg_.row_mux) {
    case RowMuxType::BINARY_ABCDE: {
      // Switch A..E `mux_look_ahead_` clocks before the next row's OE pulse.
      const uint16_t addr = (clk_in_row >= advance_phase) ? next_row : row;
      uint16_t bits = 0;
      if (addr & 0x01u) bits |= BIT_A;
      if (addr & 0x02u) bits |= BIT_B;
      if (addr & 0x04u) bits |= BIT_C;
      if (addr & 0x08u) bits |= BIT_D;
      if (addr & 0x10u) bits |= BIT_E;
      return bits;
    }

    case RowMuxType::SHIFTREG_ABC_TYPE1:
    case RowMuxType::SHIFTREG_ABC_TYPE2:
    case RowMuxType::SHIFTREG_AC_2WIRE: {
      // 3-wire shift-register row drivers (DP32019B / DP32020B / TC7559KB / SM5368 / HX6158HSP):
      // A = shift clock (2-clk pulse centered in look-ahead window)
      // B = enable/blanking (Type 1: aligned with A; Type 2: leads A by 2 clks)
      // C = serial data (HIGH only when injecting walking bit for row 0)
      if (clk_in_row < advance_phase) return 0;
      const uint16_t offset = static_cast<uint16_t>(clk_in_row - advance_phase);
      const uint16_t a_start = (mux_look_ahead_ >= 4) ? static_cast<uint16_t>((mux_look_ahead_ / 2u) - 1u) : 1u;
      const uint16_t a_end   = static_cast<uint16_t>(a_start + 2u);
      const uint16_t b_start = (cfg_.row_mux == RowMuxType::SHIFTREG_ABC_TYPE2 && a_start >= 2)
                                   ? static_cast<uint16_t>(a_start - 2u)
                                   : a_start;
      uint16_t bits = 0;
      if (next_row == 0 && offset < static_cast<uint16_t>(a_end + 2u)) {
        bits |= BIT_C;  // Walking "1" data setup & hold around A clock pulse
      }
      if (offset >= a_start && offset < a_end) {
        bits |= BIT_A;  // Shift clock pulse
      }
      if (cfg_.row_mux != RowMuxType::SHIFTREG_AC_2WIRE &&
          offset >= b_start && offset < a_end) {
        bits |= BIT_B;  // Enable / latch pulse
      }
      return bits;
    }
  }
  return 0;
}

uint16_t SpwmEncoder::computeControlBits(uint16_t row, uint16_t clk_in_row) const {
  uint16_t ctrl = computeRowMuxBits(row, clk_in_row);

  switch (spec_.group) {
    case TimingGroup::GROUP_A_GCLK_DRIVEN: {
      // Group A: OE acts as GCLK. Active for `row_oe_clks`, low during dead-time padding.
      if (clk_in_row < spec_.row_oe_clks) {
        ctrl |= BIT_OE;
      }
      break;
    }
    case TimingGroup::GROUP_B_LINKED_MULTI_OE: {
      // Group B (FM6363): `row_oe_clks` (74) OE pulses inside `clks_per_row` (212) DCLKs.
      if (clk_in_row < spec_.row_oe_clks) {
        ctrl |= BIT_OE;
      }
      break;
    }
    case TimingGroup::GROUP_C_DCLK_SINGLE_OE: {
      // Group C (FM6373, SM16380, DP3264, ICND2055, ICND1065L):
      // Single held 4-CLK OE=HIGH pulse at the start of each row period.
      if (clk_in_row < spec_.row_oe_clks) {
        ctrl |= BIT_OE;
      }
      break;
    }
  }
  return ctrl;
}

size_t SpwmEncoder::estimateScanRingWords() const {
  const uint32_t pass_clks = clocksPerScanPass();
  // Group A idle scan emits 2 words per GCLK pulse (OE low then OE high) with DCLK=0.
  // Group B/C emit wordsPerClock() per DCLK cycle.
  const size_t raw = static_cast<size_t>(pass_clks) *
                     ((spec_.group == TimingGroup::GROUP_A_GCLK_DRIVEN &&
                       cfg_.clock_mode == ClockMode::EMBEDDED_BIT13)
                          ? 2u
                          : wordsPerClock());
  return raw + 64u;
}

size_t SpwmEncoder::estimateConfigProgramWords() const {
  const uint16_t chips = cfg_.chipsPerLane();
  const uint16_t bits_per_block = static_cast<uint16_t>(chips * spec_.word_bits + 16u);
  const size_t regs = (profile_.word_count > 0) ? profile_.word_count : 1u;
  const size_t blocks = regs * (spec_.rotating_reg_per_frame ? 6u : 2u) + 8u;
  const size_t stretch = (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13)
                             ? static_cast<size_t>(spec_.config_clk_stretch) * 2u
                             : 1u;
  return blocks * bits_per_block * stretch + 256u;
}

size_t SpwmEncoder::estimateSingleConfigPassWords() const {
  if (!spec_.rotating_reg_per_frame) {
    return estimateConfigProgramWords();
  }
  const uint16_t chips = cfg_.chipsPerLane();
  const uint16_t bits_per_block = static_cast<uint16_t>(chips * spec_.word_bits + 16u);
  const size_t blocks = 8u;
  const size_t stretch = (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13)
                             ? static_cast<size_t>(spec_.config_clk_stretch) * 2u
                             : 1u;
  return blocks * bits_per_block * stretch + 256u;
}

uint32_t SpwmEncoder::uploadSliceTotalClocks() const {
  const uint16_t chips = cfg_.chipsPerLane();
  const uint16_t n_rows = (cfg_.scan_lines > 0) ? cfg_.scan_lines : 32;
  const uint32_t clks_per_ch =
      static_cast<uint32_t>(chips) * spec_.word_bits + spec_.post_data_latch_spacer;
  const uint32_t total_data_clks =
      static_cast<uint32_t>(n_rows) * spec_.channels_per_chip * clks_per_ch;
  const uint32_t pass_clks = clocksPerScanPass();
  if (spec_.pause_gclk_for_vsync) {
    return total_data_clks + 8u + spec_.vsync_lat_clks + 8u;
  }
  if (spec_.seamless_scan_during_upload && pass_clks > 0) {
    const uint32_t min_clks = total_data_clks + 1u + spec_.vsync_lat_clks;
    return ((min_clks + pass_clks - 1u) / pass_clks) * pass_clks;
  }
  return total_data_clks + 1u + spec_.vsync_lat_clks + 4u;
}

size_t SpwmEncoder::estimateUploadProgramWords(bool include_frame_header) const {
  const uint16_t chips = cfg_.chipsPerLane();
  const uint32_t clks_per_channel = static_cast<uint32_t>(chips) * spec_.word_bits + spec_.post_data_latch_spacer;
  const uint32_t upload_clks =
      static_cast<uint32_t>(cfg_.scan_lines) * spec_.channels_per_chip * clks_per_channel;
  const uint32_t pass_clks = clocksPerScanPass();
  const uint32_t padded_clks =
      spec_.seamless_scan_during_upload && pass_clks > 0
          ? ((upload_clks + 1u + spec_.vsync_lat_clks + pass_clks - 1u) / pass_clks) * pass_clks
          : (upload_clks + 64u);
  const size_t header_clks =
      include_frame_header
          ? (static_cast<size_t>(chips) * spec_.word_bits * 8u + 256u) *
                (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13 ? spec_.config_clk_stretch : 1u)
          : 64u;
  return (static_cast<size_t>(padded_clks) + spec_.first_oe_clks + 64u) * wordsPerClock() +
         header_clks * wordsPerClock() + 128u;
}

bool SpwmEncoder::encodeScanRing(StreamWriter &out) const {
  const uint16_t n_rows = (cfg_.scan_lines > 0) ? cfg_.scan_lines : 32;

  for (uint16_t row = 0; row < n_rows; ++row) {
    for (uint16_t c = 0; c < clks_per_row_; ++c) {
      const uint16_t mux = computeRowMuxBits(row, c);
      if (spec_.group == TimingGroup::GROUP_A_GCLK_DRIVEN) {
        // Group A: DCLK stays LOW while GCLK (OE) toggles `row_oe_clks` times per row.
        const bool gclk_active = (c < spec_.row_oe_clks);
        if (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) {
          out.push(applyPolarities(mux));
          out.push(applyPolarities(mux | (gclk_active ? BIT_OE : 0u)));
        } else {
          out.push(applyPolarities(mux | (gclk_active ? BIT_OE : 0u)));
        }
      } else if (spec_.group == TimingGroup::GROUP_B_LINKED_MULTI_OE) {
        // Group B (FM6363): DCLK runs continuously; OE pulses once per DCLK during active window.
        const bool oe_active = (c < spec_.row_oe_clks);
        if (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13) {
          out.push(applyPolarities(mux));
          out.push(applyPolarities(mux | BIT_CLK | (oe_active ? BIT_OE : 0u)));
        } else {
          out.push(applyPolarities(mux | (oe_active ? BIT_OE : 0u)));
        }
      } else {
        // Group C (FM6373, SM16380, DP3264, ICND2055, ICND1065L):
        // Continuous DCLK with held 4-CLK OE=HIGH pulse at start of each row.
        const uint16_t ctrl = computeControlBits(row, c);
        emitClock(out, ctrl, 1);
      }
    }
  }
  out.padToAlignment(32u, applyPolarities(0));
  return !out.overflow;
}

void SpwmEncoder::emitLatBurst(StreamWriter &out, uint16_t pulses, uint8_t spacer_clks, uint8_t stretch) const {
  for (uint16_t i = 0; i < pulses; ++i) {
    emitClock(out, BIT_LAT, stretch);
  }
  for (uint8_t s = 0; s < spacer_clks; ++s) {
    emitClock(out, 0, stretch);
  }
}

void SpwmEncoder::emitRegisterWord(StreamWriter &out,
                                   uint16_t r_word,
                                   uint16_t g_word,
                                   uint16_t b_word,
                                   uint8_t lat_clks,
                                   uint8_t spacer_clks,
                                   uint8_t stretch) const {
  const uint16_t chips = cfg_.chipsPerLane();
  const uint32_t total_bits = static_cast<uint32_t>(chips) * spec_.word_bits;
  const uint32_t lat_start = (total_bits > lat_clks) ? (total_bits - lat_clks) : 0u;

  for (uint32_t clk = 0; clk < total_bits; ++clk) {
    const uint16_t bit_mask = static_cast<uint16_t>(0x8000u >> (clk & 0x0Fu));
    uint16_t word = 0;
    if (r_word & bit_mask) word |= MASK_RED;
    if (g_word & bit_mask) word |= MASK_GREEN;
    if (b_word & bit_mask) word |= MASK_BLUE;
    if (clk >= lat_start) word |= BIT_LAT;
    emitClock(out, word, stretch);
  }
  for (uint8_t s = 0; s < spacer_clks; ++s) {
    emitClock(out, 0, stretch);
  }
}

void SpwmEncoder::emitInitSequence(StreamWriter &out,
                                   bool full_all_regs,
                                   uint8_t reg_idx_for_rotating) const {
  const uint8_t stretch = (cfg_.clock_mode == ClockMode::EMBEDDED_BIT13)
                              ? spec_.config_clk_stretch
                              : 1u;
  const uint8_t n_regs = (profile_.word_count > 0 && profile_.word_count <= MAX_CONFIG_REGS)
                             ? profile_.word_count
                             : 1u;

  auto sendOneProfileReg = [&](uint8_t idx, uint8_t default_lat, uint8_t spacer) {
    const uint8_t src_idx = spec_.reverse_last_word_first
                                ? static_cast<uint8_t>((idx == 0) ? (n_regs - 1u) : (idx - 1u))
                                : idx;
    const uint16_t rw = patchScanWord(profile_.r[src_idx], src_idx);
    const uint16_t gw = cfg_.use_rgb_channel_regs ? patchScanWord(profile_.g[src_idx], src_idx) : rw;
    const uint16_t bw = cfg_.use_rgb_channel_regs ? patchScanWord(profile_.b[src_idx], src_idx) : rw;

    uint8_t lat = default_lat;
    if (spec_.incremental_lat_width) {
      if (spec_.chip == ChipType::MBI5153) {
        lat = (idx == 0) ? 4u : 8u;
      } else {
        lat = static_cast<uint8_t>(2u + idx * 2u);
      }
    }
    if (spec_.per_reg_preact_14) {
      emitLatBurst(out, 14, 1, stretch);
    }
    emitRegisterWord(out, rw, gw, bw, lat, spacer, stretch);
  };

  if (full_all_regs && spec_.rotating_reg_per_frame) {
    // Full boot configuration for Group C chips: emit the full init script once per profile word.
    for (uint8_t r = 0; r < n_regs; ++r) {
      for (uint8_t i = 0; i < spec_.init_step_count; ++i) {
        const InitStep &st = spec_.init_steps[i];
        switch (st.kind) {
          case InitStepKind::LAT_PULSES:
            emitLatBurst(out, st.param, st.spacer_clks, stretch);
            break;
          case InitStepKind::FIXED_WORD:
            emitRegisterWord(out, st.param, st.param, st.param, st.lat_clks, st.spacer_clks, stretch);
            break;
          case InitStepKind::PROFILE_ROTATING_ONE_REG:
          case InitStepKind::PROFILE_ALL_REGS:
            sendOneProfileReg(r, st.lat_clks, st.spacer_clks);
            break;
          case InitStepKind::PAUSE_US:
            for (uint16_t k = 0; k < 16u; ++k) out.push(applyPolarities(0));
            break;
        }
      }
    }
    return;
  }

  for (uint8_t i = 0; i < spec_.init_step_count; ++i) {
    const InitStep &st = spec_.init_steps[i];
    switch (st.kind) {
      case InitStepKind::LAT_PULSES:
        emitLatBurst(out, st.param, st.spacer_clks, stretch);
        break;
      case InitStepKind::FIXED_WORD:
        emitRegisterWord(out, st.param, st.param, st.param, st.lat_clks, st.spacer_clks, stretch);
        break;
      case InitStepKind::PROFILE_ALL_REGS:
        for (uint8_t r = 0; r < n_regs; ++r) {
          sendOneProfileReg(r, st.lat_clks, st.spacer_clks);
        }
        break;
      case InitStepKind::PROFILE_ROTATING_ONE_REG:
        sendOneProfileReg(static_cast<uint8_t>(reg_idx_for_rotating % n_regs),
                          st.lat_clks, st.spacer_clks);
        break;
      case InitStepKind::PAUSE_US:
        for (uint16_t k = 0; k < 16u; ++k) out.push(applyPolarities(0));
        break;
    }
  }
}

bool SpwmEncoder::encodeFullConfig(StreamWriter &out) const {
  emitInitSequence(out, true, 0);
  out.padToAlignment(32u, applyPolarities(0));
  return !out.overflow;
}

uint8_t SpwmEncoder::configPassCount() const {
  if (spec_.rotating_reg_per_frame &&
      profile_.word_count > 0 &&
      profile_.word_count <= MAX_CONFIG_REGS) {
    return profile_.word_count;
  }
  return 1u;
}

bool SpwmEncoder::encodeConfigPass(StreamWriter &out, uint8_t pass_index) const {
  emitInitSequence(out, false, pass_index);
  out.padToAlignment(2u, applyPolarities(0));
  return !out.overflow;
}

bool SpwmEncoder::mapChainToVirtual(uint16_t chain_col,
                                    uint16_t scan_row,
                                    uint8_t half,
                                    int16_t &out_x,
                                    int16_t &out_y) const {
  const uint16_t phys_panel_w = static_cast<uint16_t>(cfg_.panel_width + cfg_.sparse_col_count);
  if (phys_panel_w == 0) return false;

  const uint16_t total_panels = static_cast<uint16_t>(cfg_.panels_x * cfg_.panels_y);
  if (total_panels == 0) return false;

  uint16_t panel_idx = 0;
  uint16_t local_phys_col = chain_col;
  if (total_panels == 1u) {
    if (chain_col >= phys_panel_w) return false;
  } else {
    panel_idx = static_cast<uint16_t>(chain_col / phys_panel_w);
    if (panel_idx >= total_panels) return false;
    local_phys_col = static_cast<uint16_t>(chain_col % phys_panel_w);
  }
  if (isSparseColumn(local_phys_col)) {
    return false;
  }

  // Count how many sparse columns precede `local_phys_col` to compute logical column
  uint16_t skipped = 0;
  for (uint8_t i = 0; i < cfg_.sparse_col_count && i < MAX_SPARSE_COLUMNS; ++i) {
    if (cfg_.sparse_cols[i] < local_phys_col) ++skipped;
  }
  const uint16_t local_x = static_cast<uint16_t>(local_phys_col - skipped);
  if (local_x >= cfg_.panel_width) return false;

  uint16_t px = 0;
  uint16_t py = 0;
  bool flip_panel = false;
  if (total_panels > 1u) {
    // First bits shifted travel to the farthest panel in the chain
    const uint16_t far_idx = static_cast<uint16_t>(total_panels - 1u - panel_idx);
    py = static_cast<uint16_t>(far_idx / cfg_.panels_x);
    px = static_cast<uint16_t>(far_idx % cfg_.panels_x);
    if (cfg_.serpentine && (py & 1u)) {
      px = static_cast<uint16_t>(cfg_.panels_x - 1u - px);
      flip_panel = true;
    }
  }

  uint16_t local_y = static_cast<uint16_t>(scan_row + (half ? cfg_.scan_lines : 0u));
  uint16_t fx = flip_panel ? static_cast<uint16_t>(cfg_.panel_width - 1u - local_x) : local_x;
  uint16_t fy = flip_panel ? static_cast<uint16_t>(cfg_.panel_height - 1u - local_y) : local_y;

  int16_t vx = static_cast<int16_t>(px * cfg_.panel_width + fx);
  int16_t vy = static_cast<int16_t>(py * cfg_.panel_height + fy);

  if (cfg_.chain_origin == ChainOrigin::TOP_RIGHT || cfg_.chain_origin == ChainOrigin::BOTTOM_RIGHT) {
    vx = static_cast<int16_t>(cfg_.totalWidth() - 1 - vx);
  }
  if (cfg_.chain_origin == ChainOrigin::BOTTOM_LEFT || cfg_.chain_origin == ChainOrigin::BOTTOM_RIGHT) {
    vy = static_cast<int16_t>(cfg_.totalHeight() - 1 - vy);
  }

  if (vx < 0 || vy < 0 || vx >= cfg_.totalWidth() || vy >= cfg_.totalHeight()) {
    return false;
  }
  out_x = vx;
  out_y = vy;
  return true;
}

template <typename PixelFetcher>
bool SpwmEncoder::encodeFrameUploadImpl(StreamWriter &out,
                                        PixelFetcher fetch_rgb8,
                                        bool include_rotating_reg_header) {
  const uint16_t chips = cfg_.chipsPerLane();
  const uint16_t n_rows = (cfg_.scan_lines > 0) ? cfg_.scan_lines : 32;
  const uint32_t pass_clks = clocksPerScanPass();

  // 1. Optional rotating register header (Group C self-healing per-frame register refresh)
  if (include_rotating_reg_header && spec_.rotating_reg_per_frame && profile_.word_count > 0) {
    emitInitSequence(out, false, rotating_reg_index_);
    rotating_reg_index_ = static_cast<uint8_t>((rotating_reg_index_ + 1u) % profile_.word_count);
  }

  // 2. Optional opener OE burst (resets internal row counter on non-seamless starts)
  uint32_t scan_clk = 0;
  if (!spec_.seamless_scan_during_upload && spec_.first_oe_clks > 0) {
    for (uint16_t i = 0; i < spec_.first_oe_clks; ++i) {
      emitClock(out, BIT_OE, 1);
    }
  }

  // 3. Grayscale pixel upload:
  //    For each scan row (0..scan_lines-1), for each channel (0..15), for each chip (0..chips-1):
  //    shift 16 bits MSB-first on R1..B2, asserting LAT on the final `data_latch_clks` of the last chip.
  //    When `seamless_scan_during_upload` is enabled, superimpose `(OE | ABCDE)` from the
  //    continuous scan schedule at every clock so the panel never blanks or drifts out of sync!
  for (uint16_t row = 0; row < n_rows; ++row) {
    for (uint8_t ch = 0; ch < spec_.channels_per_chip; ++ch) {
      for (uint16_t chip = 0; chip < chips; ++chip) {
        const uint16_t chain_col = static_cast<uint16_t>(chip * spec_.channels_per_chip + ch);

        uint8_t r1 = 0, g1 = 0, b1 = 0, r2 = 0, g2 = 0, b2 = 0;
        int16_t vx = 0, vy = 0;
        if (mapChainToVirtual(chain_col, row, 0, vx, vy)) {
          fetch_rgb8(vx, vy, r1, g1, b1);
        }
        if (mapChainToVirtual(chain_col, row, 1, vx, vy)) {
          fetch_rgb8(vx, vy, r2, g2, b2);
        }

        uint8_t tr1, tg1, tb1, tr2, tg2, tb2;
        reorderRgb(cfg_.rgb_order, r1, g1, b1, tr1, tg1, tb1);
        reorderRgb(cfg_.rgb_order, r2, g2, b2, tr2, tg2, tb2);

        // Use transpose16x16 to turn 6 x 16-bit lane words into 16 parallel bus words
        uint16_t lanes[16] = {};
        lanes[0] = gray_lut_[tr1];
        lanes[1] = gray_lut_[tg1];
        lanes[2] = gray_lut_[tb1];
        lanes[3] = gray_lut_[tr2];
        lanes[4] = gray_lut_[tg2];
        lanes[5] = gray_lut_[tb2];
        transpose16x16(lanes);

        const bool is_last_chip = (chip == static_cast<uint16_t>(chips - 1u));
        for (int bit = 15; bit >= 0; --bit) {
          uint16_t word = lanes[bit] & MASK_RGB;
          if (is_last_chip && bit < spec_.data_latch_clks) {
            word |= BIT_LAT;
          }
          if (spec_.seamless_scan_during_upload && pass_clks > 0) {
            const uint32_t pass_pos = scan_clk % pass_clks;
            const uint16_t s_row = static_cast<uint16_t>(pass_pos / clks_per_row_);
            const uint16_t s_clk = static_cast<uint16_t>(pass_pos % clks_per_row_);
            word |= computeControlBits(s_row, s_clk);
            ++scan_clk;
          }
          emitClock(out, word, 1);
        }
      }

      // Optional post-channel-latch settle clocks (e.g., SM16380 = 1 clock)
      for (uint8_t sp = 0; sp < spec_.post_data_latch_spacer; ++sp) {
        uint16_t word = 0;
        if (spec_.seamless_scan_during_upload && pass_clks > 0) {
          const uint32_t pass_pos = scan_clk % pass_clks;
          word |= computeControlBits(static_cast<uint16_t>(pass_pos / clks_per_row_),
                                     static_cast<uint16_t>(pass_pos % clks_per_row_));
          ++scan_clk;
        }
        emitClock(out, word, 1);
      }
    }
  }

  // 4. VSYNC + seamless scan-pass padding:
  //    - For Group A (MBI5153 / FM6353): ensure GCLK/OE is LOW before emitting VSYNC.
  //    - For Group C (seamless): emit VSYNC while continuing scan clocks, then pad with
  //      blank RGB scan clocks until `scan_clk % pass_clks == 0` so handoff back to
  //      the idle ScanRing lands at row 0, clock 0 with zero phase drift!
  if (spec_.pause_gclk_for_vsync) {
    for (int i = 0; i < 8; ++i) emitClock(out, 0, 1);
    emitLatBurst(out, spec_.vsync_lat_clks, 8, 1);
  } else if (spec_.seamless_scan_during_upload && pass_clks > 0) {
    // Emit 1 LAT=0 separator clock so the final channel data latch never merges with VSYNC
    {
      const uint32_t pass_pos = scan_clk % pass_clks;
      uint16_t word = computeControlBits(static_cast<uint16_t>(pass_pos / clks_per_row_),
                                         static_cast<uint16_t>(pass_pos % clks_per_row_));
      emitClock(out, word, 1);
      ++scan_clk;
    }
    // Emit VSYNC LAT burst overlaid on the live scan clock
    for (uint8_t v = 0; v < spec_.vsync_lat_clks; ++v) {
      const uint32_t pass_pos = scan_clk % pass_clks;
      uint16_t word = BIT_LAT | computeControlBits(static_cast<uint16_t>(pass_pos / clks_per_row_),
                                                   static_cast<uint16_t>(pass_pos % clks_per_row_));
      emitClock(out, word, 1);
      ++scan_clk;
    }
    // Pad remainder of current scan pass so ScanRing starts cleanly at row 0, clk 0
    while ((scan_clk % pass_clks) != 0) {
      const uint32_t pass_pos = scan_clk % pass_clks;
      uint16_t word = computeControlBits(static_cast<uint16_t>(pass_pos / clks_per_row_),
                                         static_cast<uint16_t>(pass_pos % clks_per_row_));
      emitClock(out, word, 1);
      ++scan_clk;
    }
  } else {
    emitLatBurst(out, spec_.vsync_lat_clks, 4, 1);
  }

  out.padToAlignment(32u, applyPolarities(0));
  return !out.overflow;
}

bool SpwmEncoder::encodeFrameUploadRgb888(StreamWriter &out,
                                          const uint8_t *rgb888,
                                          bool include_rotating_reg_header) {
  if (!rgb888) return false;
  const uint16_t w = cfg_.totalWidth();
  auto fetcher = [rgb888, w](int16_t x, int16_t y, uint8_t &r, uint8_t &g, uint8_t &b) {
    const size_t idx = (static_cast<size_t>(y) * w + static_cast<size_t>(x)) * 3u;
    r = rgb888[idx + 0];
    g = rgb888[idx + 1];
    b = rgb888[idx + 2];
  };
  return encodeFrameUploadImpl(out, fetcher, include_rotating_reg_header);
}

bool SpwmEncoder::encodeFrameUploadRgb565(StreamWriter &out,
                                          const uint16_t *rgb565,
                                          bool include_rotating_reg_header) {
  if (!rgb565) return false;
  const uint16_t w = cfg_.totalWidth();
  auto fetcher = [rgb565, w](int16_t x, int16_t y, uint8_t &r, uint8_t &g, uint8_t &b) {
    const uint16_t c = rgb565[static_cast<size_t>(y) * w + static_cast<size_t>(x)];
    rgb565To888(c, r, g, b);
  };
  return encodeFrameUploadImpl(out, fetcher, include_rotating_reg_header);
}

void SpwmEncoder::encodeUploadSliceRgb565(uint16_t *dst,
                                          size_t start_clk,
                                          size_t clk_count,
                                          const uint16_t *rgb565) const {
  if (!dst || !rgb565 || clk_count == 0) return;

  const uint16_t chips = cfg_.chipsPerLane();
  const uint16_t n_rows = (cfg_.scan_lines > 0) ? cfg_.scan_lines : 32;
  const uint32_t chips_bits = static_cast<uint32_t>(chips) * spec_.word_bits;
  const uint32_t clks_per_ch = chips_bits + spec_.post_data_latch_spacer;
  const uint32_t clks_per_row_data = static_cast<uint32_t>(spec_.channels_per_chip) * clks_per_ch;
  const uint32_t total_data_clks = static_cast<uint32_t>(n_rows) * clks_per_row_data;
  const uint32_t pass_clks = clocksPerScanPass();
  const bool seamless = spec_.seamless_scan_during_upload && (pass_clks > 0) && (clks_per_row_ > 0);
  const uint16_t w = cfg_.totalWidth();

  StreamWriter sw;
  sw.reset(dst, clk_count * wordsPerClock());

  // Compute initial data and scan cursors once per slice instead of dividing on every bit
  uint16_t row = 0;
  uint8_t ch = 0;
  uint32_t rem_ch = 0;
  if (start_clk < total_data_clks && clks_per_row_data > 0 && clks_per_ch > 0) {
    row = static_cast<uint16_t>(start_clk / clks_per_row_data);
    const uint32_t rem_row = static_cast<uint32_t>(start_clk % clks_per_row_data);
    ch = static_cast<uint8_t>(rem_row / clks_per_ch);
    rem_ch = rem_row % clks_per_ch;
  }

  uint16_t s_row = 0;
  uint16_t s_clk = 0;
  if (seamless) {
    const uint32_t pass_pos = static_cast<uint32_t>(start_clk % pass_clks);
    s_row = static_cast<uint16_t>(pass_pos / clks_per_row_);
    s_clk = static_cast<uint16_t>(pass_pos % clks_per_row_);
  }

  auto advanceScan = [&]() {
    if (++s_clk >= clks_per_row_) {
      s_clk = 0;
      if (++s_row >= n_rows) s_row = 0;
    }
  };

  size_t emitted = 0;
  while (emitted < clk_count) {
    const size_t clk = start_clk + emitted;

    if (clk < total_data_clks && clks_per_ch > 0) {
      if (rem_ch < chips_bits && spec_.word_bits > 0) {
        const uint16_t chip = (spec_.word_bits == 16u)
                                  ? static_cast<uint16_t>(rem_ch >> 4)
                                  : static_cast<uint16_t>(rem_ch / spec_.word_bits);
        const uint32_t bit_in_chip = (spec_.word_bits == 16u)
                                         ? (rem_ch & 15u)
                                         : (rem_ch % spec_.word_bits);
        const uint32_t bits_left_in_chip = spec_.word_bits - bit_in_chip;
        size_t run = clk_count - emitted;
        if (run > bits_left_in_chip) run = bits_left_in_chip;

        const uint16_t chain_col = static_cast<uint16_t>(chip * spec_.channels_per_chip + ch);
        uint8_t r1 = 0, g1 = 0, b1 = 0, r2 = 0, g2 = 0, b2 = 0;
        int16_t vx = 0, vy = 0;
        if (mapChainToVirtual(chain_col, row, 0, vx, vy)) {
          rgb565To888(rgb565[static_cast<size_t>(vy) * w + static_cast<size_t>(vx)], r1, g1, b1);
        }
        if (mapChainToVirtual(chain_col, row, 1, vx, vy)) {
          rgb565To888(rgb565[static_cast<size_t>(vy) * w + static_cast<size_t>(vx)], r2, g2, b2);
        }
        uint8_t tr1, tg1, tb1, tr2, tg2, tb2;
        reorderRgb(cfg_.rgb_order, r1, g1, b1, tr1, tg1, tb1);
        reorderRgb(cfg_.rgb_order, r2, g2, b2, tr2, tg2, tb2);

        const bool is_last_chip = (chip == static_cast<uint16_t>(chips - 1u));
        if (spec_.word_bits == 16u) {
          uint16_t lanes[16] = {};
          lanes[0] = gray_lut_[tr1];
          lanes[1] = gray_lut_[tg1];
          lanes[2] = gray_lut_[tb1];
          lanes[3] = gray_lut_[tr2];
          lanes[4] = gray_lut_[tg2];
          lanes[5] = gray_lut_[tb2];
          transpose16x16(lanes);

          int bit = static_cast<int>(15u - bit_in_chip);
          for (size_t k = 0; k < run; ++k, --bit) {
            uint16_t word = lanes[bit] & MASK_RGB;
            if (is_last_chip && bit < spec_.data_latch_clks) {
              word |= BIT_LAT;
            }
            if (seamless) {
              word |= computeControlBits(s_row, s_clk);
              advanceScan();
            }
            emitClock(sw, word, 1);
          }
        } else {
          const uint16_t g0 = gray_lut_[tr1];
          const uint16_t g1v = gray_lut_[tg1];
          const uint16_t g2v = gray_lut_[tb1];
          const uint16_t g3 = gray_lut_[tr2];
          const uint16_t g4 = gray_lut_[tg2];
          const uint16_t g5 = gray_lut_[tb2];
          int bit = static_cast<int>(spec_.word_bits - 1u - bit_in_chip);
          for (size_t k = 0; k < run; ++k, --bit) {
            uint16_t word = 0;
            const uint16_t bmask = static_cast<uint16_t>(1u << bit);
            if (g0 & bmask) word |= BIT_R1;
            if (g1v & bmask) word |= BIT_G1;
            if (g2v & bmask) word |= BIT_B1;
            if (g3 & bmask) word |= BIT_R2;
            if (g4 & bmask) word |= BIT_G2;
            if (g5 & bmask) word |= BIT_B2;
            if (is_last_chip && bit < spec_.data_latch_clks) {
              word |= BIT_LAT;
            }
            if (seamless) {
              word |= computeControlBits(s_row, s_clk);
              advanceScan();
            }
            emitClock(sw, word, 1);
          }
        }

        rem_ch += static_cast<uint32_t>(run);
        if (rem_ch >= clks_per_ch) {
          rem_ch = 0;
          if (++ch >= spec_.channels_per_chip) {
            ch = 0;
            ++row;
          }
        }
        emitted += run;
      } else {
        // Post-channel-latch settle spacer clocks (e.g. SM16380 = 1 clock)
        const uint32_t sp_left = clks_per_ch - rem_ch;
        size_t run = clk_count - emitted;
        if (run > sp_left) run = sp_left;
        for (size_t k = 0; k < run; ++k) {
          uint16_t word = 0;
          if (seamless) {
            word |= computeControlBits(s_row, s_clk);
            advanceScan();
          }
          emitClock(sw, word, 1);
        }
        rem_ch += static_cast<uint32_t>(run);
        if (rem_ch >= clks_per_ch) {
          rem_ch = 0;
          if (++ch >= spec_.channels_per_chip) {
            ch = 0;
            ++row;
          }
        }
        emitted += run;
      }
      continue;
    }

    // VSYNC + trailing scan-pass alignment padding (matches encodeFrameUploadImpl):
    //   - Group A (pause_gclk_for_vsync): 8 GCLK=0 clocks, vsync_lat_clks LAT=1, 8 GCLK=0 clocks.
    //   - Seamless Group B/C: 1 LAT=0 separator clock (so the final channel's data latch
    //     never merges with VSYNC), then vsync_lat_clks LAT=1, then blank scan clocks.
    const size_t post_idx = clk - total_data_clks;
    uint16_t word = 0;
    if (spec_.pause_gclk_for_vsync) {
      if (post_idx >= 8u && post_idx < 8u + spec_.vsync_lat_clks) {
        word = BIT_LAT;
      }
    } else if (seamless) {
      word = computeControlBits(s_row, s_clk);
      advanceScan();
      if (post_idx >= 1u && post_idx < 1u + spec_.vsync_lat_clks) {
        word |= BIT_LAT;
      }
    } else {
      if (post_idx >= 1u && post_idx < 1u + spec_.vsync_lat_clks) {
        word = BIT_LAT;
      }
    }
    emitClock(sw, word, 1);
    ++emitted;
  }
}

}  // namespace spwm
