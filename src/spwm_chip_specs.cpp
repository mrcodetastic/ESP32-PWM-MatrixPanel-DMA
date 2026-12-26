// SPDX-License-Identifier: GPL-3.0-or-later
// Declarative S-PWM chip specifications for Groups A, B, and C.
// Timing & framing parameters synthesized from:
//   - mrcodetastic/ESP32-PWM-MatrixPanel-DMA (MBI5153GP)
//   - board707/DMD_STM32 (FM6353, ICN2153, FM6363, FM6373, DP3264, ICN2055, SM16380SH, ICND1065L)
//   - kingdo9/rpi-rgb-led-matrix_pwm_experiment (FM6373, ICND1065L, SM16380SH, FM6363, FM6353)
//   - StubbyDevs/sm16380-esp32s3-dma (SM16380SA/SH seamless scan-during-upload)
//   - LAutour/ESP32-HUB75-MatrixPanel-DMA-ICN2053 (ICN2053)

#include "spwm_chip_specs.h"
#include "spwm_cie_lut.h"

#include <ctype.h>
#include <string.h>

namespace spwm {

// 14-bit CIE-1931 luminance table (0..255 -> 0..16383)
const uint16_t kCie14BitLut[256] = {
      0,     7,    14,    21,    28,    36,    43,    50,    57,    64,    71,    78,    85,    93,   100,   107,
    114,   121,   128,   135,   142,   149,   157,   164,   172,   180,   189,   197,   206,   215,   225,   234,
    244,   254,   265,   276,   287,   298,   310,   322,   334,   346,   359,   373,   386,   400,   414,   428,
    443,   458,   474,   490,   506,   522,   539,   557,   574,   592,   610,   629,   648,   668,   688,   708,
    729,   750,   771,   793,   815,   838,   861,   885,   909,   933,   958,   983,  1009,  1035,  1061,  1088,
   1116,  1144,  1172,  1201,  1230,  1260,  1290,  1321,  1353,  1384,  1417,  1449,  1482,  1516,  1550,  1585,
   1621,  1656,  1693,  1729,  1767,  1805,  1843,  1882,  1922,  1962,  2003,  2044,  2085,  2128,  2171,  2214,
   2258,  2303,  2348,  2394,  2440,  2487,  2535,  2583,  2632,  2681,  2731,  2782,  2833,  2885,  2938,  2991,
   3045,  3099,  3154,  3210,  3266,  3323,  3381,  3439,  3498,  3558,  3618,  3679,  3741,  3803,  3867,  3930,
   3995,  4060,  4126,  4193,  4260,  4328,  4397,  4466,  4536,  4607,  4679,  4752,  4825,  4899,  4973,  5049,
   5125,  5202,  5280,  5358,  5437,  5517,  5598,  5680,  5762,  5845,  5929,  6014,  6100,  6186,  6273,  6361,
   6450,  6540,  6630,  6722,  6814,  6907,  7001,  7095,  7191,  7287,  7385,  7483,  7582,  7682,  7782,  7884,
   7986,  8090,  8194,  8299,  8405,  8512,  8620,  8729,  8838,  8949,  9060,  9173,  9286,  9400,  9516,  9632,
   9749,  9867,  9986, 10106, 10227, 10348, 10471, 10595, 10720, 10845, 10972, 11100, 11228, 11358, 11489, 11620,
  11753, 11887, 12021, 12157, 12294, 12432, 12570, 12710, 12851, 12993, 13136, 13279, 13424, 13570, 13718, 13866,
  14015, 14165, 14317, 14469, 14622, 14777, 14933, 15089, 15247, 15406, 15566, 15727, 15890, 16053, 16217, 16383,
};

namespace {

ChipSpec makeMbi5153Spec() {
  ChipSpec s{};
  s.chip = ChipType::MBI5153;
  s.name = "MBI5153";
  s.group = TimingGroup::GROUP_A_GCLK_DRIVEN;
  s.default_msb_bit = 14;
  s.msb_left_aligned = true;  // 14-bit placed in [15:2]
  s.data_latch_clks = 1;
  s.clks_per_row = 257;       // 257 GCLK pulses/row with GCLK multiplier ON (513 when OFF)
  s.first_oe_clks = 0;
  s.row_oe_clks = 257;
  s.oe_pulse_each_clk = true;
  s.mux_look_ahead_clks = 8;
  s.vsync_lat_clks = 3;
  s.pause_gclk_for_vsync = true;
  s.seamless_scan_during_upload = false;
  s.rotating_reg_per_frame = false;
  s.per_reg_preact_14 = true;
  s.incremental_lat_width = true; // Reg1=4, Reg2=8
  s.scan_patch_word_index = 0;
  s.scan_patch_mask = 0x1F00;
  s.scan_patch_shift = 8;
  s.config_clk_stretch = 2;
  s.init_step_count = 3;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 10, 0, 2}; // Soft reset (10 DCLK)
  s.init_steps[1] = {InitStepKind::PROFILE_ALL_REGS, 0, 4, 2};
  s.init_steps[2] = {InitStepKind::LAT_PULSES, 3, 0, 4};  // VSYNC
  return s;
}

ChipSpec makeFm6353Spec(ChipType id, const char *label) {
  ChipSpec s{};
  s.chip = id;
  s.name = label;
  s.group = TimingGroup::GROUP_A_GCLK_DRIVEN;
  s.default_msb_bit = 14;
  s.msb_left_aligned = false;
  s.data_latch_clks = 1;
  s.clks_per_row = 168;       // 138 GCLK pulses + 30 dead-time ticks for mux
  s.first_oe_clks = 0;
  s.row_oe_clks = 138;
  s.oe_pulse_each_clk = true;
  s.mux_look_ahead_clks = 12;
  s.vsync_lat_clks = 3;
  s.pause_gclk_for_vsync = true;
  s.seamless_scan_during_upload = false;
  s.rotating_reg_per_frame = false;
  s.per_reg_preact_14 = true;
  s.incremental_lat_width = true; // Reg0..4 -> LAT width 2, 4, 6, 8, 10
  s.scan_patch_word_index = 1;
  s.scan_patch_mask = 0x1F00;
  s.scan_patch_shift = 8;
  s.config_clk_stretch = 2;
  s.init_step_count = 4;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 14, 0, 1}; // Pre-active
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 12, 0, 1}; // Enable all outputs
  s.init_steps[2] = {InitStepKind::LAT_PULSES, 3, 0, 1};  // VSYNC
  s.init_steps[3] = {InitStepKind::PROFILE_ALL_REGS, 0, 2, 1};
  return s;
}

ChipSpec makeIcn2053Spec() {
  ChipSpec s = makeFm6353Spec(ChipType::ICN2053, "ICN2053");
  s.clks_per_row = 152;
  s.row_oe_clks = 138;
  return s;
}

ChipSpec makeFm6363Spec() {
  ChipSpec s{};
  s.chip = ChipType::FM6363;
  s.name = "FM6363";
  s.group = TimingGroup::GROUP_B_LINKED_MULTI_OE;
  s.default_msb_bit = 13;
  s.msb_left_aligned = false;
  s.data_latch_clks = 1;
  s.clks_per_row = 212;       // 74 OE pulses inside 212 continuous CLK cycle
  s.first_oe_clks = 78;
  s.row_oe_clks = 74;
  s.oe_pulse_each_clk = true;
  s.mux_look_ahead_clks = 16;
  s.vsync_lat_clks = 3;
  s.pause_gclk_for_vsync = false;
  s.seamless_scan_during_upload = true;
  s.inter_frame_idle_us = 100;
  s.rotating_reg_per_frame = false;
  s.reverse_last_word_first = true;
  s.per_reg_preact_14 = true;
  s.incremental_lat_width = true;
  s.scan_patch_word_index = 1;
  s.scan_patch_mask = 0x1F00;
  s.scan_patch_shift = 8;
  s.config_clk_stretch = 2;
  s.init_step_count = 4;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 14, 0, 1};
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 12, 0, 1};
  s.init_steps[2] = {InitStepKind::LAT_PULSES, 3, 0, 1};
  s.init_steps[3] = {InitStepKind::PROFILE_ALL_REGS, 0, 2, 1};
  return s;
}

ChipSpec makeFm6373Spec() {
  ChipSpec s{};
  s.chip = ChipType::FM6373;
  s.name = "FM6373";
  s.group = TimingGroup::GROUP_C_DCLK_SINGLE_OE;
  s.default_msb_bit = 14;
  s.msb_left_aligned = false;
  s.data_latch_clks = 1;
  s.clks_per_row = 112;       // Verified kingdo9 / danbrun / DMD_STM32
  s.first_oe_clks = 12;
  s.row_oe_clks = 4;
  s.oe_pulse_each_clk = false;
  s.mux_look_ahead_clks = 16;
  s.vsync_lat_clks = 3;
  s.seamless_scan_during_upload = true;
  s.inter_frame_idle_us = 300;
  s.rotating_reg_per_frame = true;
  s.scan_patch_word_index = 2; // Word 2 is 0x02xx (scan_lines - 1) in 47-word RCFGX catalog
  s.scan_patch_mask = 0x00FF;
  s.scan_patch_shift = 0;
  s.config_clk_stretch = 2;
  s.init_step_count = 8;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 3, 0, 1};
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 11, 0, 1};
  s.init_steps[2] = {InitStepKind::LAT_PULSES, 14, 0, 1};
  s.init_steps[3] = {InitStepKind::FIXED_WORD, 0x00AA, 5, 0};
  s.init_steps[4] = {InitStepKind::FIXED_WORD, 0x01AA, 5, 0};
  s.init_steps[5] = {InitStepKind::PROFILE_ROTATING_ONE_REG, 0, 5, 0};
  s.init_steps[6] = {InitStepKind::FIXED_WORD, 0x0055, 5, 0};
  s.init_steps[7] = {InitStepKind::FIXED_WORD, 0x0155, 5, 0};
  return s;
}

ChipSpec makeSm16380Spec() {
  ChipSpec s{};
  s.chip = ChipType::SM16380;
  s.name = "SM16380";
  s.group = TimingGroup::GROUP_C_DCLK_SINGLE_OE;
  s.default_msb_bit = 13;
  s.msb_left_aligned = false;
  s.data_latch_clks = 1;
  s.post_data_latch_spacer = 1; // Settle clock after LAT (CorruptName / StubbyDevs)
  s.clks_per_row = 232;         // 32 rows x 232 = 7424 clks/pass
  s.first_oe_clks = 10;
  s.row_oe_clks = 4;
  s.oe_pulse_each_clk = false;
  s.mux_look_ahead_clks = 28;
  s.vsync_lat_clks = 3;
  s.seamless_scan_during_upload = true;
  s.inter_frame_idle_us = 0;
  s.rotating_reg_per_frame = true;
  s.scan_patch_word_index = 0;  // Word 0 is 0x02xx
  s.scan_patch_mask = 0x00FF;
  s.scan_patch_shift = 0;
  s.config_clk_stretch = 6;     // ~1.2 us config clock at 10 Mwords/s
  s.init_step_count = 8;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 3, 0, 8};
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 14, 0, 8};
  s.init_steps[2] = {InitStepKind::FIXED_WORD, 0x00AA, 5, 8};
  s.init_steps[3] = {InitStepKind::FIXED_WORD, 0x01AA, 5, 8};
  s.init_steps[4] = {InitStepKind::PROFILE_ROTATING_ONE_REG, 0, 5, 8};
  s.init_steps[5] = {InitStepKind::FIXED_WORD, 0xF003, 5, 8};
  s.init_steps[6] = {InitStepKind::FIXED_WORD, 0x0055, 5, 8};
  s.init_steps[7] = {InitStepKind::FIXED_WORD, 0x0155, 5, 8};
  return s;
}

ChipSpec makeDp3264Spec() {
  ChipSpec s{};
  s.chip = ChipType::DP3264;
  s.name = "DP3264";
  s.group = TimingGroup::GROUP_C_DCLK_SINGLE_OE;
  s.default_msb_bit = 13;
  s.msb_left_aligned = false;
  s.data_latch_clks = 1;
  s.clks_per_row = 232;
  s.first_oe_clks = 12;
  s.row_oe_clks = 4;
  s.oe_pulse_each_clk = false;
  s.mux_look_ahead_clks = 28;
  s.vsync_lat_clks = 3;
  s.seamless_scan_during_upload = true;
  s.rotating_reg_per_frame = true;
  s.scan_patch_word_index = 0;  // 0x02xx
  s.scan_patch_mask = 0x00FF;
  s.scan_patch_shift = 0;
  s.config_clk_stretch = 4;
  s.init_step_count = 3;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 3, 0, 8};
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 14, 0, 8};
  s.init_steps[2] = {InitStepKind::PROFILE_ROTATING_ONE_REG, 0, 5, 8};
  return s;
}

ChipSpec makeIcnd2055Spec() {
  ChipSpec s = makeFm6373Spec();
  s.chip = ChipType::ICND2055;
  s.name = "ICND2055";
  s.default_msb_bit = 13;
  s.clks_per_row = 228;
  s.mux_look_ahead_clks = 28;
  return s;
}

ChipSpec makeIcnd1065lSpec() {
  ChipSpec s = makeFm6373Spec();
  s.chip = ChipType::ICND1065L;
  s.name = "ICND1065L";
  s.default_msb_bit = 12;
  s.clks_per_row = 52;
  s.mux_look_ahead_clks = 12;
  s.inter_frame_idle_us = 200;
  s.init_steps[0] = {InitStepKind::LAT_PULSES, 3, 0, 12};
  s.init_steps[1] = {InitStepKind::LAT_PULSES, 11, 0, 3};
  s.init_steps[2] = {InitStepKind::LAT_PULSES, 14, 0, 9};
  return s;
}

const ChipSpec *getSpecTable() {
  static const ChipSpec kSpecs[static_cast<size_t>(ChipType::COUNT)] = {
      makeMbi5153Spec(),
      makeFm6353Spec(ChipType::FM6353, "FM6353"),
      makeFm6353Spec(ChipType::ICN2153, "ICN2153"),
      makeIcn2053Spec(),
      makeFm6363Spec(),
      makeFm6373Spec(),
      makeSm16380Spec(),
      makeDp3264Spec(),
      makeIcnd2055Spec(),
      makeIcnd1065lSpec(),
  };
  return kSpecs;
}

bool eqIgnoreCase(const char *a, const char *b) {
  if (!a || !b) return false;
  while (*a && *b) {
    if (tolower(static_cast<unsigned char>(*a)) !=
        tolower(static_cast<unsigned char>(*b))) {
      return false;
    }
    ++a;
    ++b;
  }
  return *a == '\0' && *b == '\0';
}

}  // namespace

const ChipSpec &getChipSpec(ChipType chip) {
  size_t idx = static_cast<size_t>(chip);
  if (idx >= static_cast<size_t>(ChipType::COUNT)) {
    idx = static_cast<size_t>(ChipType::FM6373);
  }
  return getSpecTable()[idx];
}

bool parseChipName(const char *name, ChipType &out_chip) {
  if (!name) return false;
  if (eqIgnoreCase(name, "MBI5153") || eqIgnoreCase(name, "MBI5153GP") || eqIgnoreCase(name, "MBI5152")) {
    out_chip = ChipType::MBI5153; return true;
  }
  if (eqIgnoreCase(name, "FM6353")) { out_chip = ChipType::FM6353; return true; }
  if (eqIgnoreCase(name, "ICN2153") || eqIgnoreCase(name, "ICND2153")) { out_chip = ChipType::ICN2153; return true; }
  if (eqIgnoreCase(name, "ICN2053") || eqIgnoreCase(name, "ICND2053")) { out_chip = ChipType::ICN2053; return true; }
  if (eqIgnoreCase(name, "FM6363") || eqIgnoreCase(name, "FM6363C") || eqIgnoreCase(name, "FM6363B")) {
    out_chip = ChipType::FM6363; return true;
  }
  if (eqIgnoreCase(name, "FM6373") || eqIgnoreCase(name, "FM6373D")) { out_chip = ChipType::FM6373; return true; }
  if (eqIgnoreCase(name, "SM16380") || eqIgnoreCase(name, "SM16380SA") || eqIgnoreCase(name, "SM16380SH")) {
    out_chip = ChipType::SM16380; return true;
  }
  if (eqIgnoreCase(name, "DP3264") || eqIgnoreCase(name, "DP3264S") || eqIgnoreCase(name, "DP3269") ||
      eqIgnoreCase(name, "DP3364") || eqIgnoreCase(name, "DP3369")) {
    out_chip = ChipType::DP3264; return true;
  }
  if (eqIgnoreCase(name, "ICN2055") || eqIgnoreCase(name, "ICND2055")) { out_chip = ChipType::ICND2055; return true; }
  if (eqIgnoreCase(name, "ICN1065") || eqIgnoreCase(name, "ICND1065") || eqIgnoreCase(name, "ICND1065L")) {
    out_chip = ChipType::ICND1065L; return true;
  }
  return false;
}

const char *chipName(ChipType chip) {
  return getChipSpec(chip).name;
}

const char *rowMuxName(RowMuxType mux) {
  switch (mux) {
    case RowMuxType::BINARY_ABCDE:       return "BINARY_ABCDE";
    case RowMuxType::SHIFTREG_ABC_TYPE1: return "SHIFTREG_ABC_TYPE1";
    case RowMuxType::SHIFTREG_ABC_TYPE2: return "SHIFTREG_ABC_TYPE2";
    case RowMuxType::SHIFTREG_AC_2WIRE:  return "SHIFTREG_AC_2WIRE";
  }
  return "UNKNOWN";
}

const char *timingGroupName(TimingGroup group) {
  switch (group) {
    case TimingGroup::GROUP_A_GCLK_DRIVEN:     return "GROUP_A (GCLK-PWM)";
    case TimingGroup::GROUP_B_LINKED_MULTI_OE: return "GROUP_B (DCLK + Multi-OE)";
    case TimingGroup::GROUP_C_DCLK_SINGLE_OE:  return "GROUP_C (DCLK + 4-CLK OE)";
  }
  return "UNKNOWN";
}

}  // namespace spwm
