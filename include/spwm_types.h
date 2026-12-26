// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-PWM-MatrixPanel-DMA — Unified S-PWM HUB75E DMA Library
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace spwm {

// ---------------------------------------------------------------------------
// 16-bit parallel DMA bus bit assignments (14-pin HUB75E + optional debug/gate)
// ---------------------------------------------------------------------------
constexpr uint16_t BIT_R1   = (1u << 0);
constexpr uint16_t BIT_G1   = (1u << 1);
constexpr uint16_t BIT_B1   = (1u << 2);
constexpr uint16_t BIT_R2   = (1u << 3);
constexpr uint16_t BIT_G2   = (1u << 4);
constexpr uint16_t BIT_B2   = (1u << 5);
constexpr uint16_t BIT_A    = (1u << 6);
constexpr uint16_t BIT_B    = (1u << 7);
constexpr uint16_t BIT_C    = (1u << 8);
constexpr uint16_t BIT_D    = (1u << 9);
constexpr uint16_t BIT_E    = (1u << 10);
constexpr uint16_t BIT_LAT  = (1u << 11);
constexpr uint16_t BIT_OE   = (1u << 12);
constexpr uint16_t BIT_CLK  = (1u << 13); // Embedded software-shaped CLK (when Hardware PCLK disabled)
constexpr uint16_t BIT_DBG  = (1u << 14); // Optional scope trigger
constexpr uint16_t BIT_GATE = (1u << 15); // Optional P4 PARLIO clock gate

constexpr uint16_t MASK_RGB1  = BIT_R1 | BIT_G1 | BIT_B1;
constexpr uint16_t MASK_RGB2  = BIT_R2 | BIT_G2 | BIT_B2;
constexpr uint16_t MASK_RGB   = MASK_RGB1 | MASK_RGB2;
constexpr uint16_t MASK_RED   = BIT_R1 | BIT_R2;
constexpr uint16_t MASK_GREEN = BIT_G1 | BIT_G2;
constexpr uint16_t MASK_BLUE  = BIT_B1 | BIT_B2;
constexpr uint16_t MASK_ADDR  = BIT_A | BIT_B | BIT_C | BIT_D | BIT_E;

constexpr size_t MAX_CONFIG_REGS     = 48;
constexpr size_t MAX_INIT_STEPS      = 16;
constexpr size_t MAX_SPARSE_COLUMNS  = 16;
constexpr size_t MAX_CHAINED_PANELS  = 4;

// ---------------------------------------------------------------------------
// Supported S-PWM column driver ICs
// ---------------------------------------------------------------------------
enum class ChipType : uint8_t {
  // Group A: GCLK (OE) drives PWM & row counting; DCLK shifts data only
  MBI5153 = 0,
  FM6353,     // Also compatible with ICND2153
  ICN2153,
  ICN2053,

  // Group B: Continuous DCLK for PWM + linked multi-pulse OE packet per row
  FM6363,

  // Group C: Continuous DCLK for PWM + single 4-CLK OE pulse per row
  FM6373,
  SM16380,    // SM16380SA / SM16380SH
  DP3264,     // DP3264 / DP3269 / DP3356 / DP3364 / DP3369
  ICND2055,
  ICND1065L,

  COUNT
};

// ---------------------------------------------------------------------------
// Hardware signaling group (determines scan/upload/OE choreography)
// ---------------------------------------------------------------------------
enum class TimingGroup : uint8_t {
  GROUP_A_GCLK_DRIVEN = 0,    // MBI5153, FM6353, ICN2153, ICN2053
  GROUP_B_LINKED_MULTI_OE,    // FM6363
  GROUP_C_DCLK_SINGLE_OE      // FM6373, SM16380, DP3264, ICND2055, ICND1065L
};

// ---------------------------------------------------------------------------
// Row multiplexer / scan decoder IC topology
// ---------------------------------------------------------------------------
enum class RowMuxType : uint8_t {
  BINARY_ABCDE = 0,     // 74HC138, SM5166P/PF, TC7258, TC7262G (5-bit binary 0..31)
  SHIFTREG_ABC_TYPE1,   // DP32019B, DP32020B, SM5368, HX6158HSP (A=CLK, B=EN, C=DATA, centered A pulse)
  SHIFTREG_ABC_TYPE2,   // TC7559KB / DP32020A variant (B leads A by 2 clocks)
  SHIFTREG_AC_2WIRE     // 2-wire walking-bit decoder (A=CLK, C=DATA, no B enable)
};

// ---------------------------------------------------------------------------
// Clock generation mode for the 16-bit parallel DMA bus
// ---------------------------------------------------------------------------
enum class ClockMode : uint8_t {
  EMBEDDED_BIT13 = 0,   // CLK is bus bit 13 (2+ bus words per panel CLK; full edge control)
  HARDWARE_PCLK         // Dedicated hardware PCLK/WS strobe (1 bus word per panel CLK)
};

// ---------------------------------------------------------------------------
// DMA transport buffering strategy
// ---------------------------------------------------------------------------
enum class TransportMode : uint8_t {
  AUTO = 0,             // PSRAM Descriptor-Splice on S3/P4 if PSRAM present; else SRAM Bounce-Ring
  DESCRIPTOR_SPLICE,    // Internal-SRAM scan ring + double-buffered PSRAM upload programs
  SRAM_BOUNCE_RING      // Multi-slot internal-SRAM ring (zero PSRAM required; Classic ESP32 / S2 / S3)
};

// ---------------------------------------------------------------------------
// Color channel ordering & multi-panel chain geometry
// ---------------------------------------------------------------------------
enum class RgbOrder : uint8_t {
  RGB = 0,
  RBG,
  GRB,
  GBR,
  BRG,
  BGR
};

enum class ChainOrigin : uint8_t {
  TOP_LEFT = 0,
  TOP_RIGHT,
  BOTTOM_LEFT,
  BOTTOM_RIGHT
};

// ---------------------------------------------------------------------------
// HUB75E 14-pin GPIO map
// ---------------------------------------------------------------------------
struct Pins {
  int8_t r1  = -1;
  int8_t g1  = -1;
  int8_t b1  = -1;
  int8_t r2  = -1;
  int8_t g2  = -1;
  int8_t b2  = -1;
  int8_t a   = -1;
  int8_t b   = -1;
  int8_t c   = -1;
  int8_t d   = -1;
  int8_t e   = -1;
  int8_t lat = -1;
  int8_t oe  = -1;
  int8_t clk = -1;
  int8_t dbg = -1;  // Optional debug/scope trigger GPIO

  // Seengreat RGB Matrix Adapter Board (E) V2.x — ESP32-S3 DevKitC-1 socket
  static constexpr Pins seengreatS3() {
    return Pins{18, 8, 17, 16, 1, 15, 7, 48, 6, 47, 2, 21, 4, 5, -1};
  }

  // Waveshare ESP32-S3-RGB-Matrix / common S3 breakout
  static constexpr Pins genericS3() {
    return Pins{42, 41, 40, 38, 39, 37, 45, 36, 48, 35, 21, 47, 14, 2, -1};
  }

  // Waveshare ESP32-P4-WIFI6 / Nano on Seengreat Pico Adapter
  static constexpr Pins seengreatP4() {
    return Pins{2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, -1};
  }

  // Classic ESP32 (ESP32-Trinity / standard HUB75 shield — all pins <= GPIO31)
  static constexpr Pins trinityESP32() {
    return Pins{25, 26, 27, 14, 12, 13, 23, 19, 5, 17, 18, 4, 15, 16, -1};
  }

  // WeMos Lolin S2 Mini
  static constexpr Pins lolinS2Mini() {
    return Pins{18, 21, 16, 17, 1, 2, 39, 40, 36, 33, 34, 37, 38, 35, -1};
  }
};

// ---------------------------------------------------------------------------
// Declarative register initialization script step
// ---------------------------------------------------------------------------
enum class InitStepKind : uint8_t {
  LAT_PULSES = 0,             // Hold LAT=1 for `param` clocks, then `spacer_clks` low clocks
  FIXED_WORD,                 // Broadcast 16-bit `word` to all chips, LAT high for `lat_clks`
  PROFILE_ALL_REGS,           // Send all registers from active profile (using chip's LAT rule)
  PROFILE_ROTATING_ONE_REG,   // Send 1 rotating register word (R/G/B per-lane) per frame
  PAUSE_US                    // Hold CLK=0 idle for `param` microseconds (via shared pause descriptors)
};

struct InitStep {
  InitStepKind kind       = InitStepKind::LAT_PULSES;
  uint16_t     param      = 0;  // Pulse count (LAT_PULSES), 16-bit word (FIXED_WORD), or us (PAUSE_US)
  uint8_t      lat_clks   = 0;  // Tail LAT width for FIXED_WORD / PROFILE_*
  uint8_t      spacer_clks = 0; // Trailing LAT=0, RGB=0 clocks
};

// ---------------------------------------------------------------------------
// Per-chip register profile (R, G, B lanes — up to 48 x 16-bit words each)
// ---------------------------------------------------------------------------
struct RegisterProfile {
  uint16_t    reg_id        = 0;        // Original catalog regtypeN ID
  ChipType    chip          = ChipType::FM6373;
  uint8_t     scan_lines    = 32;       // Target scan rate (e.g., 16, 20, 32, 64)
  uint8_t     word_count    = 0;        // Number of valid 16-bit words per lane
  uint8_t     msb_bit_pos   = 14;       // Active grayscale MSB bit (12..16)
  const char *label         = nullptr;  // Human-readable panel/IC description
  uint16_t    r[MAX_CONFIG_REGS] = {};
  uint16_t    g[MAX_CONFIG_REGS] = {};
  uint16_t    b[MAX_CONFIG_REGS] = {};
};

// ---------------------------------------------------------------------------
// Declarative S-PWM chip specification
// ---------------------------------------------------------------------------
struct ChipSpec {
  ChipType    chip                      = ChipType::FM6373;
  const char *name                      = "FM6373";
  TimingGroup group                     = TimingGroup::GROUP_C_DCLK_SINGLE_OE;

  // Grayscale data format
  uint8_t     channels_per_chip         = 16;
  uint8_t     word_bits                 = 16;
  uint8_t     default_msb_bit           = 14; // 14 -> bits [13:0] or [15:2], 13 -> [12:0], 12 -> [11:0]
  bool        msb_left_aligned          = true; // true: shift into bits [15..16-depth]; false: [msb-1..0]
  uint8_t     data_latch_clks           = 1;    // LAT high on last N bits of each (row, ch) chain
  uint8_t     post_data_latch_spacer    = 0;    // Extra dummy clocks after each channel latch (SM16380=1)

  // Scan / OE / row-switching timing
  uint16_t    clks_per_row              = 112;  // Total CLK (or GCLK) cycles per scan row
  uint16_t    first_oe_clks             = 12;   // Opener OE burst length (0 if unused)
  uint16_t    row_oe_clks               = 4;    // Active OE pulse length per row (Group A/B/C)
  bool        oe_pulse_each_clk         = false;// true for Group A/B (OE toggles per CLK), false for Group C (held HIGH)
  uint16_t    mux_look_ahead_clks       = 16;   // Clocks before OE pulse where row mux switches
  uint8_t     vsync_lat_clks            = 3;    // VSYNC LAT width in clocks (2 or 3)
  bool        pause_gclk_for_vsync      = false;// MBI5153: GCLK must be LOW before/during VSYNC
  bool        seamless_scan_during_upload = true; // Superimpose OE & mux into pixel upload stream
  uint16_t    inter_frame_idle_us       = 0;    // Optional inter-frame CLK=0 pause (e.g. 300 us for FM6373)

  // Config register loading cadence & framing
  bool        rotating_reg_per_frame    = true; // Group C: 1 rotating reg per frame; Group A/B: all at boot/refresh
  bool        reverse_last_word_first   = false;// FM6363 RCFGX word ordering
  bool        per_reg_preact_14         = false;// FM6353/FM6363: send 14-CLK PRE_ACT before every reg
  bool        incremental_lat_width     = false;// MBI5153/FM6353/FM6363: LAT width = 2 + 2*reg_idx (or 4, 8)
  uint8_t     scan_patch_word_index     = 0;    // Which profile word holds (scan_lines - 1)
  uint16_t    scan_patch_mask           = 0x00FF;
  uint8_t     scan_patch_shift          = 0;
  uint8_t     config_clk_stretch        = 4;    // Bus words per config CLK half-cycle (slower reliable config)

  // Pre-frame / config init steps
  uint8_t     init_step_count           = 0;
  InitStep    init_steps[MAX_INIT_STEPS] = {};
};

// ---------------------------------------------------------------------------
// Top-level panel & driver configuration
// ---------------------------------------------------------------------------
struct PanelConfig {
  ChipType      chip             = ChipType::FM6373;
  RowMuxType    row_mux          = RowMuxType::BINARY_ABCDE;
  ClockMode     clock_mode       = ClockMode::EMBEDDED_BIT13;
  TransportMode transport        = TransportMode::AUTO;
  RgbOrder      rgb_order        = RgbOrder::RGB;

  // Single panel physical geometry
  uint16_t      panel_width      = 128;
  uint16_t      panel_height     = 64;
  uint8_t       scan_lines       = 32;   // 1/32 scan (32 rows per half-panel)

  // Multi-panel chaining
  uint8_t       panels_x         = 1;
  uint8_t       panels_y         = 1;
  ChainOrigin   chain_origin     = ChainOrigin::TOP_LEFT;
  bool          serpentine       = false;

  // Bus & clock tuning
  uint32_t      bus_freq_hz      = 10000000; // 10 Mwords/s -> 5 MHz panel CLK in EMBEDDED_BIT13 mode
  bool          invert_clk       = false;
  bool          invert_oe        = false;
  uint8_t       brightness       = 255;      // 0..255 global CIE brightness scalar

  // Fine-tuning overrides (0 = use ChipSpec default)
  uint16_t      profile_reg_id   = 0;        // 0 = chip default profile; >0 = specific regtypeN
  bool          use_rgb_channel_regs = true; // true: distinct R/G/B regs; false: broadcast R to all lanes
  uint16_t      override_clks_per_row = 0;
  int16_t       override_mux_look_ahead = -1; // -1 = use ChipSpec default
  uint8_t       override_msb_bit = 0;        // 0 = use profile/chip default

  // Optional sparse/unbonded column positions (e.g. 172x86 ICND1065L: {20, 52, 100, 148})
  uint8_t       sparse_col_count = 0;
  uint16_t      sparse_cols[MAX_SPARSE_COLUMNS] = {};

  // Pinout
  Pins          pins             = Pins::seengreatS3();

  // Derived helpers
  uint16_t totalWidth() const { return static_cast<uint16_t>(panel_width * panels_x); }
  uint16_t totalHeight() const { return static_cast<uint16_t>(panel_height * panels_y); }
  uint16_t physicalChainWidth() const {
    return static_cast<uint16_t>((panel_width + sparse_col_count) * panels_x * panels_y);
  }
  uint16_t chipsPerLane() const {
    uint16_t w = physicalChainWidth();
    return static_cast<uint16_t>((w + 15) / 16);
  }
};

// ---------------------------------------------------------------------------
// Runtime telemetry & diagnostics
// ---------------------------------------------------------------------------
struct DriverStats {
  uint32_t frames_uploaded   = 0;
  uint32_t scan_eofs         = 0;
  uint32_t dma_restarts      = 0;
  uint32_t dma_underruns     = 0;
  uint32_t last_encode_us    = 0;
  uint32_t last_upload_us    = 0;
  uint32_t psram_bytes_used  = 0;
  uint32_t sram_bytes_used   = 0;
};

}  // namespace spwm
