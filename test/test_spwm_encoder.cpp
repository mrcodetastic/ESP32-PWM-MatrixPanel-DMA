// SPDX-License-Identifier: GPL-3.0-or-later
// Native PC unit test suite verifying S-PWM waveform encoding across Groups A/B/C,
// Binary & ShiftReg row multiplexers, sparse columns, chaining, and Register Finder.

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

#include "ESP32-SPWM-MatrixPanel-DMA.h"

using namespace spwm;

static int g_tests_passed = 0;

#define RUN_TEST(fn)                         \
  do {                                       \
    printf("  [TEST] %s ... ", #fn);         \
    fn();                                    \
    printf("PASS\n");                        \
    ++g_tests_passed;                        \
  } while (0)

// Count rising edges of a bit mask in a 16-bit DMA stream
static size_t countRisingEdges(const std::vector<uint16_t> &stream, uint16_t mask) {
  size_t edges = 0;
  bool prev = false;
  for (uint16_t w : stream) {
    bool cur = (w & mask) != 0;
    if (cur && !prev) ++edges;
    prev = cur;
  }
  return edges;
}

static void testGroupA_Mbi5153ScanAndConfig() {
  PanelConfig cfg;
  cfg.chip = ChipType::MBI5153;
  cfg.row_mux = RowMuxType::BINARY_ABCDE;
  cfg.clock_mode = ClockMode::EMBEDDED_BIT13;
  cfg.panel_width = 80;
  cfg.panel_height = 40;
  cfg.scan_lines = 20;

  SpwmEncoder enc;
  const ChipSpec &spec = getChipSpec(cfg.chip);
  const RegisterProfile *prof = findBuiltInProfile(cfg.chip, cfg.scan_lines);
  assert(prof != nullptr);
  enc.configure(cfg, spec, *prof);

  std::vector<uint16_t> scan(enc.estimateScanRingWords(), 0);
  StreamWriter sw;
  sw.reset(scan.data(), scan.size());
  assert(enc.encodeScanRing(sw));
  scan.resize(sw.count);

  // DMA alignment to 32 words (64 bytes)
  assert((scan.size() % 32u) == 0);
  // Group A idle scan must keep DCLK (BIT_CLK) completely LOW while toggling GCLK (BIT_OE)
  assert(countRisingEdges(scan, BIT_CLK) == 0);
  const size_t expected_gclk = static_cast<size_t>(cfg.scan_lines) * spec.row_oe_clks;
  assert(countRisingEdges(scan, BIT_OE) == expected_gclk);

  // Full config must emit DCLK edges and LAT pulses
  std::vector<uint16_t> conf(enc.estimateConfigProgramWords(), 0);
  sw.reset(conf.data(), conf.size());
  assert(enc.encodeFullConfig(sw));
  conf.resize(sw.count);
  assert(countRisingEdges(conf, BIT_CLK) > 100);
  assert(countRisingEdges(conf, BIT_LAT) >= 4);
}

static void testGroupB_Fm6363ScanRing() {
  PanelConfig cfg;
  cfg.chip = ChipType::FM6363;
  cfg.row_mux = RowMuxType::SHIFTREG_ABC_TYPE2;
  cfg.panel_width = 128;
  cfg.panel_height = 64;
  cfg.scan_lines = 32;

  SpwmEncoder enc;
  const ChipSpec &spec = getChipSpec(cfg.chip);
  const RegisterProfile *prof = findBuiltInProfile(cfg.chip, cfg.scan_lines);
  assert(prof != nullptr);
  enc.configure(cfg, spec, *prof);

  std::vector<uint16_t> scan(enc.estimateScanRingWords(), 0);
  StreamWriter sw;
  sw.reset(scan.data(), scan.size());
  assert(enc.encodeScanRing(sw));
  scan.resize(sw.count);

  // Group B: continuous DCLK = 32 * 212 = 6784 clocks; 74 OE pulses per row = 2368 OE pulses
  assert(countRisingEdges(scan, BIT_CLK) == 32u * 212u);
  assert(countRisingEdges(scan, BIT_OE) == 32u * 74u);
  // ShiftReg mux: 1 A-clock pulse per row = 32 pulses; 1 C walking-bit pulse per pass
  assert(countRisingEdges(scan, BIT_A) == 32u);
  assert(countRisingEdges(scan, BIT_C) == 1u);
}

static void testGroupC_Fm6373SeamlessUploadAndRotatingRegs() {
  PanelConfig cfg;
  cfg.chip = ChipType::FM6373;
  cfg.row_mux = RowMuxType::SHIFTREG_ABC_TYPE1;
  cfg.panel_width = 128;
  cfg.panel_height = 64;
  cfg.scan_lines = 32;

  SpwmEncoder enc;
  const ChipSpec &spec = getChipSpec(cfg.chip);
  const RegisterProfile *prof = findBuiltInProfile(cfg.chip, cfg.scan_lines, 7);
  assert(prof != nullptr && prof->reg_id == 7 && prof->word_count == 47);
  enc.configure(cfg, spec, *prof);

  // Verify idle scan ring: 32 rows * 112 clks = 3584 CLKs, 32 held 4-CLK OE pulses
  std::vector<uint16_t> scan(enc.estimateScanRingWords(), 0);
  StreamWriter sw;
  sw.reset(scan.data(), scan.size());
  assert(enc.encodeScanRing(sw));
  scan.resize(sw.count);
  assert(countRisingEdges(scan, BIT_CLK) == 32u * 112u);
  assert(countRisingEdges(scan, BIT_OE) == 32u);

  // Verify seamless frame upload without rotating header:
  // 32 rows * 16 ch * 8 chips * 16 bits = 65,536 upload clks + 3 VSYNC = 65,539 clks.
  // Padded to integer multiple of pass_clks (3584): ceil(65539 / 3584) = 19 passes = 68,096 clks!
  std::vector<uint8_t> fb(128u * 64u * 3u, 0x80);
  std::vector<uint16_t> upload(enc.estimateUploadProgramWords(false), 0);
  sw.reset(upload.data(), upload.size());
  assert(enc.encodeFrameUploadRgb888(sw, fb.data(), false));
  upload.resize(sw.count);

  const size_t clks = countRisingEdges(upload, BIT_CLK);
  assert(clks == 19u * 3584u);
  // Every single scan pass inside upload must have 32 OE pulses -> 19 * 32 = 608 OE pulses
  assert(countRisingEdges(upload, BIT_OE) == 19u * 32u);
  // Every channel (32 * 16 = 512) gets 1 LAT + 1 VSYNC LAT burst = 513 LAT rising edges
  assert(countRisingEdges(upload, BIT_LAT) == 512u + 1u);

  // Verify rotating register cursor advances across frames
  assert(enc.currentRotatingRegIndex() == 0);
  upload.assign(enc.estimateUploadProgramWords(true), 0);
  sw.reset(upload.data(), upload.size());
  assert(enc.encodeFrameUploadRgb888(sw, fb.data(), true));
  assert(enc.currentRotatingRegIndex() == 1);
}

static void testGroupC_Sm16380AndBounceSlice() {
  PanelConfig cfg;
  cfg.chip = ChipType::SM16380;
  cfg.row_mux = RowMuxType::BINARY_ABCDE;
  cfg.clock_mode = ClockMode::HARDWARE_PCLK;
  cfg.panel_width = 128;
  cfg.panel_height = 64;
  cfg.scan_lines = 32;

  SpwmEncoder enc;
  const ChipSpec &spec = getChipSpec(cfg.chip);
  const RegisterProfile *prof = findBuiltInProfile(cfg.chip, cfg.scan_lines);
  assert(prof != nullptr);
  enc.configure(cfg, spec, *prof);

  // Test bounce-ring slice encoder (zero-PSRAM path)
  std::vector<uint16_t> fb565(128u * 64u, SpwmMatrixPanel::color565(255, 128, 64));
  std::vector<uint16_t> slice(232, 0);
  enc.encodeUploadSliceRgb565(slice.data(), 0, 232, fb565.data());
  // First 4 clocks of row 0 must have OE=HIGH, remaining 228 must have OE=LOW
  for (size_t i = 0; i < 4; ++i) assert((slice[i] & BIT_OE) != 0);
  for (size_t i = 4; i < 232; ++i) assert((slice[i] & BIT_OE) == 0);
  // Look-ahead 28 clocks before end of 232-clock row -> clk 204 switches binary A..E to row 1 (BIT_A=1)
  assert((slice[203] & MASK_ADDR) == 0);
  assert((slice[204] & MASK_ADDR) == BIT_A);
}

static void testSparseColumnsAndChaining() {
  PanelConfig cfg;
  cfg.chip = ChipType::ICND1065L;
  cfg.panel_width = 172;
  cfg.panel_height = 86;
  cfg.scan_lines = 43;
  cfg.sparse_col_count = 4;
  cfg.sparse_cols[0] = 20;
  cfg.sparse_cols[1] = 52;
  cfg.sparse_cols[2] = 100;
  cfg.sparse_cols[3] = 148;

  SpwmEncoder enc;
  enc.configure(cfg, getChipSpec(cfg.chip), *findBuiltInProfile(cfg.chip, 32));
  assert(cfg.physicalChainWidth() == 176);
  assert(cfg.chipsPerLane() == 11);

  int16_t vx = -1, vy = -1;
  assert(!enc.mapChainToVirtual(20, 0, 0, vx, vy));
  assert(!enc.mapChainToVirtual(148, 0, 0, vx, vy));
  assert(enc.mapChainToVirtual(21, 0, 0, vx, vy) && vx == 20 && vy == 0);
  assert(enc.mapChainToVirtual(175, 42, 1, vx, vy) && vx == 171 && vy == 85);
}

static void testMatrixPanelAndRegisterFinderEndToEnd() {
  PanelConfig cfg;
  cfg.chip = ChipType::FM6373;
  cfg.row_mux = RowMuxType::BINARY_ABCDE;
  cfg.panel_width = 128;
  cfg.panel_height = 64;
  cfg.scan_lines = 32;

  SpwmMatrixPanel panel;
  assert(panel.begin(cfg));
  assert(panel.ready());

  std::string cli_log;
  auto sink = [](const char *s, void *ctx) {
    static_cast<std::string *>(ctx)->append(s);
  };

  SpwmRegisterFinder finder(panel);
  finder.setPrinter(sink, &cli_log);
  finder.begin();

  assert(finder.handleKey('n')); // Next FM6373 profile
  assert(finder.handleKey('m')); // Cycle row mux -> SHIFTREG_ABC_TYPE1
  assert(panel.config().row_mux == RowMuxType::SHIFTREG_ABC_TYPE1);
  assert(finder.handleKey(']')); // Look-ahead +2
  assert(finder.handleKey('t')); // Pattern -> ALIGN
  assert(finder.currentPattern() == TestPattern::ALIGN);
  assert(finder.handleKey('e')); // Export C++ preset
  assert(cli_log.find("cfg.chip = spwm::ChipType::FM6373;") != std::string::npos);
  assert(cli_log.find("cfg.row_mux = spwm::RowMuxType::SHIFTREG_ABC_TYPE1;") != std::string::npos);

  assert(panel.stats().frames_uploaded >= 4);
  panel.end();
}

int main() {
  printf("Running ESP32-PWM-MatrixPanel-DMA native test suite...\n");
  RUN_TEST(testGroupA_Mbi5153ScanAndConfig);
  RUN_TEST(testGroupB_Fm6363ScanRing);
  RUN_TEST(testGroupC_Fm6373SeamlessUploadAndRotatingRegs);
  RUN_TEST(testGroupC_Sm16380AndBounceSlice);
  RUN_TEST(testSparseColumnsAndChaining);
  RUN_TEST(testMatrixPanelAndRegisterFinderEndToEnd);
  printf("All %d tests passed!\n", g_tests_passed);
  return 0;
}
