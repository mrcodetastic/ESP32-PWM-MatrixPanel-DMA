/******************************************************************************************
 * @file        mbi_dma_interface.h
 * @author      github.com/mrcodetastic
 * @date        2024
 * @brief       LCD_CAM / GDMA parallel bus + MBI5153 command sequencing.
 *
 * This class owns everything that is "output plumbing" for the DMA LCD side of
 * the panel:
 *
 *   - the ESP32-S3 LCD_CAM parallel bus (via Bus_Parallel16),
 *   - the MBI5153 greyscale DMA frame buffer(s) (double-buffered when SRAM permits),
 *   - the pre-baked Vsync DMA payload and command scratch buffer,
 *   - the MBI5153 command sequences (soft reset, pre-active, config registers,
 *     Vsync) and 32-bit SWAR 14-bit greyscale word packing.
 *
 * It does not own the software RGB framebuffer or drawing primitives. Matrix
 * tracks dirty 4-pixel quartets and requests partial or full DMA buffer updates,
 * then hands completed DMA buffers to the parallel bus.
 *
 * The SPI/GCLK side of the panel (GPSPI2 + address lines) is deliberately NOT
 * part of this class - it is owned by spi_dma_seg_tx_loop.c and driven by
 * Matrix, unchanged.
 ******************************************************************************************/

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <esp_err.h>

#include "app_constants.hpp"
#include "lcd_gdma_parallel16.hpp"

struct Rgb8 {
  uint8_t r;
  uint8_t g;
  uint8_t b;

  constexpr Rgb8() : r(0), g(0), b(0) {}
  constexpr Rgb8(uint16_t r_, uint16_t g_, uint16_t b_)
      : r(static_cast<uint8_t>(r_)),
        g(static_cast<uint8_t>(g_)),
        b(static_cast<uint8_t>(b_)) {}

  constexpr bool operator==(const Rgb8 &other) const {
    return r == other.r && g == other.g && b == other.b;
  }
  constexpr bool operator!=(const Rgb8 &other) const {
    return !(*this == other);
  }
};

// ---------------------------------------------------------------------------
// 2D Dirty Quartet Bitmask (324 bytes)
// Each bit (sr, mx) corresponds to one 32-byte (16-word) DMA block encoding
// the 4 vertical pixels {(mx-2, sr), (mx-2, sr+20), (mx-2, sr+40), (mx-2, sr+60)}.
// ---------------------------------------------------------------------------
struct MbiDirtyMask {
  uint32_t scan_rows = 0;                 // Bit sr (0..19) set if scan row sr has any dirty quartet
  uint64_t lo[PANEL_SCAN_LINES] = {};     // Columns mx = 0..63
  uint32_t hi[PANEL_SCAN_LINES] = {};     // Columns mx = 64..79

  inline void clear() {
    uint32_t rows = scan_rows;
    scan_rows = 0;
    while (rows != 0) {
      const int sr = __builtin_ctz(rows);
      rows &= (rows - 1U);
      lo[sr] = 0;
      hi[sr] = 0;
    }
  }

  inline void markAllDirty() {
    // Physical x = 0..77 maps to mx = 2..79 (skipping dummy left columns mx = 0, 1).
    constexpr uint64_t kAllActiveLo = ~0x3ULL;
    constexpr uint32_t kAllActiveHi = (1U << (PANEL_MBI_RES_X - 64)) - 1U;
    scan_rows = (1U << PANEL_SCAN_LINES) - 1U;
    for (int sr = 0; sr < PANEL_SCAN_LINES; ++sr) {
      lo[sr] = kAllActiveLo;
      hi[sr] = kAllActiveHi;
    }
  }

  inline void markQuartet(uint8_t sr, uint8_t mx) {
    scan_rows |= (1U << sr);
    if (mx < 64) {
      lo[sr] |= (1ULL << mx);
    } else {
      hi[sr] |= (1U << (mx - 64));
    }
  }

  inline void markRowSpan(uint8_t sr, uint64_t span_lo, uint32_t span_hi) {
    if ((span_lo | span_hi) == 0) {
      return;
    }
    scan_rows |= (1U << sr);
    lo[sr] |= span_lo;
    hi[sr] |= span_hi;
  }

  inline void mergeFrom(const MbiDirtyMask &other) {
    uint32_t rows = other.scan_rows;
    if (rows == 0) {
      return;
    }
    scan_rows |= rows;
    while (rows != 0) {
      const int sr = __builtin_ctz(rows);
      rows &= (rows - 1U);
      lo[sr] |= other.lo[sr];
      hi[sr] |= other.hi[sr];
    }
  }
};

// ---------------------------------------------------------------------------
// MBI5153 timing / layout constants (previously magic numbers inside Matrix.h).
// These values define the output contract; do not change without re-verifying
// the panel on a logic analyser.
// ---------------------------------------------------------------------------
constexpr int MBI_BITS_PER_CHANNEL         = 16;  // 16-bit greyscale word per channel
constexpr int MBI_COLOUR_BITS              = 8;   // 8-bit colour input, expanded into the 16-bit word
constexpr int MBI_COLOUR_BITS_PER_GROUP    = 3;   // R/G/B per panel quarter
constexpr int MBI_ENTRIES_PER_IC           = PANEL_MBI_CHAIN_LEN * MBI_BITS_PER_CHANNEL;   // 80
constexpr int MBI_ENTRIES_PER_ROW          = PANEL_MBI_LED_CHANS * MBI_ENTRIES_PER_IC;     // 1280

constexpr int MBI_PRE_ACTIVE_LAT_CLOCKS    = 14;   // pre-active = 14 DCLK edges with LE high
constexpr int MBI_SOFT_RESET_LAT_CLOCKS    = 10;   // soft reset = 10 DCLK edges with LE high
constexpr int MBI_VSYNC_LAT_CLOCKS         = 2;
constexpr int MBI_VSYNC_PAYLOAD_LEN        = 200;  // DCLK words used to position the Vsync pulse

constexpr int MBI_CONFIG1_LATCH_TRIGGER    = 4;
constexpr int MBI_CONFIG2_LATCH_TRIGGER    = 8;

constexpr int MBI_CMD_BUFFER_ENTRIES       = 600;  // scratch buffer for command payloads

class MbiDmaInterface {
 public:
  MbiDmaInterface() = default;
  ~MbiDmaInterface();

  // Allocate the greyscale / command / Vsync DMA buffers, configure the LCD_CAM
  // pin map and bring up the LCD_CAM + GDMA peripherals. Call once from setup().
  esp_err_t begin();

  // True once begin() has completed successfully.
  bool ready() const { return _ready; }

  // Number of allocated greyscale DMA buffers (2 when double-buffered, 1 fallback).
  uint8_t bufferCount() const { return _buffer_count; }

  // Index of the current CPU-writable back buffer (0 or 1).
  uint8_t backBufferIndex() const { return _back_buf_idx; }

  // Promote the current back buffer for transmission and switch the back-buffer
  // index to the alternate buffer. Returns the buffer index ready to transmit.
  uint8_t swapBuffers();

  /******************************* MBI command sequences *******************************/

  // Soft reset: 10 DCLK edges with LE high.
  esp_err_t softReset();

  // Pre-activation command: 14 DCLK edges with LE high.
  esp_err_t preActive();

  // Configuration register 1 / 2 writes (shifted into every MBI in the chain).
  esp_err_t sendConfigReg1();
  esp_err_t sendConfigReg2();

  // Full panel bring-up: reset -> pre-active -> config 1 -> reset ->
  // pre-active -> config 2. Each command is sent as its own DMA transfer.
  esp_err_t configurePanel();

  // Vertical sync: transmits the pre-baked static Vsync DMA buffer so the MBI
  // latches the frame that was just clocked in (zero per-frame memset/logging).
  esp_err_t sendVsync();

  /********************************** Frame data ***************************************/

  // Write one pixel (8-bit RGB, 14-bit CIE LUT) into the active greyscale DMA buffer.
  // Nothing is sent to the panel until sendFrame() is called.
  void setPixel(uint8_t x, uint8_t y, uint8_t r_data, uint8_t g_data, uint8_t b_data);

  // Convert only dirty 4-pixel quartets from pixel_buffer into target DMA buffer
  // `buf_idx` using 32-bit register-SWAR 14-bit CIE transposition, clearing
  // `dirty_mask` in-place as scan rows are consumed.
  void renderDirtyToDMA_14bit(const Rgb8 (*pixel_buffer)[PANEL_PHY_RES_X + 2],
                              uint8_t buf_idx,
                              MbiDirtyMask &dirty_mask);

  // Full-frame 14-bit SWAR conversion into the current back buffer.
  void renderLinearBufferToDMA_14bit(const Rgb8 (*pixel_buffer)[PANEL_PHY_RES_X + 2]);

  // Backwards-compatible alias forwarding to the full-frame 14-bit SWAR renderer.
  void renderLinearBufferToDMA_8bit(const Rgb8 (*pixel_buffer)[PANEL_PHY_RES_X + 2]) {
    renderLinearBufferToDMA_14bit(pixel_buffer);
  }

  // Shift the current back greyscale DMA frame buffer out over the parallel bus.
  esp_err_t sendFrame();

  // Shift a specific greyscale DMA frame buffer (`0` or `1`) over the parallel bus.
  esp_err_t sendFrameBuffer(uint8_t buf_idx);

  void restoreFrameLatchBits();

  // Zero all allocated greyscale DMA frame buffers and install invariant LAT bits.
  void resetFrameBuffer();

  // Alias retained for standalone lcd_test compatibility.
  void clearFrame() { resetFrameBuffer(); }

  /********************************* Diagnostics **************************************/

  // Number of completed parallel-bus DMA transfers.
  int getTransferCount() { return _bus.get_transfer_count(); }

  // Direct access to the underlying peripheral wrapper (diagnostics only).
  Bus_Parallel16 &bus() { return _bus; }

 private:
  void restoreLatchBitsForBuffer(ESP32_GREY_DMA_STORAGE_TYPE *buf);

  // Push `words` 16-bit words from the command scratch buffer.
  esp_err_t sendCommand(const char *what, size_t words);
  void clearCommandBuffer();

  Bus_Parallel16 _bus;

  ESP32_GREY_DMA_STORAGE_TYPE *_frame_buffers[2] = {nullptr, nullptr};
  ESP32_GREY_DMA_STORAGE_TYPE *_frame_buffer = nullptr;  // Alias to _frame_buffers[_back_buf_idx]
  ESP32_GREY_DMA_STORAGE_TYPE *_cmd_buffer = nullptr;    // Startup command scratch buffer
  ESP32_GREY_DMA_STORAGE_TYPE *_vsync_buffer = nullptr;  // Pre-baked static Vsync DMA payload

  size_t _frame_words  = 0;  // greyscale buffer length in words
  size_t _frame_bytes  = 0;  // greyscale buffer length in bytes
  size_t _vsync_bytes  = 0;  // Vsync transfer size in bytes
  uint8_t _buffer_count = 0;
  uint8_t _back_buf_idx = 0;
  bool _ready = false;
};
