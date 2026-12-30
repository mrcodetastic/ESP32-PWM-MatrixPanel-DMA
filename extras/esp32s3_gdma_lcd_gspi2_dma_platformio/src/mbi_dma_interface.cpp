/******************************************************************************************
 * @file        mbi_dma_interface.cpp
 * @author      github.com/mrcodetastic
 * @date        2024
 * @brief       LCD_CAM / GDMA parallel bus + MBI5153 command sequencing.
 *
 * Implementation of the MbiDmaInterface class (see include/mbi_dma_interface.h).
 * Includes:
 *   - 32-bit register-SWAR 16x16 bit-matrix transpose producing true 14-bit CIE
 *     greyscale bitstreams in 7 aligned 32-bit stores per 4-pixel quartet,
 *   - 2D dirty-quartet bitmask rendering so partial screen updates only touch
 *     changed 32-byte DMA blocks,
 *   - Dual greyscale DMA buffers for concurrent Core 0 DMA/Vsync presentation,
 *   - Pre-baked static Vsync DMA buffer (zero per-frame memset or serial logging).
 ******************************************************************************************/

#include "mbi_dma_interface.h"

#include <Arduino.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <string.h>

static const char *const TAG = "mbi_dma_interface";
static constexpr size_t MBI_CMD_TRAILING_LOW_CLOCKS = 16;
static constexpr size_t MBI_VSYNC_TRANSFER_WORDS =
    MBI_VSYNC_PAYLOAD_LEN + MBI_CMD_TRAILING_LOW_CLOCKS;

// 14-bit CIE 1931 lookup table pre-shifted left by 2 bits into MBI5153 16-bit
// transmission format (bits 15..2 carry bit13..bit0; bits 1..0 are 0).
// Placed in internal DRAM so inner-loop LUT reads never suffer Flash D-cache misses.
DRAM_ATTR static const uint16_t lumConvTab_14bit_mbi[256] = {
      0<<2,    7<<2,   14<<2,   21<<2,    28<<2,   36<<2,   43<<2,   50<<2,   57<<2,   64<<2,   71<<2,   78<<2,   85<<2,   93<<2,  100<<2,  107<<2,
    114<<2,  121<<2,  128<<2,  135<<2,   142<<2,  149<<2,  157<<2,  164<<2,  172<<2,  180<<2,  189<<2,  197<<2,  206<<2,  215<<2,  225<<2,  234<<2,
    244<<2,  254<<2,  265<<2,  276<<2,   287<<2,  298<<2,  310<<2,  322<<2,  334<<2,  346<<2,  359<<2,  373<<2,  386<<2,  400<<2,  414<<2,  428<<2,
    443<<2,  458<<2,  474<<2,  490<<2,   506<<2,  522<<2,  539<<2,  557<<2,  574<<2,  592<<2,  610<<2,  629<<2,  648<<2,  668<<2,  688<<2,  708<<2,
    729<<2,  750<<2,  771<<2,  793<<2,   815<<2,  838<<2,  861<<2,  885<<2,  909<<2,  933<<2,  958<<2,  983<<2, 1009<<2, 1035<<2, 1061<<2, 1088<<2,
   1116<<2, 1144<<2, 1172<<2, 1201<<2,  1230<<2, 1260<<2, 1290<<2, 1321<<2, 1353<<2, 1384<<2, 1417<<2, 1449<<2, 1482<<2, 1516<<2, 1550<<2, 1585<<2,
   1621<<2, 1656<<2, 1693<<2, 1729<<2,  1767<<2, 1805<<2, 1843<<2, 1882<<2, 1922<<2, 1962<<2, 2003<<2, 2044<<2, 2085<<2, 2128<<2, 2171<<2, 2214<<2,
   2258<<2, 2303<<2, 2348<<2, 2394<<2,  2440<<2, 2487<<2, 2535<<2, 2583<<2, 2632<<2, 2681<<2, 2731<<2, 2782<<2, 2833<<2, 2885<<2, 2938<<2, 2991<<2,
   3045<<2, 3099<<2, 3154<<2, 3210<<2,  3266<<2, 3323<<2, 3381<<2, 3439<<2, 3498<<2, 3558<<2, 3618<<2, 3679<<2, 3741<<2, 3803<<2, 3867<<2, 3930<<2,
   3995<<2, 4060<<2, 4126<<2, 4193<<2,  4260<<2, 4328<<2, 4397<<2, 4466<<2, 4536<<2, 4607<<2, 4679<<2, 4752<<2, 4825<<2, 4899<<2, 4973<<2, 5049<<2,
   5125<<2, 5202<<2, 5280<<2, 5358<<2,  5437<<2, 5517<<2, 5598<<2, 5680<<2, 5762<<2, 5845<<2, 5929<<2, 6014<<2, 6100<<2, 6186<<2, 6273<<2, 6361<<2,
   6450<<2, 6540<<2, 6630<<2, 6722<<2,  6814<<2, 6907<<2, 7001<<2, 7095<<2, 7191<<2, 7287<<2, 7385<<2, 7483<<2, 7582<<2, 7682<<2, 7782<<2, 7884<<2,
   7986<<2, 8090<<2, 8194<<2, 8299<<2,  8405<<2, 8512<<2, 8620<<2, 8729<<2, 8838<<2, 8949<<2, 9060<<2, 9173<<2, 9286<<2, 9400<<2, 9516<<2, 9632<<2,
   9749<<2, 9867<<2, 9986<<2, 10106<<2, 10227<<2, 10348<<2, 10471<<2, 10595<<2, 10720<<2, 10845<<2, 10972<<2, 11100<<2, 11228<<2, 11358<<2, 11489<<2, 11620<<2,
  11753<<2, 11887<<2, 12021<<2, 12157<<2, 12294<<2, 12432<<2, 12570<<2, 12710<<2, 12851<<2, 12993<<2, 13136<<2, 13279<<2, 13424<<2, 13570<<2, 13718<<2, 13866<<2,
  14015<<2, 14165<<2, 14317<<2, 14469<<2, 14622<<2, 14777<<2, 14933<<2, 15089<<2, 15247<<2, 15406<<2, 15566<<2, 15727<<2, 15890<<2, 16053<<2, 16217<<2, 16383<<2,
};

// Precomputed column offset in uint16_t words inside a scan row:
//   (mx % 16) * 80 + (mx / 16) * 16
// Always a multiple of 16 uint16_t words (32 bytes = 8 uint32_t words).
DRAM_ATTR static uint16_t s_col_dma_offset[PANEL_MBI_RES_X];
static bool s_col_offset_initialized = false;

static void initColOffsetTable() {
  if (s_col_offset_initialized) {
    return;
  }
  for (int mx = 0; mx < PANEL_MBI_RES_X; ++mx) {
    s_col_dma_offset[mx] = static_cast<uint16_t>(
        (mx % PANEL_MBI_LED_CHANS) * MBI_ENTRIES_PER_IC +
        (mx / PANEL_MBI_LED_CHANS) * MBI_BITS_PER_CHANNEL);
  }
  s_col_offset_initialized = true;
}

// ---------------------------------------------------------------------------
// 32-bit Register-SWAR 16x16 Bit-Matrix Transpose (14-bit MBI output)
//
// Each P[m] holds two 16-bit lane words: low16 = A[2*m], high16 = A[2*m + 1].
// On entry:
//   A[15..4] = 12 GPIO lanes (G1, B1, R1, G2, B2, R2, G3, B3, R3, G4, B4, R4)
//   A[3..0]  = 0 (unused LCD pins / BIT_LAT lane) -> P[0] = P[1] = 0.
// On exit:
//   P[0..6] hold the 14 transposed parallel DMA samples (bits 15..2 of the
//   16-bit MBI word = bit13..bit0 of the 14-bit PWM intensity).
//   Samples 14 and 15 (P[7]) are never written, leaving trailing 0s intact and
//   preserving the pre-installed BIT_LAT bit at ic == 4, sample == 15!
// ---------------------------------------------------------------------------
static inline __attribute__((always_inline, optimize("O3")))
void transposeAndStoreQuartet14Bit(const Rgb8 * __restrict row0,
                                   const Rgb8 * __restrict row1,
                                   const Rgb8 * __restrict row2,
                                   const Rgb8 * __restrict row3,
                                   int mx,
                                   uint32_t * __restrict dst32) {
  const Rgb8 &p0 = row0[mx];
  const Rgb8 &p1 = row1[mx];
  const Rgb8 &p2 = row2[mx];

  uint32_t p2_reg;
  uint32_t p3_reg;
  if (row3 != nullptr) {
    const Rgb8 &p3 = row3[mx];
    p2_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p3.r]) |
             (static_cast<uint32_t>(lumConvTab_14bit_mbi[p3.b]) << 16);
    p3_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p3.g]) |
             (static_cast<uint32_t>(lumConvTab_14bit_mbi[p2.r]) << 16);
  } else {
    p2_reg = 0U;
    p3_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p2.r]) << 16;
  }

  uint32_t p4_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p2.b]) |
                    (static_cast<uint32_t>(lumConvTab_14bit_mbi[p2.g]) << 16);
  uint32_t p5_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p1.r]) |
                    (static_cast<uint32_t>(lumConvTab_14bit_mbi[p1.b]) << 16);
  uint32_t p6_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p1.g]) |
                    (static_cast<uint32_t>(lumConvTab_14bit_mbi[p0.r]) << 16);
  uint32_t p7_reg = static_cast<uint32_t>(lumConvTab_14bit_mbi[p0.b]) |
                    (static_cast<uint32_t>(lumConvTab_14bit_mbi[p0.g]) << 16);

  uint32_t t;

  // Stage 1: Swap 8x8 bit blocks (distance 8; p0_reg and p1_reg are 0 on entry)
  uint32_t p0_reg = (p4_reg >> 8) & 0x00FF00FFu;
  p4_reg &= 0xFF00FF00u;

  uint32_t p1_reg = (p5_reg >> 8) & 0x00FF00FFu;
  p5_reg &= 0xFF00FF00u;

  t = (p2_reg ^ (p6_reg >> 8)) & 0x00FF00FFu;
  p2_reg ^= t;
  p6_reg ^= (t << 8);

  t = (p3_reg ^ (p7_reg >> 8)) & 0x00FF00FFu;
  p3_reg ^= t;
  p7_reg ^= (t << 8);

  // Stage 2: Swap 4x4 bit blocks (distance 4)
  t = (p0_reg ^ (p2_reg >> 4)) & 0x0F0F0F0Fu;
  p0_reg ^= t;
  p2_reg ^= (t << 4);

  t = (p1_reg ^ (p3_reg >> 4)) & 0x0F0F0F0Fu;
  p1_reg ^= t;
  p3_reg ^= (t << 4);

  t = (p4_reg ^ (p6_reg >> 4)) & 0x0F0F0F0Fu;
  p4_reg ^= t;
  p6_reg ^= (t << 4);

  t = (p5_reg ^ (p7_reg >> 4)) & 0x0F0F0F0Fu;
  p5_reg ^= t;
  p7_reg ^= (t << 4);

  // Stage 3: Swap 2x2 bit blocks (distance 2)
  t = (p0_reg ^ (p1_reg >> 2)) & 0x33333333u;
  p0_reg ^= t;
  p1_reg ^= (t << 2);

  t = (p2_reg ^ (p3_reg >> 2)) & 0x33333333u;
  p2_reg ^= t;
  p3_reg ^= (t << 2);

  t = (p4_reg ^ (p5_reg >> 2)) & 0x33333333u;
  p4_reg ^= t;
  p5_reg ^= (t << 2);

  t = (p6_reg ^ (p7_reg >> 2)) & 0x33333333u;
  p6_reg ^= t;
  // Note: p7_reg is unused past Stage 3 because samples 14..15 carry 0 RGB bits.

  // Stage 4: Swap individual bits within each 32-bit pair (low16 <-> high16)
  // and write 14 samples (7x aligned uint32_t) directly to the DMA buffer.
  t = (p0_reg ^ (p0_reg >> 17)) & 0x00005555u;
  dst32[0] = p0_reg ^ t ^ (t << 17);

  t = (p1_reg ^ (p1_reg >> 17)) & 0x00005555u;
  dst32[1] = p1_reg ^ t ^ (t << 17);

  t = (p2_reg ^ (p2_reg >> 17)) & 0x00005555u;
  dst32[2] = p2_reg ^ t ^ (t << 17);

  t = (p3_reg ^ (p3_reg >> 17)) & 0x00005555u;
  dst32[3] = p3_reg ^ t ^ (t << 17);

  t = (p4_reg ^ (p4_reg >> 17)) & 0x00005555u;
  dst32[4] = p4_reg ^ t ^ (t << 17);

  t = (p5_reg ^ (p5_reg >> 17)) & 0x00005555u;
  dst32[5] = p5_reg ^ t ^ (t << 17);

  t = (p6_reg ^ (p6_reg >> 17)) & 0x00005555u;
  dst32[6] = p6_reg ^ t ^ (t << 17);
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

MbiDmaInterface::~MbiDmaInterface() {
  // Bus_Parallel16's own destructor releases the LCD_CAM/GDMA resources.
  for (int i = 0; i < 2; ++i) {
    if (_frame_buffers[i] != nullptr) {
      heap_caps_free(_frame_buffers[i]);
      _frame_buffers[i] = nullptr;
    }
  }
  _frame_buffer = nullptr;

  if (_cmd_buffer) {
    heap_caps_free(_cmd_buffer);
    _cmd_buffer = nullptr;
  }
  if (_vsync_buffer) {
    heap_caps_free(_vsync_buffer);
    _vsync_buffer = nullptr;
  }
}

esp_err_t MbiDmaInterface::begin() {
  initColOffsetTable();

  // Step 1) Allocate raw buffer space for MBI5153 greyscale pixel memory.
  // Align allocation to 32 bytes to match GDMA 32-byte burst alignment.
  _frame_words = (PANEL_SCAN_LINES * PANEL_MBI_RES_X * MBI_BITS_PER_CHANNEL);
  _frame_bytes = sizeof(ESP32_GREY_DMA_STORAGE_TYPE) * _frame_words + 128;
  ESP_LOGD(TAG, "Allocating greyscale DMA memory buffers (%lu bytes each).",
           (unsigned long)_frame_bytes);

  _frame_buffers[0] = static_cast<ESP32_GREY_DMA_STORAGE_TYPE *>(
      heap_caps_aligned_alloc(32, _frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
  if (_frame_buffers[0] == nullptr) {
    ESP_LOGE(TAG, "Could not allocate primary greyscale DMA buffer");
    return ESP_ERR_NO_MEM;
  }

  // Attempt to allocate a second DMA buffer in internal SRAM for lock-free
  // double-buffered Core 0 DMA overlap; fall back cleanly to 1 buffer if tight.
  _frame_buffers[1] = static_cast<ESP32_GREY_DMA_STORAGE_TYPE *>(
      heap_caps_aligned_alloc(32, _frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
  if (_frame_buffers[1] != nullptr) {
    _buffer_count = 2;
    ESP_LOGI(TAG, "Allocated dual greyscale DMA buffers (2 x %u bytes)",
             (unsigned)_frame_bytes);
  } else {
    _buffer_count = 1;
    ESP_LOGW(TAG, "Insufficient internal DMA SRAM for second buffer; using single-buffer mode");
  }

  _back_buf_idx = 0;
  _frame_buffer = _frame_buffers[0];
  resetFrameBuffer();

  // Dedicated scratch buffer for startup configuration commands.
  _cmd_buffer = static_cast<ESP32_GREY_DMA_STORAGE_TYPE *>(heap_caps_calloc(
      1, MBI_CMD_BUFFER_ENTRIES * sizeof(ESP32_GREY_DMA_STORAGE_TYPE),
      MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
  if (_cmd_buffer == nullptr) {
    ESP_LOGE(TAG, "Could not allocate command DMA buffer");
    return ESP_ERR_NO_MEM;
  }

  // Pre-baked static Vsync DMA payload so sendVsync() never has to memset,
  // rebuild, or scan a command buffer on every frame.
  _vsync_bytes = MBI_VSYNC_TRANSFER_WORDS * sizeof(ESP32_GREY_DMA_STORAGE_TYPE);
  const size_t vsync_alloc_bytes = (_vsync_bytes + 31U) & ~static_cast<size_t>(31U);
  _vsync_buffer = static_cast<ESP32_GREY_DMA_STORAGE_TYPE *>(
      heap_caps_aligned_alloc(32, vsync_alloc_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
  if (_vsync_buffer == nullptr) {
    ESP_LOGE(TAG, "Could not allocate Vsync DMA buffer");
    return ESP_ERR_NO_MEM;
  }
  memset(_vsync_buffer, 0, vsync_alloc_bytes);
  const size_t latch_start = MBI_VSYNC_PAYLOAD_LEN / 2;
  for (int clock = 0; clock < MBI_VSYNC_LAT_CLOCKS; ++clock) {
    _vsync_buffer[latch_start + clock] = static_cast<uint16_t>(BIT_LAT);
  }

  // Setup LCD DMA and Output to GPIO
  auto bus_cfg = _bus.config();
  bus_cfg.pin_wr = MBI_DCLK;  // DCLK Pin
  bus_cfg.invert_pclk = false;
  bus_cfg.pin_d0 = MBI_G1;
  bus_cfg.pin_d1 = MBI_B1;
  bus_cfg.pin_d2 = MBI_R1;
  bus_cfg.pin_d3 = MBI_G2;
  bus_cfg.pin_d4 = MBI_B2;
  bus_cfg.pin_d5 = MBI_R2;
  bus_cfg.pin_d6 = MBI_G3;
  bus_cfg.pin_d7 = MBI_B3;
  bus_cfg.pin_d8 = MBI_R3;
  bus_cfg.pin_d9 = MBI_G4;
  bus_cfg.pin_d10 = MBI_B4;
  bus_cfg.pin_d11 = MBI_R4;
  bus_cfg.pin_d12 = MBI_LAT;  // Latch
  bus_cfg.pin_d13 = -1;
  bus_cfg.pin_d14 = -1;
  bus_cfg.pin_d15 = -1;

  _bus.config(bus_cfg);
  ESP_LOGI(TAG, "LAT routing: LCD data bit 12 -> GPIO%d", (int)MBI_LAT);
  const esp_err_t lcd_setup_result = _bus.setup_lcd_dma_periph();
  if (lcd_setup_result != ESP_OK) {
    ESP_LOGE(TAG, "LCD_CAM/GDMA setup failed: %s (%d)",
             esp_err_to_name(lcd_setup_result), (int)lcd_setup_result);
    return lcd_setup_result;
  }

  _ready = true;
  return ESP_OK;
}

uint8_t MbiDmaInterface::swapBuffers() {
  const uint8_t ready_to_tx = _back_buf_idx;
  if (_buffer_count > 1) {
    _back_buf_idx ^= 1U;
    _frame_buffer = _frame_buffers[_back_buf_idx];
  }
  return ready_to_tx;
}

// ---------------------------------------------------------------------------
// Command plumbing
// ---------------------------------------------------------------------------

esp_err_t MbiDmaInterface::sendCommand(const char *what, size_t words) {
  const char *label = what ? what : "sendCommand";
  if (!_ready || _cmd_buffer == nullptr) {
    ESP_LOGE(TAG, "%s: DMA bus/buffer not initialised", label);
    return ESP_ERR_INVALID_STATE;
  }
  if (words == 0 || words > MBI_CMD_BUFFER_ENTRIES - MBI_CMD_TRAILING_LOW_CLOCKS) {
    ESP_LOGE(TAG, "%s: invalid command payload length (%u words)",
             label, (unsigned)words);
    return ESP_ERR_INVALID_SIZE;
  }

  memset(&_cmd_buffer[words], 0,
         MBI_CMD_TRAILING_LOW_CLOCKS * sizeof(*_cmd_buffer));
  const size_t transfer_words = words + MBI_CMD_TRAILING_LOW_CLOCKS;

  ESP_LOGD(TAG, "%s: submitting %u words", label, (unsigned)transfer_words);

  const esp_err_t ret = _bus.send_stuff_once(
      _cmd_buffer, transfer_words * sizeof(ESP32_GREY_DMA_STORAGE_TYPE), false);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "%s: transfer failed: %s (%d)",
             label, esp_err_to_name(ret), (int)ret);
  }
  return ret;
}

void MbiDmaInterface::clearCommandBuffer() {
  if (_cmd_buffer != nullptr) {
    memset(_cmd_buffer, 0,
           MBI_CMD_BUFFER_ENTRIES * sizeof(*_cmd_buffer));
  }
}

/* Pre-activation command - sent before sending configuration register data */
esp_err_t MbiDmaInterface::preActive() {
  if (!_ready) return ESP_ERR_INVALID_STATE;
  clearCommandBuffer();
  for (int clock = 0; clock < MBI_PRE_ACTIVE_LAT_CLOCKS; ++clock) {
    _cmd_buffer[clock] = (uint16_t)BIT_LAT;
  }
  return sendCommand("preActive", MBI_PRE_ACTIVE_LAT_CLOCKS);
}

/* Vertical Sync - updates frame data on outputs, used in conjunction with vertical scan.
   Uses the pre-baked _vsync_buffer so zero memset, buffer scanning, or serial
   logging occurs in the per-frame hot-path. */
esp_err_t MbiDmaInterface::sendVsync() {
  if (!_ready || _vsync_buffer == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t ret = _bus.send_stuff_once(_vsync_buffer, _vsync_bytes, false);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "sendVsync: transfer failed: %s (%d)",
             esp_err_to_name(ret), (int)ret);
  }
  return ret;
}

esp_err_t MbiDmaInterface::softReset() {
  if (!_ready) return ESP_ERR_INVALID_STATE;
  clearCommandBuffer();
  for (int clock = 0; clock < MBI_SOFT_RESET_LAT_CLOCKS; ++clock) {
    _cmd_buffer[clock] = (uint16_t)BIT_LAT;
  }
  return sendCommand("softReset", MBI_SOFT_RESET_LAT_CLOCKS);
}

esp_err_t MbiDmaInterface::sendConfigReg1() {
  if (!_ready) return ESP_ERR_INVALID_STATE;
  clearCommandBuffer();

  const uint16_t config_reg = (uint16_t)(
      (ghost_elimination_ON << 14) | ((PANEL_SCAN_LINES - 1) << 8) |
      (gray_scale_14 << 7) | (gclk_multiplier_ON << 6) | current_1);

  const size_t payload_length = PANEL_MBI_CHAIN_LEN * MBI_BITS_PER_CHANNEL;
  for (size_t index = 0; index < payload_length; ++index) {
    const size_t chip = index / MBI_BITS_PER_CHANNEL;
    const int bit = MBI_BITS_PER_CHANNEL - 1 -
                    (index % MBI_BITS_PER_CHANNEL);
    uint16_t word = (config_reg & (1U << bit)) ? (uint16_t)BIT_ALL_RGB : 0;
    if (chip == PANEL_MBI_CHAIN_LEN - 1 && bit < MBI_CONFIG1_LATCH_TRIGGER) {
      word |= (uint16_t)BIT_LAT;
    }
    _cmd_buffer[index] = word;
  }
  return sendCommand("sendConfigReg1", payload_length);
}

esp_err_t MbiDmaInterface::sendConfigReg2() {
  if (!_ready) return ESP_ERR_INVALID_STATE;
  clearCommandBuffer();
  constexpr uint16_t config_reg = 0b1001000000011110;
  const size_t payload_length = PANEL_MBI_CHAIN_LEN * MBI_BITS_PER_CHANNEL;
  for (size_t index = 0; index < payload_length; ++index) {
    const size_t chip = index / MBI_BITS_PER_CHANNEL;
    const int bit = MBI_BITS_PER_CHANNEL - 1 -
                    (index % MBI_BITS_PER_CHANNEL);
    uint16_t word = (config_reg & (1U << bit)) ? (uint16_t)BIT_ALL_RGB : 0;
    if (chip == PANEL_MBI_CHAIN_LEN - 1 && bit < MBI_CONFIG2_LATCH_TRIGGER) {
      word |= (uint16_t)BIT_LAT;
    }
    _cmd_buffer[index] = word;
  }
  return sendCommand("sendConfigReg2", payload_length);
}

esp_err_t MbiDmaInterface::configurePanel() {
  if (!_ready) return ESP_ERR_INVALID_STATE;

  esp_err_t ret = softReset();
  if (ret != ESP_OK) return ret;

  ret = preActive();
  if (ret != ESP_OK) return ret;

  ret = sendConfigReg1();
  if (ret != ESP_OK) return ret;

  ret = softReset();
  if (ret != ESP_OK) return ret;

  ret = preActive();
  if (ret != ESP_OK) return ret;

  ret = sendConfigReg2();
  if (ret != ESP_OK) return ret;

  return ESP_OK;
}

// ---------------------------------------------------------------------------
// Frame data
// ---------------------------------------------------------------------------

void IRAM_ATTR __attribute__((optimize("O3")))
MbiDmaInterface::renderDirtyToDMA_14bit(
    const Rgb8 (* __restrict pixel_buffer)[PANEL_PHY_RES_X + 2],
    uint8_t buf_idx,
    MbiDirtyMask &dirty_mask) {
  if (!_ready || pixel_buffer == nullptr || buf_idx >= _buffer_count) {
    return;
  }

  uint32_t rows_mask = dirty_mask.scan_rows;
  if (rows_mask == 0) {
    return;
  }
  dirty_mask.scan_rows = 0;

  ESP32_GREY_DMA_STORAGE_TYPE * __restrict target_buf = _frame_buffers[buf_idx];

  while (rows_mask != 0) {
    const int sr = __builtin_ctz(rows_mask);
    rows_mask &= (rows_mask - 1U);

    uint64_t lo_mask = dirty_mask.lo[sr];
    uint32_t hi_mask = dirty_mask.hi[sr];
    dirty_mask.lo[sr] = 0;
    dirty_mask.hi[sr] = 0;

    const size_t row_offset = static_cast<size_t>(sr) * MBI_ENTRIES_PER_ROW;
    const Rgb8 * __restrict row0 = pixel_buffer[sr];
    const Rgb8 * __restrict row1 = pixel_buffer[sr + PANEL_SCAN_LINES];
    const Rgb8 * __restrict row2 = pixel_buffer[sr + 2 * PANEL_SCAN_LINES];
    const bool has_q3 = (sr + 3 * PANEL_SCAN_LINES) < PANEL_PHY_RES_Y;
    const Rgb8 * __restrict row3 =
        has_q3 ? pixel_buffer[sr + 3 * PANEL_SCAN_LINES] : nullptr;

    while (lo_mask != 0) {
      const int mx = __builtin_ctzll(lo_mask);
      lo_mask &= (lo_mask - 1ULL);
      uint32_t *dst32 = reinterpret_cast<uint32_t *>(
          &target_buf[row_offset + s_col_dma_offset[mx]]);
      transposeAndStoreQuartet14Bit(row0, row1, row2, row3, mx, dst32);
    }

    while (hi_mask != 0) {
      const int mx = 64 + __builtin_ctz(hi_mask);
      hi_mask &= (hi_mask - 1U);
      uint32_t *dst32 = reinterpret_cast<uint32_t *>(
          &target_buf[row_offset + s_col_dma_offset[mx]]);
      transposeAndStoreQuartet14Bit(row0, row1, row2, row3, mx, dst32);
    }
  }
}

void MbiDmaInterface::renderLinearBufferToDMA_14bit(
    const Rgb8 (*pixel_buffer)[PANEL_PHY_RES_X + 2]) {
  MbiDirtyMask all_dirty;
  all_dirty.markAllDirty();
  renderDirtyToDMA_14bit(pixel_buffer, _back_buf_idx, all_dirty);
}

// Always compiled (even with OPTIMIZE_FOR_SPEED) so standalone tests such as
// lcd_test and the non-OPTIMIZE_FOR_SPEED fallback path can write single pixels.
void MbiDmaInterface::setPixel(uint8_t x, uint8_t y,
                               uint8_t _r_data, uint8_t _g_data, uint8_t _b_data) {
  if (!_ready || x >= PANEL_PHY_RES_X || y >= PANEL_PHY_RES_Y) {
    return;
  }

  const uint16_t r_val = lumConvTab_14bit_mbi[_r_data];
  const uint16_t g_val = lumConvTab_14bit_mbi[_g_data];
  const uint16_t b_val = lumConvTab_14bit_mbi[_b_data];

  x += 2;  // offset for missing pixels on the left

  const uint16_t _colourbitsoffset = (y / PANEL_SCAN_LINES) * MBI_COLOUR_BITS_PER_GROUP;
  const uint16_t _colourbitsclear  = static_cast<uint16_t>(~(0b111U << _colourbitsoffset));

  const uint16_t g_gpio_bitmask = BIT_G1 << _colourbitsoffset;
  const uint16_t b_gpio_bitmask = BIT_B1 << _colourbitsoffset;
  const uint16_t r_gpio_bitmask = BIT_R1 << _colourbitsoffset;

  const int y_normalised = y % PANEL_SCAN_LINES;
  int bit_start_pos = (MBI_ENTRIES_PER_ROW * y_normalised)
                    + s_col_dma_offset[x];

  for (uint16_t mask = 0x8000; mask != 0; mask >>= 1) {
    const uint16_t rgb_bits = (uint16_t)(
        ((0U - (uint32_t)((g_val & mask) != 0)) & g_gpio_bitmask) |
        ((0U - (uint32_t)((b_val & mask) != 0)) & b_gpio_bitmask) |
        ((0U - (uint32_t)((r_val & mask) != 0)) & r_gpio_bitmask));
    _frame_buffer[bit_start_pos] =
        (_frame_buffer[bit_start_pos] & _colourbitsclear) | rgb_bits;
    ++bit_start_pos;
  }
}

esp_err_t MbiDmaInterface::sendFrame() {
  return sendFrameBuffer(_back_buf_idx);
}

esp_err_t MbiDmaInterface::sendFrameBuffer(uint8_t buf_idx) {
  if (!_ready || buf_idx >= _buffer_count || _frame_buffers[buf_idx] == nullptr) {
    ESP_LOGE(TAG, "sendFrameBuffer(%u): DMA bus/buffer not initialised", (unsigned)buf_idx);
    return ESP_ERR_INVALID_STATE;
  }

  const esp_err_t grey_ret =
      _bus.send_stuff_once(_frame_buffers[buf_idx], _frame_bytes, true);
  if (grey_ret != ESP_OK) {
    ESP_LOGE(TAG, "greyscale LCD DMA transfer failed: %s (%d)",
             esp_err_to_name(grey_ret), (int)grey_ret);
  }
  return grey_ret;
}

void MbiDmaInterface::restoreLatchBitsForBuffer(ESP32_GREY_DMA_STORAGE_TYPE *buf) {
  if (buf == nullptr) {
    return;
  }
  for (size_t row = 0; row < PANEL_SCAN_LINES; ++row) {
    for (size_t chan = 0; chan < PANEL_MBI_LED_CHANS; ++chan) {
      const size_t latch_pos = row * MBI_ENTRIES_PER_ROW +
                               chan * MBI_ENTRIES_PER_IC +
                               MBI_ENTRIES_PER_IC - 1;
      buf[latch_pos] |= (ESP32_GREY_DMA_STORAGE_TYPE)BIT_LAT;
    }
  }
}

void MbiDmaInterface::restoreFrameLatchBits() {
  for (uint8_t i = 0; i < _buffer_count; ++i) {
    restoreLatchBitsForBuffer(_frame_buffers[i]);
  }
}

void MbiDmaInterface::resetFrameBuffer() {
  for (uint8_t i = 0; i < _buffer_count; ++i) {
    if (_frame_buffers[i] != nullptr) {
      memset(_frame_buffers[i], 0, _frame_bytes);
      restoreLatchBitsForBuffer(_frame_buffers[i]);
    }
  }
}
