// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>

namespace spwm {

// 14-bit CIE-1931 luminance table (0..255 -> 0..16383), ported from MbiDmaInterface.
// Scaled at lookup time to any target bit depth (12..16) and global brightness (0..255).
extern const uint16_t kCie14BitLut[256];

// Convert an 8-bit linear channel value into a 16-bit S-PWM grayscale word
// positioned according to `msb_bit_pos` (12..16) and `left_aligned`.
inline uint16_t mapColorToGrayscale16(uint8_t value8,
                                      uint8_t brightness,
                                      uint8_t msb_bit_pos,
                                      bool left_aligned) {
  if (value8 == 0 || brightness == 0) return 0;
  uint32_t scaled = (static_cast<uint32_t>(kCie14BitLut[value8]) * brightness) / 255u;
  if (left_aligned) {
    // 14-bit value placed in top bits [15:2], optionally shifted right if msb_bit_pos < 16
    uint16_t word = static_cast<uint16_t>(scaled << 2);
    if (msb_bit_pos < 16) {
      word >>= (16u - msb_bit_pos);
    }
    return word;
  } else {
    // Right-aligned inside [msb_bit_pos-1 : 0]
    if (msb_bit_pos >= 14) {
      return static_cast<uint16_t>(scaled << (msb_bit_pos - 14u));
    }
    return static_cast<uint16_t>(scaled >> (14u - msb_bit_pos));
  }
}

// Fast 16x16 in-place bit matrix transpose (ported from ESP32-S3 MbiDmaInterface).
// On entry: A[lane] = 16-bit grayscale word for parallel lane `lane`.
// On exit : A[bit]  = parallel lane bits for bit position `bit`.
inline void transpose16x16(uint16_t A[16]) {
  uint16_t t;
  for (int k = 0; k < 8; ++k) {
    t = (A[k] ^ (A[k + 8] >> 8)) & 0x00FFu;
    A[k] ^= t;
    A[k + 8] ^= static_cast<uint16_t>(t << 8);
  }
  for (int k = 0; k < 16; k += 8) {
    for (int j = 0; j < 4; ++j) {
      t = (A[k + j] ^ (A[k + j + 4] >> 4)) & 0x0F0Fu;
      A[k + j] ^= t;
      A[k + j + 4] ^= static_cast<uint16_t>(t << 4);
    }
  }
  for (int k = 0; k < 16; k += 4) {
    for (int j = 0; j < 2; ++j) {
      t = (A[k + j] ^ (A[k + j + 2] >> 2)) & 0x3333u;
      A[k + j] ^= t;
      A[k + j + 2] ^= static_cast<uint16_t>(t << 2);
    }
  }
  for (int k = 0; k < 16; k += 2) {
    t = (A[k] ^ (A[k + 1] >> 1)) & 0x5555u;
    A[k] ^= t;
    A[k + 1] ^= static_cast<uint16_t>(t << 1);
  }
}

}  // namespace spwm
