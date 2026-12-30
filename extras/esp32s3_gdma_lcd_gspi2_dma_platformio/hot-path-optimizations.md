# Hot-Path Review & Optimization Reference (ESP32-S3 MBI5153 20-Pin SPWM Matrix)

This document summarizes the performance bottlenecks identified in the ~22 FPS baseline (~45.5 ms/frame) and details the software, bitplane-transposition, dirty-tracking, and dual-core DMA optimizations implemented across the driver and `src/main.cpp`.

---

## 1. Architecture Clarification: GCLK DMA Buffer vs. Greyscale DMA Buffer

The driver uses two independent ESP32-S3 peripherals and DMA rings:

1. **GCLK & Row-Address DMA Buffer (`spi_tx_octal_payload` on `GPSPI2`)**:
   - **100% static at runtime.** It continuously clocks `MBI_GCLK` (257 pulses per scan line with GCLK multiplier enabled) and cycles the 5 row-address pins (`ADDR_A..E` for scan lines `0..19`) in a hardware descriptor ring (`include/spi_dma_seg_tx_payload.h`).
   - Pixel colours never touch the GCLK buffer.
2. **Greyscale Parallel DMA Buffer (`_frame_buffers[0..1]` on `LCD_CAM` + `GDMA`)**:
   - `20 scan lines × 80 MBI columns × 16 serial bit-clocks = 25,600` `uint16_t` words (`51.2 KB` + `128 B` tail padding).
   - Each `uint16_t` word drives 12 RGB data pins in parallel (`G1, B1, R1 .. G4, B4, R4` across bits `0..11`) plus `BIT_LAT` (bit `12`), clocked by `MBI_DCLK` (`LCD_PCLK`).

### Baseline Frame Budget (~22 FPS / ~45.5 ms)

| Phase | Baseline Time | Root Cause |
|---|---:|---|
| `main.cpp` `loop()` render | ~10.5–14.7 ms | Hidden 64-bit software `double` trig/math, per-pixel float divisions & float-to-int casts, column-major cache striding |
| `flushFramebuffer()` conversion | ~25–30 ms (8-bit hack) / ~48 ms (14-bit `setPixel`) | Arduino `-Os` preventing loop unrolling, stack spills in `transpose16x16`, Flash D-cache LUT reads, or 97,344 read-modify-writes without `OPTIMIZE_FOR_SPEED` |
| `sendFrame()` + `GPSPI2 stop` + `sendVsync()` | ~5.0 ms (up to ~18 ms at `CORE_DEBUG_LEVEL >= 3`) | Synchronous single-core waits on GDMA EOF & `GPSPI2` segment boundary; per-frame `memset` + 200-word scan + `ESP_LOGI` inside `sendCommand()` |

---

## 2. `src/main.cpp` Render Loop Optimizations (~14.7 ms $\rightarrow$ < 0.4 ms)

1. **Eliminating 64-bit `double` Software Emulation**:
   - The ESP32-S3 only has a **32-bit single-precision (`float`) hardware FPU**. Any `double` expression traps into slow software IEEE-754 float64 emulation routines.
   - The original loop called `sin(...)` (`double`), used `32.` (`double`), and multiplied by Arduino's `PI` macro (defined as a `double` literal), promoting all four trig calls per column to `double`.
   - Replaced with `constexpr float kTwoPiF = 6.283185307f;` and `sinf()` / `cosf()` with pure `float` reciprocals.
2. **Precomputed Q12 Vertical Blend LUT & Integer Fixed-Point Inner Loop**:
   - The vertical value/saturation blend factor `t(y)` depends only on `y`, not on `x` or time. Precomputing `rgb_q12[y]` and `white_q12[y]` at compile time (`constexpr makeRowWeights()`) removes 6,084 floating-point divisions and 18,252 float-to-`uint8_t` truncations per frame.
3. **Physical Bounds (`78×78` vs `80×80`) & Row-Major Cache Locality**:
   - `framebuffer[y][x + 2]` is stored row-major (`240` bytes/row). Precomputing the 1D column hue multipliers (`col_rf_q8[78]`, `col_gf_q8[78]`, `col_bf_q8[78]`, `col_f_q8[78]`) first and then traversing `for (y) { for (x) }` writes sequential bytes into L1 data cache lines and avoids 316 out-of-bounds calls on `x, y ∈ {78, 79}`.

---

## 3. 32-Bit Register-SWAR 14-Bit Bitplane Explosion (~30 ms $\rightarrow$ ~1.1 ms)

1. **Restoring True 14-Bit CIE Colour Without Extra Latch Logic**:
   - `lumConvTab_14bit_mbi[256]` (placed in `DRAM_ATTR` internal SRAM to avoid Flash D-cache misses) stores 14-bit CIE 1931 values pre-shifted left by 2 (`bits 15..2`), matching MBI5153's 14-bit mode (`bit13..bit0 -> 0 -> 0`).
   - After 16×16 bit transposition, the 14 active PWM bitplanes occupy **`samples 0..13`**, while `samples 14..15` carry `0` for all RGB bits.
   - Because `BIT_LAT` is pre-installed exclusively at **`ic = 4, sample = 15`** (`output_offset + 15`), writing only `samples 0..13` (**7 aligned `uint32_t` stores**) updates all 14 bitplanes across all 4 panel quarters while preserving `BIT_LAT` with **zero branches and zero read-modify-writes**.
2. **32-Bit Register-SWAR Transpose (`transposeAndStoreQuartet14Bit`)**:
   - Pairs of 16-bit GPIO lane words are packed into eight 32-bit registers (`low16 = A[2*m]`, `high16 = A[2*m + 1]`, with `P[0] = P[1] = 0` for the 4 unused/LAT LCD bits).
   - Stages 1–4 transpose two 16-bit rows per bitwise operation completely in Xtensa general-purpose registers (zero stack memory traffic) and write `dst32[0..6]` directly.
   - Marked `IRAM_ATTR` and `__attribute__((optimize("O3")))` so GCC fully unrolls the arithmetic regardless of Arduino's default `-Os` size flag.
   - Skips the two unused left-offset columns (`mx = 0, 1`, saving 40 transposes/frame) and skips Quarter 4 (`y >= 78`) on scan rows `18` and `19`.
3. **Consistent Build Flags in `platformio.ini`**:
   - Added `-DOPTIMIZE_FOR_SPEED=1` to `yd-esp32-s3-n16r8-china` and `esp32-s3-devkitc1-n8r8` so all board targets use the SWAR path instead of falling back to 6,084 scalar `MbiDmaInterface::setPixel()` read-modify-write loops.

---

## 4. Optional Future Extensions (Not Needed for > 50 FPS)

With the `main.cpp` FPU/fixed-point fixes, 32-bit SWAR 14-bit transpose, and pre-baked Vsync buffer, a simple single-buffered synchronous `update()` already reaches **~165–180 FPS** (~0.4 ms render + ~1.1–1.5 ms SWAR flush + ~4.1 ms HW transfer/Vsync). The following were intentionally left out to keep the codebase minimal and save ~51.3 KB of internal DMA SRAM, but are documented here if a future workload needs them:

1. **2D Dirty-Quartet Bitmask (`MbiDirtyMask`, 324 B)**:
   - Because each 32-byte (16-word) DMA block at `(scan_row, mx)` encodes 4 vertical pixels (`y`, `y+20`, `y+40`, `y+60`), tracking dirty `(scan_row, mx)` quartets beats both 1D dirty scan-row (a vertical line dirties 100% of scan rows) and 1D dirty column (a horizontal line dirties 100% of columns).
   - Useful mainly for sparse UI/text updates or skipping Vsync completely on static frames.
2. **Core 0 Async Double-Buffering (+51.3 KB internal DMA SRAM)**:
   - Pinning `sendFrame() -> spi_transfer_loop_stop() -> sendVsync() -> spi_transfer_loop_start()` to Core 0 with a second 51.3 KB greyscale DMA buffer overlaps hardware transfer time with Core 1 rendering, raising the ceiling from ~175 FPS to **~200–245 FPS**.

---

## 5. Hardware Transfer Notes

1. **Pre-Baked Static Vsync Buffer (`_vsync_buffer`)**:
   - Previously, `sendVsync()` zeroed a 1,200-byte scratch buffer, rebuilt the 2-clock `BIT_LAT` pulse, scanned 200 words, and executed `ESP_LOGI` on every frame (adding ~7–13 ms/frame whenever `CORE_DEBUG_LEVEL >= 3`).
   - `_vsync_buffer` is now built once in `MbiDmaInterface::begin()` and transmitted directly via `_bus.send_stuff_once()`, eliminating per-frame `memset`, scanning, and serial stalls.
2. **Keeping `LCD_CAM` PCLK Untouched (`8 MHz`) for Wiring Signal Integrity**:
   - `LCD_PCLK_TARGET_HZ` in `src/lcd_gdma_parallel16.cpp` is deliberately kept untouched at **`8,000,000 Hz`** (`8 MHz`) because physical wiring / ribbon capacitance is sensitive to higher parallel clock rates.
