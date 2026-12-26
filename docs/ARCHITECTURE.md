# Architecture Overview — ESP32-PWM-MatrixPanel-DMA

## 1. Why S-PWM Panels Require a Different DMA Engine

Traditional HUB75 LED panels (`ICN2037`, `FM6124`, `SM16208`, `DP5125D`) use simple shift registers: the MCU must continuously stream raw 1-bit bitplanes and toggle `OE` for Binary Code Modulation (BCM).

Modern **S-PWM (Scrambled-PWM / embedded-SRAM)** HUB75E panels (`FM6373`, `SM16380SA/SH`, `DP3264`, `ICND2055`, `ICND1065L`, `FM6363`, `FM6353`, `ICND2153`, `MBI5153`) store a full 12-to-16-bit grayscale frame inside each column driver IC and generate high-frequency PWM (3,840 Hz+) internally. Driving them reliably from an ESP32 requires:

1. **Multi-register initialization** (from 2 to 47 × 16-bit words per R/G/B lane).
2. **16-bit MSB-first grayscale SRAM uploads** (`scan_lines × 16 channels × N chips × 16 bits`).
3. **Cycle-exact, jitter-free scan clocking** (`CLK`, `OE`/`GCLK`, and row-multiplexer `A..E` signals) that **never stalls** during Wi-Fi, BLE, or flash writes.

---

## 2. Layered System Architecture

```mermaid
flowchart TD
    UserApp["User Sketch / Adafruit_GFX / VirtualMatrix Chaining"] --> FBLayer["Framebuffer & CIE-1931 LUT Layer (RGB888 / RGB565 -> 12..16-bit Grayscale)"]

    FBLayer --> Encoder["Declarative SPWM Waveform & Protocol Encoder (SpwmEncoder)"]
    ProfileDB["Built-in Chip & Register Catalog + NVS / Custom .rcfgx Profile"] --> Encoder
    FinderUI["Interactive Bring-Up Tool (Serial CLI + Button + Wi-Fi Web Studio + Offline HTML)"] --> ProfileDB

    subgraph ProtocolEngines["Protocol Group Encoders"]
        GrpA["Group A: GCLK-PWM (MBI5153, FM6353, ICN2153, ICN2053)"]
        GrpB["Group B: Dual-Clock 74-OE (FM6363)"]
        GrpC["Group C: DCLK-PWM + 4-CLK OE + Seamless Scan-During-Upload (FM6373, SM16380, DP3264, ICND2055, ICND1065L)"]
    end

    Encoder --> GrpA
    Encoder --> GrpB
    Encoder --> GrpC

    subgraph MuxEncoders["Row Multiplexer Waveform Mixers"]
        MuxBin["Binary A..E (74HC138 / SM5166 / TC7262)"]
        MuxSR["Shift-Reg A/B/C (DP32019B / DP32020B / TC7559KB / SM5368 / HX6158HSP)"]
    end

    GrpA --> MuxEncoders
    GrpB --> MuxEncoders
    GrpC --> MuxEncoders

    subgraph TransportHAL["ESP32 16-Bit Parallel DMA Transport HAL"]
        HalS3["ESP32-S3: LCD_CAM 16-bit AHB-GDMA (Descriptor-Splice)"]
        HalP4["ESP32-P4: PARLIO TX 16-bit AXI-GDMA (Descriptor-Splice)"]
        HalS2["ESP32-S2: I2S0 LCD 16-bit DMA (Descriptor-Splice)"]
        HalESP32["Classic ESP32: I2S1 LCD 16-bit (Internal-SRAM Bounce-Ring)"]
    end

    MuxEncoders --> TransportHAL
```

---

## 3. Single-Bus 16-Bit Parallel Word Layout

Standard HUB75E panels expose **14 signal pins** (`R1, G1, B1, R2, G2, B2, A, B, C, D, E, LAT, OE, CLK`). All 14 signals—including `CLK` itself—fit inside a **single `uint16_t` parallel DMA bus word**:

| Bus Bit | Signal | Role Across S-PWM Groups |
| :--- | :--- | :--- |
| `0..5` | `R1, G1, B1, R2, G2, B2` | 6 parallel grayscale/register data lanes (packed via `transpose16x16`) |
| `6..10` | `A, B, C, D, E` | 5-bit binary row address **or** 3-wire shift-register (`A=CLK, B=EN, C=DATA`) |
| `11` | `LAT` | Per-channel data latch, command pulse bursts (`3/11/14`), and `VSYNC` |
| `12` | `OE` (`GCLK`) | **Group A:** high-rate `GCLK`; **Group B:** `74`-pulse burst; **Group C:** `4-CLK` row advance pulse |
| `13` | `CLK` (`DCLK`) | Software-shaped clock (`ClockMode::EMBEDDED_BIT13`, 2 words/CLK) or unused in `HARDWARE_PCLK` mode |
| `14` | `DBG` | Optional logic-analyzer trigger pin |
| `15` | `GATE` | Reserved / optional PARLIO clock-gate bit |

### Why Embedding `CLK` on Bit 13 Solves All Three S-PWM Groups
- **Group A (`MBI5153`, `FM6353`, `ICN2153`, `ICN2053`):** During idle scan rings, Bit 13 (`DCLK`) stays `0` while Bit 12 (`GCLK`) toggles freely. Before `VSYNC`, `GCLK` drops `LOW` for exact setup/hold compliance while `DCLK` clocks the `3-CLK` `LAT` pulse.
- **Group B (`FM6363`):** Bit 13 (`CLK`) toggles continuously while Bit 12 (`OE`) emits a 74-pulse train inside every 212-clock row period.
- **Group C (`FM6373`, `SM16380`, `DP3264`, `ICND2055`, `ICND1065L`):** Bit 13 (`CLK`) toggles continuously while Bit 12 (`OE`) emits a single `4-CLK` high pulse every `112` / `228` / `232` clocks, and `A..E` switches `16–38` clocks ahead of `OE`. Slow configuration writes simply stretch `CLK` low/high phases by repeating words—no peripheral clock reconfiguration needed.

---

## 4. Descriptor-Chain Splicing (Zero-Tear, Zero-Blanking Refresh)

On **ESP32-S3** (`LCD_CAM` + AHB-GDMA), **ESP32-P4** (`PARLIO` TX + AXI-GDMA), and **ESP32-S2** (`I2S0` LCD DMA), the transport HAL uses **atomic descriptor-chain splicing**:

```mermaid
flowchart LR
    subgraph IdleScan["Continuous Free-Run Scan (Internal SRAM, 0% CPU)"]
        ScanA["Scan Ring A (14-30 KB)"] -->|"desc[last].next loops to head"| ScanA
    end

    subgraph FrameUpdate["On show() / flipDMABuffer() (Double-Buffered PSRAM)"]
        RegHdr["Optional Rotating/Boot Reg Block"] --> PixUp["16-bit Pixel Upload + Interleaved OE & Look-Ahead Mux"]
        PixUp --> VsyncTail["1-CLK LAT=0 Sep + VSYNC + Scan-Pass Alignment Pad"]
    end

    subgraph NextScan["Seamless Handoff (Internal SRAM)"]
        ScanB["Scan Ring B (14-30 KB)"] -->|"desc[last].next loops to head"| ScanB
    end

    ScanA -.->|"Atomic pointer splice at end of scan pass"| RegHdr
    VsyncTail -->|"Tail descriptor points directly to Scan Ring B"| ScanB
```

### How Seamless Scan-During-Upload Prevents Flicker & Row Drift
Group C chips (`FM6373`, `SM16380`, `DP3264`, `ICND2055`) track which physical row is illuminated by **counting `OE` pulses**, not by sampling `A..E`. If `OE` stops during a 13 ms upload, the panel blinks. If the upload ends mid-scan-pass, the chip's internal row pointer drifts out of sync with `A..E`.

`SpwmEncoder::encodeFrameUploadRgb888()` solves both simultaneously:
1. During pixel shifting, it superimposes the exact `(OE | ABCDE)` control word at every clock (`scan_clk % pass_clks`).
2. After the final channel latch, it inserts a mandatory **`1-CLK` `LAT=0` separator** before the `3-CLK` `VSYNC` pulse so they never merge into a 4-clock `LAT` pulse.
3. It pads the remainder of the upload with blank-RGB scan clocks until `scan_clk % (scan_lines × clks_per_row) == 0`. When GDMA follows the tail descriptor into `Scan Ring B`, both the chip's `OE` counter and the external row mux land cleanly on **Row 0, Clock 0**.
4. During NVS or OTA flash writes, `pauseForFlash()` holds the DMA inside the internal-SRAM scan ring (`Scan Ring A/B`) with **zero PSRAM bus traffic**, keeping the display lit and flicker-free.

---

## 5. PSRAM-Less Internal-SRAM Bounce-Ring Mode (Classic ESP32)

For **Classic ESP32 (`ESP32-WROOM-32`)** boards without PSRAM, `src/hal/spwm_hal_esp32_i2s.cpp` uses a **6-slot internal-SRAM circular bounce ring** (`6 × 4 KB = 24 KB` DMA ring + RGB565 snapshot) driven by `I2S1` in 16-bit LCD mode (`I2S1O_DATA_OUT8_IDX..23`, with hardware `WS` clock). An `out_eof` ISR wakes a pinned Core 1 refresh task that calls `SpwmEncoder::encodeUploadSliceRgb565()` to stream upload slices on the fly with zero PSRAM.

---

## 6. Legacy 20-Pin 4-Quarter `MBI5153GP` Prototypes (`extras/`)

The original 20-pin (`12 RGB` across 4 panel quarters) DMG1083 `78×78` prototypes are preserved untouched in `extras/`:
- `extras/esp32s2_i2s_24bit_dma_platformio_v1/` & `v2/` (ESP32-S2 24-bit `I2S0` LCD circular DMA)
- `extras/esp32s3_gdma_lcd_gspi2_dma_platformio/` (ESP32-S3 `LCD_CAM` 16-bit + `GPSPI2` octal segmented loop)
- `extras/esp32p4_parlio_24bit_dma_platformio/` (ESP32-P4 24-bit `LCD_CAM` AXI-GDMA)
