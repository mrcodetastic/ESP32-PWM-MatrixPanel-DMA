# ESP32-PWM-MatrixPanel-DMA

A unified hardware-DMA library for **S-PWM (Scrambled-PWM / embedded-SRAM) HUB75E LED matrix panels** on **ESP32-S3**, **ESP32-P4**, **ESP32-S2**, and **Classic ESP32**.

Modern high-refresh (3,840 Hz+) P2.5 / P2.0 / P1.86 HUB75E panels use embedded-PWM column drivers such as `FM6373`, `SM16380SA/SH`, `DP3264`, `ICND2055`, `ICND1065L`, `FM6363`, `FM6353`, `ICND2153`, and `MBI5153` that **do not work** with standard BCM HUB75 libraries like `ESP32-HUB75-MatrixPanel-DMA`. This library drives all three S-PWM signaling families over a single 16-bit parallel DMA bus with zero-tear, flicker-free refresh and an interactive **S-PWM Register Finder**.

> **Status:** Core protocol encoders, row multiplexers, Register Finder, and native PC waveform tests are complete and verified. Hardware HALs for ESP32-S3 (`LCD_CAM` + GDMA), ESP32-P4 (`PARLIO` + AXI-GDMA), ESP32-S2 (`I2S0` LCD), and Classic ESP32 (`I2S1` SRAM bounce-ring) are implemented and ready for community glass testing across panel variants.

---

## Supported S-PWM Column & Row Driver ICs

| Timing Group | Column Driver ICs | Scan / PWM Signaling |
| :--- | :--- | :--- |
| **Group A** | `MBI5153` / `MBI5152`, `FM6353`, `ICND2153`, `ICN2053` | `OE` (`GCLK`) drives PWM & row counting; `CLK` (`DCLK`) shifts data only |
| **Group B** | `FM6363`, `FM6363B`, `FM6363C` | Continuous `CLK` for PWM + 74-pulse `OE` packet per row |
| **Group C** | `FM6373` / `FM6373D`, `SM16380SA` / `SM16380SH`, `DP3264` / `DP3269` / `DP3364`, `ICND2055`, `ICND1065L` | Continuous `CLK` for PWM + single `4-CLK` `OE` row trigger + seamless scan-during-upload |

**Supported Row Multiplexers:**
- Binary `A..E` decoders (`74HC138`, `SM5166P/PF`, `TC7258`, `TC7262G`)
- 3-wire shift-register decoders (`DP32019B`, `DP32020A/B`, `TC7559KB`, `SM5368`, `HX6158HSP`) — Type 1, Type 2, and 2-wire variants.

---

## Documentation

- **[Architecture Overview](docs/ARCHITECTURE.md)** — Layered design, 16-bit parallel word map, Descriptor-Chain Splicing flow diagrams, and Bounce-Ring architecture.
- **[How to Use Guide](docs/HOW_TO_USE.md)** — Wiring, level shifting, PlatformIO / Arduino / ESP-IDF install, Quick Start, Interactive Register Finder, NovaStar `.rcfgx` importing, and troubleshooting.
- **[Credits & Attribution](docs/CREDITS.md)** — Full acknowledgments and licenses for the community libraries, reverse-engineering threads, and register catalogs this project builds upon.

---

## Tools & Examples

- **Examples:**
  - [`examples/Basic/Basic.ino`](examples/Basic/Basic.ino) — RGB888 animated gradient quick start.
  - [`examples/GFX_Text/GFX_Text.ino`](examples/GFX_Text/GFX_Text.ino) — `Adafruit_GFX` scrolling text & shapes.
  - [`examples/Chained_Panels/Chained_Panels.ino`](examples/Chained_Panels/Chained_Panels.ino) — Multi-panel chained / serpentine layout.
  - [`examples/SPWM_Register_Finder/SPWM_Register_Finder.ino`](examples/SPWM_Register_Finder/SPWM_Register_Finder.ino) — Interactive Serial CLI + BOOT button register & timing finder with NVS persistence and C++ preset export.
  - [`examples/SPWM_Web_Studio/SPWM_Web_Studio.ino`](examples/SPWM_Web_Studio/SPWM_Web_Studio.ino) — Wi-Fi SoftAP browser bring-up studio (`http://192.168.4.1`) with live custom hex register testing.
- **Host Tools:**
  - [`tools/spwm_rcfgx_and_waveform_studio.html`](tools/spwm_rcfgx_and_waveform_studio.html) — Standalone offline browser NovaStar `.rcfgx` converter & 16-bit waveform visualizer.
  - [`tools/import_spwm_profiles.py`](tools/import_spwm_profiles.py) — Python CLI importer for `DMD_STM32` profile headers and NovaStar `.rcfgx` XML files.
- **Native PC Unit Tests:**
  - Run `make -C test test` to verify Group A/B/C framing, OE pulse counts, row-mux look-ahead, sparse columns, and Register Finder end-to-end.

---

## Legacy 20-Pin `MBI5153GP` Prototypes (`extras/`)

The original 78×78 4-quarter (20-pin) DMG1083 `MBI5153GP` hardware experiments are preserved under [`extras/`](extras/):
- [`extras/esp32s2_i2s_24bit_dma_platformio_v1`](extras/esp32s2_i2s_24bit_dma_platformio_v1) & [`v2`](extras/esp32s2_i2s_24bit_dma_platformio_v2) — ESP32-S2 `I2S0` 24-bit parallel DMA (SRAM & PSRAM).
- [`extras/esp32s3_gdma_lcd_gspi2_dma_platformio`](extras/esp32s3_gdma_lcd_gspi2_dma_platformio) — ESP32-S3 `LCD_CAM` 16-bit + `GPSPI2` octal segmented DMA.
- [`extras/esp32p4_parlio_24bit_dma_platformio`](extras/esp32p4_parlio_24bit_dma_platformio) — ESP32-P4 `LCD_CAM` 24-bit AXI-GDMA (+ BitScrambler test).
- [`MBI5153/`](MBI5153/) — `MBI5153GP` datasheets and `DCLK` vs `GCLK` timing notes.

## License

Licensed under **GPL-3.0-or-later** — see [`LICENSE`](LICENSE).
