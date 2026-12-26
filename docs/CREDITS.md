# Credits, Attribution & Acknowledgments

This library synthesizes years of open-source hardware reverse engineering, logic-analyzer captures, register-profile mining, and ESP32 DMA peripheral engineering from the LED matrix community.

Because portions of this unified library were designed and drafted with AI assistance building directly upon public open-source repositories, we explicitly credit every author, project, and license whose knowledge and work made this possible:

---

## 1. S-PWM Protocol Reverse Engineering & Register Catalogs

- **[board707/DMD_STM32](https://github.com/board707/DMD_STM32)** *(GPL-3.0)* — **Dmitry (@board707)**
  - Pioneered the 3-group classification of S-PWM drivers (Group A: `FM6353`/`ICND2153`; Group B: `FM6363`; Group C: `DP3264`/`ICND2055`/`FM6373`/`SM16380SH`/`ICND1065L`), hosts the GPL-3.0 `DMD_STM32` repository and register profiles, and contributed foundational HUB75 pixel pattern descriptions for 4- and 8-scan matrices.

- **[kingdo9/rpi-rgb-led-matrix_pwm_experiment](https://github.com/kingdo9/rpi-rgb-led-matrix_pwm_experiment)** *(GPL-2.0)* — **@kingdo9**
  - Created the original **interactive sPWM register finder (`register_test`)** (contributed via PR to `board707/DMD_STM32`) and its per-chip / per-scan register profile catalog (`register_test/profiles/*`), from which our built-in profiles in [`src/spwm_profiles.cpp`](../src/spwm_profiles.cpp) and importer in [`tools/import_spwm_profiles.py`](../tools/import_spwm_profiles.py) are derived.
  - Documented declarative `SPWM_Panel_Settings`, init scripts (`LAT` bursts + unlock/lock `0x00AA`/`0x01AA`/`0x0055`/`0x0155` + rotating RGB register framing), `SM16380SH` `0xF003` framing, sparse 172-column `ICND1065L` slot skipping, and Demo 15 diagnostic scenes (`GRADIENT`, `ALIGN`, `TEXTSCROLL`, `TEAR`).

- **[hzeller/rpi-rgb-led-matrix Issue #1866](https://github.com/hzeller/rpi-rgb-led-matrix/issues/1866)** — **Henner Zeller (@hzeller), @board707, @kingdo9, @marcmerlin, @CamelCaseName, @edozan-a11y, and community contributors**
  - Central community repository of S-PWM datasheets, KingST / PulseView logic captures, register spreadsheets, shift-register row-driver notes (`DP32019B`, `DP32020B`, `TC7559KB`, `SM5368`, `HX6158HSP`), and gamma LUT tools.

---

## 2. ESP32 S-PWM DMA Implementations & Techniques

- **[StubbyDevs/sm16380-esp32s3-dma](https://github.com/StubbyDevs/sm16380-esp32s3-dma)** *(GPL-3.0-or-later)* — **StubbyDevs**
  - Demonstrated the single-bus 16-bit ESP32-S3 `LCD_CAM` + GDMA architecture with software-shaped `CLK` on a data bit, internal-SRAM circular scan rings, double-buffered PSRAM upload programs spliced atomically at scan-pass boundaries, seamless scan-during-upload padding to integer scan passes, and `flashHold()` / `flashRelease()` safety.

- **[CorruptName/SM16380](https://github.com/CorruptName/SM16380)** *(MIT)* — **CorruptName**
  - Demonstrated ESP32-P4 `PARLIO` TX + AXI-GDMA `gdma_link_list` descriptor-chain handoff and `SM16380` post-latch settle clock timing.

- **[danbrun/hub75-pwm-esp](https://github.com/danbrun/hub75-pwm-esp)** — **@danbrun**
  - Documented the exact clock-by-clock `FM6373_SIGNAL_SPEC.md` and proved zero-PSRAM multi-slot internal-SRAM `I2S1` LCD bounce-ring streaming on Classic ESP32 (`ESP32-WROOM-32` / ESP32-Trinity).

- **[LAutour/ESP32-HUB75-MatrixPanel-DMA-ICN2053](https://github.com/LAutour/ESP32-HUB75-MatrixPanel-DMA-ICN2053)** & **[SebiTimeWaster/ICN2053_ESP32_LedWall](https://github.com/SebiTimeWaster/ICN2053_ESP32_LedWall)**
  - Early ESP32 `ICN2053` reverse engineering, LEDVISION register captures, and I2S DMA techniques.

---

## 3. Original Author & Legacy Hardware Prototypes (`extras/`)

- **[mrcodetastic/ESP32-PWM-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-PWM-MatrixPanel-DMA)** & **[mrcodetastic/ESP32-HUB75-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA)** — **@mrcodetastic**
  - Original ESP32-S2 (`I2S0` 24-bit LCD + PSRAM EDMA + cache writeback), ESP32-S3 (`LCD_CAM` + `GPSPI2` segmented DMA + `transpose16x16` + 14-bit CIE-1931 LUT), and ESP32-P4 (`LCD_CAM` AXI-GDMA) `MBI5153GP` implementations preserved in `extras/`.
- **[MCJack123/craftos-esp](https://github.com/MCJack123/craftos-esp)** — **@MCJack123**
  - Original ESP32-S3 `GPSPI2` segmented-transfer DMA loop concept used in `extras/esp32s3_gdma_lcd_gspi2_dma_platformio/`.
- **[mathiasvr CIE-1931 LUT gist](https://gist.github.com/mathiasvr/19ce1d7b6caeab230934080ae1f1380e)** — CIE-1931 luminance curve reference.
- **[Adafruit_GFX](https://github.com/adafruit/Adafruit-GFX-Library)** — Optional graphics primitive & font API wrapped by [`include/spwm_gfx.h`](../include/spwm_gfx.h).

---

## License

This repository is licensed under the **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)** — see [`LICENSE`](../LICENSE). This aligns cleanly with `board707/DMD_STM32` (GPL-3.0) and `StubbyDevs/sm16380-esp32s3-dma` (GPL-3.0-or-later).
