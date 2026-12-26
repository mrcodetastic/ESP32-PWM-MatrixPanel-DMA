# How to Use ESP32-PWM-MatrixPanel-DMA

## 1. Hardware Requirements & Wiring

### Supported Boards
| Board / SoC | Recommended Mode | Peripheral | PSRAM Needed? |
| :--- | :--- | :--- | :--- |
| **ESP32-S3** (N8R8, N16R8, N8R2) | Descriptor-Splice (Primary) | `LCD_CAM` 16-bit + AHB-GDMA | Recommended (2 MB+) |
| **ESP32-P4** (Nano / WiFi6) | Descriptor-Splice (Primary) | `PARLIO` TX 16-bit + AXI-GDMA | Recommended |
| **ESP32-S2** (Lolin S2 Mini) | Descriptor-Splice | `I2S0` LCD 16-bit DMA | Optional (PSRAM supported) |
| **Classic ESP32** (WROOM-32 / Trinity) | Internal-SRAM Bounce-Ring | `I2S1` LCD 16-bit DMA | **No** (0 bytes PSRAM) |

### Electrical Notes (Read Before Powering On!)
- **5 V Level Shifter Strongly Recommended:** Many modern S-PWM panels use `74HC245` (not `74HCT245`) input buffers whose logic-high threshold at 5 V is ~3.5 V—above ESP32's 3.3 V GPIO output. Use a `74HCT245` / `74AHCT125` level shifter or an adapter board like the **Seengreat RGB Matrix Adapter Board (E) V2.x**.
- **Short Ribbon Cables:** Keep the HUB75E ribbon cable under 15 cm for clean 5–10 MHz clock edges.
- **Separate 5 V Power Supply:** Power the LED panel from a dedicated 5 V PSU and tie `GND` to the ESP32 `GND`.
- **Avoid Reserved GPIOs:** On ESP32-S3 Octal-PSRAM modules (N8R8 / N16R8), do **not** assign panel pins to `GPIO 35, 36, 37` (PSRAM) or `GPIO 19, 20` (USB).

### Built-In Pin Presets (`spwm::Pins`)
| Preset | R1 | G1 | B1 | R2 | G2 | B2 | A | B | C | D | E | LAT | OE | CLK |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `Pins::seengreatS3()` | 18 | 8 | 17 | 16 | 1 | 15 | 7 | 48 | 6 | 47 | 2 | 21 | 4 | 5 |
| `Pins::genericS3()` | 42 | 41 | 40 | 38 | 39 | 37 | 45 | 36 | 48 | 35 | 21 | 47 | 14 | 2 |
| `Pins::seengreatP4()` | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
| `Pins::trinityESP32()` | 25 | 26 | 27 | 14 | 12 | 13 | 23 | 19 | 5 | 17 | 18 | 4 | 15 | 16 |
| `Pins::lolinS2Mini()` | 18 | 21 | 16 | 17 | 1 | 2 | 39 | 40 | 36 | 33 | 34 | 37 | 38 | 35 |

---

## 2. Installation

### PlatformIO (Recommended)
Add this repository to your `platformio.ini` (requires Arduino-ESP32 3.x / ESP-IDF 5.1+ such as `pioarduino`):

```ini
[env:esp32s3]
platform = https://github.com/pioarduino/platform-espressif32/releases/download/stable/platform-espressif32.zip
board = esp32-s3-devkitc-1
framework = arduino
board_build.arduino.memory_type = qio_opi
build_flags = -DBOARD_HAS_PSRAM
lib_deps =
  https://github.com/mrcodetastic/ESP32-PWM-MatrixPanel-DMA.git
  adafruit/Adafruit GFX Library ; optional, only needed for <spwm_gfx.h>
```

### Arduino IDE
1. Download this repository as a ZIP.
2. Open Arduino IDE → **Sketch → Include Library → Add .ZIP Library...**
3. Select **Tools → PSRAM → OPI PSRAM** (for ESP32-S3 N8R8 / N16R8) or **QSPI PSRAM** (for N8R2).

### ESP-IDF Component
Clone into `components/ESP32-PWM-MatrixPanel-DMA` or reference via `EXTRA_COMPONENT_DIRS`. `CMakeLists.txt` automatically selects the matching SoC HAL for `esp32s3`, `esp32p4`, `esp32s2`, or `esp32`.

---

## 3. Quick Start

```cpp
#include <Arduino.h>
#include <ESP32-SPWM-MatrixPanel-DMA.h>

spwm::SpwmMatrixPanel matrix;

void setup() {
  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::FM6373;         // FM6373, SM16380, DP3264, ICND2055, ICND1065L, FM6363, FM6353, MBI5153
  cfg.row_mux      = spwm::RowMuxType::BINARY_ABCDE; // Or SHIFTREG_ABC_TYPE1 / TYPE2 for DP32019B / TC7559KB / SM5368
  cfg.panel_width  = 128;
  cfg.panel_height = 64;
  cfg.scan_lines   = 32;
  cfg.pins         = spwm::Pins::seengreatS3();

  matrix.begin(cfg);
  matrix.fillScreenRGB888(0, 64, 255);
  matrix.show();
}

void loop() {}
```

For `Adafruit_GFX` fonts and primitives, include `<spwm_gfx.h>` and instantiate `spwm::SpwmMatrixPanelGFX` (see [examples/GFX_Text/GFX_Text.ino](../examples/GFX_Text/GFX_Text.ino)).

---

## 4. Finding Your Panel's Registers (Interactive Register Finder)

Most modern S-PWM panels (`FM6373`, `SM16380`, `DP3264`, `ICND2055`, `ICND1065L`) require **13 to 47 register words per color channel** that depend on both the column IC and the row decoder IC printed on the back of your PCB.

### Step 1: Flash the Interactive Register Finder
Open and flash [examples/SPWM_Register_Finder/SPWM_Register_Finder.ino](../examples/SPWM_Register_Finder/SPWM_Register_Finder.ino) (Serial CLI + BOOT button) or [examples/SPWM_Web_Studio/SPWM_Web_Studio.ino](../examples/SPWM_Web_Studio/SPWM_Web_Studio.ino) (phone/desktop browser UI at `http://192.168.4.1`).

### Step 2: Tune Live Over Serial (`115200` baud)
| Key | Action |
| :---: | :--- |
| `d` | Cycle S-PWM column chip family (`FM6373`, `SM16380`, `DP3264`, ...) |
| `n` / `p` | Next / previous built-in register profile (`regtypeN`) |
| `m` | Cycle row multiplexer (`BINARY_ABCDE`, `SHIFTREG_ABC_TYPE1`, `TYPE2`, `2WIRE`) |
| `[` / `]` | Adjust OE look-ahead clocks (`-2` / `+2`) to eliminate row bleeding/ghosting |
| `-` / `+` | Adjust grayscale MSB bit (`11..16`) if colors wrap or stay dim |
| `c` | Toggle per-channel R/G/B registers vs. broadcast Red |
| `t` | Cycle diagnostic patterns: `GRADIENT`, `ALIGN`, `TEXTSCROLL`, `TEAR` |
| `s` | Save winning configuration to ESP32 NVS |
| `e` | Export a ready-to-paste `spwm::PanelConfig` C++ snippet |

### Step 3: Importing a Seller's NovaStar `.rcfgx` or `DMD_STM32` Header
If none of the built-in profiles match your panel, ask the seller for their NovaStar `.rcfgx` file (or pick a scan header from `board707/DMD_STM32/register_test/profiles/`):
- **Browser (No install):** Open [tools/spwm_rcfgx_and_waveform_studio.html](../tools/spwm_rcfgx_and_waveform_studio.html), drop your `.rcfgx` file, and copy the generated `spwm::RegisterProfile` struct (or paste the extracted hex directly into `SPWM_Web_Studio`).
- **Python CLI:**
  ```bash
  python3 tools/import_spwm_profiles.py --dmd-header fm6373_scan_32.h --chip FM6373 --scan 32 -o my_profiles.h
  python3 tools/import_spwm_profiles.py --rcfgx panel.rcfgx --chip FM6373 --scan 32 -o panel_profile.h
  ```
  Pass the generated array to `finder.setExtraProfiles(kImportedSpwmProfiles, kImportedSpwmProfiles_COUNT);`.

---

## 5. Flash / OTA Safety & Troubleshooting

### Safe NVS / LittleFS / OTA Writes
When using PSRAM Descriptor-Splice mode on ESP32-S3 / ESP32-P4, wrap flash writes so DMA stays inside the internal-SRAM scan ring:
```cpp
matrix.pauseForFlash();
// ... NVS / SPIFFS / LittleFS / OTA write ...
matrix.resumeFromFlash();
```

### Troubleshooting
| Symptom | Likely Cause & Fix |
| :--- | :--- |
| Panel stays completely dark | Check 5 V power, `IN` vs `OUT` port, level shifting (`74HCT245`), then press `d` / `n` in `SPWM_Register_Finder`. |
| Image repeats / folds vertically | Wrong row multiplexer! Press `m` in `SPWM_Register_Finder` to switch between `BINARY_ABCDE` and `SHIFTREG_ABC_TYPE1`/`TYPE2`. |
| Faint ghosting or smeared first row | Adjust OE look-ahead with `[` / `]` in `SPWM_Register_Finder` or toggle `c` (per-channel R/G/B regs). |
| Colors wrap / invert at bright levels | Grayscale MSB bit mismatch; press `-` / `+` to test `12`, `13`, `14`, or `16`. |
| Panel blanks during Wi-Fi / OTA | Call `matrix.pauseForFlash()` / `resumeFromFlash()` around flash writes, or lower `cfg.bus_freq_hz` to `8000000`. |

---

## 6. Running the Native PC Unit Tests
You can verify protocol framing, OE pulse counts, row-mux look-ahead timing, and sparse column mapping on any Linux/macOS machine without hardware:
```bash
make -C test test
```
