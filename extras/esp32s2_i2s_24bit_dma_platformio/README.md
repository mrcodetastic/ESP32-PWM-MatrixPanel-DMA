# ESP32-S2 MBI5135 24-bit Parallel LCD/DMA Driver

| Supported Targets | ESP32-S2 |
| ----------------- | -------- |

A bare-metal-ish ESP-IDF/Arduino driver that streams a complete MBI5135 LED-matrix
frame out of the ESP32-S2 **I2S peripheral in LCD mode**, using **24 bits of parallel
GPIO** and **DMA**. The DMA source buffer can live in internal SRAM or in PSRAM.

The reference hardware is the WeMos **ESP32-S2 Mini** (or equivalent clone), driving a
1/20-scan MBI5135 panel with 16 channels per IC and 5 chained ICs per colour.

---

## 1. Overview

The driver does not bit-bang the panel. Instead it builds a single, long, circular DMA
buffer in memory. Every 3-byte entry in that buffer is one **DCLK cycle** of the 24-bit
parallel bus. The I2S peripheral, configured as an LCD controller, walks the buffer
through DMA and toggles the parallel pins for us. The CPU only has to:

1. Write the per-pixel greyscale bits into the buffer (`mbi_write_frame_rgb888()` or `mbi_set_pixel()`).
2. Flush the CPU cache to PSRAM if the buffer lives there (automatic in `mbi_write_frame_rgb888()`, or call `mbi_cache_writeback()` after `mbi_set_pixel()` / `mbi_clear()`).
3. Periodically call `mbi_check_dma_health(millis())` to detect stalls and optionally auto-restart DMA.
4. Let the DMA engine loop forever.

Because the buffer is circular and the DMA never stops, the panel is refreshed
continuously. There is no per-frame "start transfer" call.

```
 ┌──────────────────────┐      ┌───────────────────────────┐      ┌──────────────────┐
 │  Software framebuffer│      │  MBI DMA buffer           │      │  ESP32-S2 I2S    │
 │  (main.cpp)          │ ───► │  global_buffer_gclk_cdata │ ───► │  LCD mode + DMA  │ ───► 24 parallel GPIOs
 │  RGB[78][78]         │      │  out24v2[~31,500]         │      │  (circular)      │      (DCLK, LAT, GCLK,
 └──────────────────────┘      └───────────────────────────┘      └──────────────────┘       A-E, R/G/B 1-4)
```

---

## 2. Hardware / pin mapping

Pin definitions live in [`app_constants.h`](src/app_constants.h:20). The default mapping
is for the WeMos S2 Mini:

| Function | GPIO | Notes |
| -------- | ---- | ----- |
| `ADDR_A`..`ADDR_E` | 39, 40, 36, 33, 34 | Row / scan-line address |
| `MBI_GCLK` | 38 | Greyscale clock (the panel's OE pin) |
| `MBI_LAT`  | 37 | Data latch |
| `MBI_DCLK` | 35 | Parallel data clock (I2S WS / pixel clock) |
| `R1/G1/B1` | 18, 21, 16 | First quarter of the panel |
| `R2/G2/B2` | 17, 1, 2 | Second quarter |
| `R3/G3/B3` | 4, 3, 5 | Third quarter |
| `R4/G4/B4` | 7, 6, 8 | Fourth quarter |
| `DEBUG_PIN` | 13 | Spare / scope trigger |

Panel geometry is also in [`app_constants.h`](src/app_constants.h:61):

```c
#define PANEL_SCAN_LINES     20   // 1/20 scan
#define PANEL_MBI_LED_CHANS  16   // channels per MBI IC
#define PANEL_MBI_CHAIN_LEN   5   // chained ICs per colour
#define PANEL_PHY_RES_X      78
#define PANEL_PHY_RES_Y      78
```

---

## 3. The 24-bit parallel word

The DMA buffer element is [`out24v2`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp:46),
a 3-byte struct. Its bit layout is deliberately identical to the GPIO order routed by
the I2S data signals (`I2S0O_DATA_OUT0_IDX` upward):

| Byte | Bit 7 | Bit 6 | Bit 5 | Bit 4 | Bit 3 | Bit 2 | Bit 1 | Bit 0 |
| ---- | ----- | ----- | ----- | ----- | ----- | ----- | ----- | ----- |
| `byte0` | `gclk` | `lat` | – | `e` | `d` | `c` | `b` | `a` |
| `byte1` | – | – | `b2` | `g2` | `r2` | `b1` | `g1` | `r1` |
| `byte2` | – | – | `b4` | `g4` | `r4` | `b3` | `g3` | `r3` |

So one 3-byte entry carries, simultaneously:

* the row address (`a`..`e`),
* the latch (`lat`),
* the greyscale clock (`gclk`),
* 12 greyscale data bits (`r1..r4`, `g1..g4`, `b1..b4`).

The I2S peripheral emits one entry per DCLK cycle, so the DCLK frequency is the rate at
which these 3-byte words are consumed.

> The header comment in
> [`esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp:33)
> shows the byte-to-clock mapping: byte 0 of the struct is DCLK 1, byte 1 is DCLK 2,
> byte 2 is DCLK 3, then the pattern repeats.

---

## 4. The MBI DMA buffer

The main buffer is `global_buffer_gclk_cdata`, an array of `out24v2`. It is built once
at start-up and then looped by DMA forever.

### 4.1 Size

From [`esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:101):

```c
BYTES_PER_REPEAT = 3
REPEATS          = 513          // GCLK pulses per row (MBI5153 default)
SEQUENCE_SIZE    = 3 * 513 = 1539
PADDING_SIZE     = 8
REPEAT_COUNT     = 20           // scan lines
TOTAL_SIZE       = (8 + 1539 + 8) * 20 = 31,100 entries
```

Plus `BUFF_BITLEN_VSYNC = 388` entries appended for the VSYNC pulse, giving
**31,488 entries × 3 bytes = 94,464 bytes** (`492 × 192` — aligned to both 3-byte
`out24v2` entries and 32/64-byte PSRAM EDMA block sizes).

The greyscale region is the first

```c
PANEL_SCAN_LINES * PANEL_MBI_LED_CHANS * PANEL_MBI_CHAIN_LEN * 16
= 20 * 16 * 5 * 16 = 25,600 entries (76,800 bytes)
```

and the one-shot configuration buffer is `BUFF_BITLEN_CONFIG = 500` entries (1,500 bytes),
always allocated in internal DMA SRAM.

### 4.2 GCLK / row-address stream (`byte0`)

[`getByteValue()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:116) generates the
`byte0` content on the fly. The buffer is divided into 20 blocks of 1,555 entries. Each
block is:

```
[ 8 padding ][ 513 × (2 low + 1 GCLK-high) ][ 8 padding ]
```

* The row address (`a`..`e`) is the block index (`0..19`) in the low 5 bits.
* The GCLK bit is set on the **third** entry of every 3-entry group, i.e. one GCLK pulse
  every 3 DCLK cycles. This gives the panel time to shift in greyscale data between
  GCLK edges.
* The padding entries keep the row address stable while the panel settles.

### 4.3 Greyscale data (`byte1` / `byte2`)

[`mbi_set_pixel()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:909) writes the
8-bit RGB value (after CIE correction) into the buffer, MSB first, at:

```c
bit_start_pos = (1280 * (y % 20)) + ((x % 16) * 80) + ((x / 16) * 16);
```

* `1280` = 16 channels × 5 chained ICs × 16 bits per row.
* `(x % 16) * 80` selects the channel (80 bits = 5 ICs × 16 bits).
* `(x / 16) * 16` selects the chained IC.
* The 8-bit colour is placed in the top 8 of the 16 greyscale bits; the low bits stay 0
  (14-bit greyscale mode still sends 16 bits, per the MBI5153 datasheet).

The latch is pre-set at start-up in
[`mbi_load_inital_dma_data()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:678):
`lat = 1` on the last bit of the last chained IC (`ic == 4`) for every channel, so each
channel's 80-bit word is latched into the PWM registers.

### 4.4 VSYNC

[`dma_set_vsync()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:879) sets three
consecutive `lat = 1` entries at `TOTAL_SIZE + BUFF_BITLEN_VSYNC/2`. Three LAT pulses in
a row are interpreted by the panel as VSYNC. [`dma_clr_vsync()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:894)
clears them, which effectively freezes the display.

> Because the DMA is asynchronous, changing the VSYNC entries while the engine is
> running can race with the read pointer. The code comments in
> [`dma_set_vsync()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:858) explain
> this hazard.

### 4.5 Configuration / start-up sequence

`global_buffer_configuration` is a separate 500-entry buffer used once at boot by
[`mbi_send_config()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:794). It sends
the MBI5153 reset, pre-active, and configuration-register writes (ghost elimination,
scan-line count, greyscale depth, GCLK multiplier, LED current). See
[`_mbi_load_config_reg1()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:258) and
[`_mbi_load_config_reg2()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:276).

---

## 5. I2S peripheral configuration

All of this happens in
[`i2s_lcd_mode_setup()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:391).

### 5.1 LCD mode

```c
dev->conf2.lcd_en        = 1;   // LCD mode, not normal I2S
dev->sample_rate_conf.tx_bits_mod = 24;  // 24-bit parallel word
dev->conf.tx_dma_equal   = 1;
dev->fifo_conf.tx_fifo_mod = 1;
dev->conf_chan.tx_chan_mod = 0;
```

In LCD mode the I2S **WS** signal becomes the pixel/DCLK clock, and the data is emitted
in parallel on `I2S0O_DATA_OUT0..23`. The GPIO matrix routes those signals to the pins
listed in section 2.

### 5.2 Clock tree and output frequency

The clock registers are set in
[`i2s_lcd_mode_setup()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp):

```c
dev->clkm_conf.clk_sel      = 2;   // PLL_160M = 160 MHz
dev->clkm_conf.clkm_div_a   = 63;  // fractional denominator (shared)
// SRAM build:
dev->clkm_conf.clkm_div_num = 5;
dev->clkm_conf.clkm_div_b   = 45;  // 5 + 45/63 = 40/7 -> 7.000 MHz
// PSRAM build (MBI_OUTPUT_IN_PSRAM=1):
dev->clkm_conf.clkm_div_num = 16;
dev->clkm_conf.clkm_div_b   = 0;   // clean integer divider -> 2.500 MHz
dev->sample_rate_conf.tx_bck_div_num = 2;
```

The clock path is:

```
PLL_160M (160 MHz)
   └─ / (clkm_div_num + clkm_div_b / 63)
        └─ / tx_bck_div_num     (2)
             └─ LCD-mode WS/pixel clock factor (4)
                  = DCLK
```

The driver's own calculation uses `i2s_parallel_get_memory_width(24) == 4`:

```c
effective_mhz = (160.0f / (clkm_div_num + clkm_div_b / 63.0f)) / 4.0f;
```

| Build | `clkm_div_num` | `clkm_div_b` | Effective DCLK |
| ----- | -------------- | ------------ | -------------- |
| Internal SRAM | 5 | 45 | **7.000 MHz** |
| PSRAM (`MBI_OUTPUT_IN_PSRAM=1`) | 16 | 0 | **2.500 MHz** |

Other clean integer PSRAM options noted in the driver: `14` (2.857 MHz), `18` (2.222 MHz),
`20` (2.000 MHz).


### 5.3 DMA

* The buffer is described by a linked list of `lldesc_t` descriptors built by
  [`allocate_dma_descriptors_gb()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp).
* Each descriptor covers at most `DMA_MAX = 4032` bytes (`21 × 192`, aligned to both
  3-byte `out24v2` entries and 32/64-byte PSRAM EDMA block sizes).
* The last descriptor links back to the first (`loop_back = true`), so the transfer is
  circular and never stops.
* `dev->lc_conf` enables data and descriptor burst mode (`ext_mem_bk_size = 1` for 32-byte
  external memory access when `MBI_OUTPUT_IN_PSRAM=1`).
* `dev->int_ena.out_eof = 1` raises an interrupt at the end of the descriptor chain;
  `i2s_dma_isr()` increments `interrupt_count` and sets `dma_buffer_sent`.
* `mbi_check_dma_health(now_ms)` monitors `out_eof` every 1 s, logs register and heap
  diagnostics every 10 s, and (when `MBI_DMA_AUTO_RESTART=1`) calls `mbi_restart_dma()`
  to reset and restart the looping DMA chain if it stalls.

---

## 6. PSRAM cache coherency

When `MBI_OUTPUT_IN_PSRAM` is enabled, the main GCLK/greyscale DMA buffer is allocated
in PSRAM (32-byte aligned via `esp_dma_capable_malloc()` on IDF >= 5.4, `esp_dma_malloc()`
on IDF 5.3, or `heap_caps_aligned_alloc()` on older 5.x). The small one-shot configuration
buffer (1,500 bytes) always stays in internal DMA SRAM.

The CPU writes go through the D-Cache, while the DMA engine reads physical PSRAM directly.
Anything still sitting dirty in cache is invisible to DMA, so the driver funnels all
writebacks through the internal `mbi_sync_cache(addr, size)` helper:

* Aligns `[addr, addr + size)` to 32-byte cache-line boundaries.
* Uses `esp_cache_msync(..., ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA)`
  on ESP-IDF >= 5.3, falling back to `Cache_WriteBack_Addr()` on older IDFs.
* No-op when `MBI_OUTPUT_IN_PSRAM` is disabled / `0`.

`mbi_sync_cache()` is called as contiguous range flushes:

* once after zeroing the buffer at allocation time,
* once after initial GCLK / latch / VSYNC setup (and once per `dma_set_vsync()` / `dma_clr_vsync()` call),
* per scan line for only the dirty contiguous channel range in `mbi_write_frame_rgb888()`
  (which also keeps a per-channel FNV-1a hash in internal SRAM to skip unchanged channels),
* once over the whole 76,800-byte greyscale region in `mbi_cache_writeback()` when using
  `mbi_set_pixel()` or `mbi_clear()`.

---

## 7. Configuration switches

Both switches are independent and are set in [`platformio.ini`](platformio.ini:28):

| Define | Default | Effect |
| ------ | ------- | ------ |
| `MBI_OUTPUT_IN_PSRAM` | `1` (in `platformio.ini`) | Allocate the large GCLK/greyscale DMA buffer in PSRAM (config buffer stays in internal DMA SRAM). Uses `clkm_div_num = 16, div_b = 0` (2.500 MHz). |
| `RGB_FRAMEBUFFER_IN_PSRAM` | unset | Allocate the 78×78×3 software framebuffer in PSRAM at runtime instead of static internal SRAM. This is the *drawing* buffer, not the DMA buffer. |
| `MBI_DMA_AUTO_RESTART` | `1` | Automatically reset and restart the looping DMA transfer when `mbi_check_dma_health()` sees `out_eof` stop advancing. |
| `MBI_DEBUG_LOG` | `0` | Enable verbose per-descriptor / startup step `ESP_LOGD` logs. |

Recommended combination: `MBI_OUTPUT_IN_PSRAM=1`, `RGB_FRAMEBUFFER_IN_PSRAM`
**off** (keep the small drawing buffer in fast internal SRAM so per-channel hashing and
rendering stay fast).

If neither is defined (or `MBI_OUTPUT_IN_PSRAM=0`), everything lives in internal SRAM and
the driver runs at **7.000 MHz** DCLK.

---

## 8. Public API

Declared in [`esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp:143):

| Function | Purpose |
| -------- | ------- |
| `mbi_start()` | One-shot init: I2S setup, buffer allocation (returns error on OOM), initial data, config, start DMA loop + register dump. |
| `mbi_write_frame_rgb888(rgb, w, h, brightness, swap_bg)` | Cache-friendly linear full-frame update from packed RGB888 with per-channel FNV-1a dirty hashing and per-scan-line `mbi_sync_cache()`. |
| `mbi_set_pixel(x, y, r, g, b)` | Write one pixel into the DMA buffer (CIE-corrected, bounds-checked). |
| `mbi_cache_writeback()` | Flush the greyscale region to PSRAM (no-op in SRAM builds). Call once after `mbi_set_pixel()` / `mbi_clear()`. |
| `mbi_clear()` | Zero only the greyscale region (`byte1`/`byte2`) and invalidate channel hashes. |
| `mbi_update()` | Currently a no-op; VSYNC is permanently on. |
| `mbi_check_dma_health(now_ms)` | Periodic `out_eof` stall watcher (1 s check, 10 s health/memory summary) with optional auto-restart. |
| `mbi_restart_dma()` | Flush cache, reset DMA/AHB/TX state with bounded wait, and restart the looping descriptor chain. |
| `dma_set_vsync()` / `dma_clr_vsync()` | Enable / disable the VSYNC pulse (with single contiguous cache sync). |
| `get_interrupt_count()` | Number of DMA EOF interrupts seen (diagnostics). |
| `get_dma_restart_count()` | Number of DMA restarts triggered (diagnostics). |

Typical use (see [`main.cpp`](src/main.cpp)):

```c
ESP_ERROR_CHECK(mbi_start());

// Fast full-frame path (automatically syncs dirty cache ranges):
mbi_write_frame_rgb888(reinterpret_cast<const uint8_t*>(framebuffer),
                       PANEL_PHY_RES_X, PANEL_PHY_RES_Y, 255, false);
mbi_update();
mbi_check_dma_health(millis());

// Or manual per-pixel path:
mbi_clear();
mbi_set_pixel(x, y, r, g, b);
mbi_cache_writeback();   // only matters in PSRAM builds
mbi_update();
```

---

## 9. Building and running

Two PlatformIO environments are provided:

```ini
[env:lolin_s2_mini]        ; official espressif32 platform
[env:lolin_s2_mini_idf555] ; pioarduino fork (ESP-IDF 5.5.x)
```

The source guards ESP-IDF version-specific register fields, so the same tree builds
against both. ESP-IDF **5.1 – 5.x** is required; 6.x is rejected at compile time.

```bash
pio run -e lolin_s2_mini
pio run -e lolin_s2_mini -t upload
pio device monitor --port COMx --dtr 1 --rts 1
```

`--dtr 1 --rts 1` is needed on the S2 Mini because the Arduino USB-CDC object only
transmits once the host asserts the control lines.

---

## 10. Limitations and notes

* **PSRAM throughput** is the hard ceiling. The DMA engine reading PSRAM cannot sustain
  the same DCLK as internal SRAM; the divider is set to a clean integer `16` (2.500 MHz).
  If PSRAM DMA ever stalls under bus contention, `mbi_check_dma_health()` +
  `mbi_restart_dma()` can recover it automatically when `MBI_DMA_AUTO_RESTART=1`.
* **Asynchronous buffer updates.** The DMA loops continuously while the CPU writes new
  pixels. There is no double-buffering or tear-free sync; a frame can be partially
  updated while it is being scanned out. This is acceptable for the demo but is the
  main source of visual tearing.
* **VSYNC races.** Toggling VSYNC while DMA is running can produce a partial pulse; see
  the comment block above [`dma_set_vsync()`](src/esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.cpp:858).
* **GCLK vs greyscale alignment.** The GCLK/row-address stream is 1,555 entries per row
  while the greyscale data is 1,280 entries per row. They share the same DCLK stream but
  are generated independently; the panel relies on LAT and its internal scan counter
  rather than on a one-to-one alignment of the two regions.
* **ESP32-S2 only.** The register map and GPIO signal indices are S2-specific.
