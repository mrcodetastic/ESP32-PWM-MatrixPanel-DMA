/******************************************************************************************
 * @file        esp32s2_i2s_lcd_24bit_parallel_dma.cpp
 * @author      github.com/mrcodetastic
 * @date        2024
 * @brief       ESP32-S2 implementation for a MBI5135 PWM chip based LED Matrix Panel
 ******************************************************************************************/


#include <sdkconfig.h>
#include <esp_idf_version.h>

/* ---------------------------------------------------------------------------
 * Build-time ESP-IDF version guards.
 *
 * This driver pokes I2S/LCD registers directly, so the exact register map in
 * soc/i2s_struct.h matters. The same source tree is built by two PlatformIO
 * environments (see platformio.ini):
 *
 *   [env:lolin_s2_mini]           - official espressif32 platform
 *   [env:lolin_s2_mini_idf555]    - pioarduino fork
 *
 * Every version dependent API / register field below is guarded so an
 * unsupported combination fails loudly at compile time instead of silently
 * producing a broken panel driver.
 * ------------------------------------------------------------------------- */
#if !defined(ESP_IDF_VERSION)
  #error "ESP_IDF_VERSION is undefined - esp_idf_version.h was not included"
#endif

#if (ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0))
  #error "This driver requires ESP-IDF >= 5.1 (arduino-esp32 3.x / pioarduino)"
#endif

#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0))
  #error "ESP-IDF 6.x is not supported by this driver, use an ESP-IDF 5.x build"
#endif

#if !defined (CONFIG_IDF_TARGET_ESP32S2)
  #error "Designed only for ESP32-S2"
#endif

#include "esp32s2_mbi5135_i2s_lcd_24bit_parallel_dma.hpp"

#include <driver/gpio.h>
#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)) && (ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0))
#include <esp_private/periph_ctrl.h>
#else
  #error "esp_private/periph_ctrl.h requires ESP-IDF 5.x"
#endif

#include <soc/gpio_sig_map.h>
#include <soc/i2s_periph.h> //includes struct and reg

#if defined (ARDUINO_ARCH_ESP32)
#include <Arduino.h>
#endif

#include <esp_err.h>
#include <esp_log.h>
#include <esp_system.h> // esp_get_idf_version()
#include <esp_heap_caps.h>
#include <assert.h>

#ifndef MBI_DEBUG_LOG
#define MBI_DEBUG_LOG 0
#endif
#if MBI_DEBUG_LOG
#define MBI_LOGD(tag, ...) ESP_LOGD(tag, __VA_ARGS__)
#else
#define MBI_LOGD(tag, ...) do {} while (0)
#endif

// Get CPU freq function.
#include <soc/rtc.h>
#include <rom/ets_sys.h> // ets delay

// New dma helper tools: esp_dma_malloc() / esp_dma_capable_malloc() (ESP-IDF >= 5.3)
#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0))
#include "esp_dma_utils.h"
#endif

#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0))
#include "esp_cache.h"
#else
#include "rom/cache.h"
#endif

#include "app_constants.h"

// #define MBI_OUTPUT_IN_PSRAM 1  // Using PSRAM for the MBI data DMA output buffer. This is a good idea if you have a lot of RAM usage in your sketch, but output clock frequency (and hence GCLK) needs to be lowered to ~2Mhz or less due to PSRAM throughput limitations. 

  static const char *TAG = "i2s_24bit_lcd";

  #define ESP32_I2S_DEVICE I2S_NUM_0	

  /*************** Fixed Buffer Serial Bit Pulse Length Values ****************/
  // The length in parallel clocks. Actual memory use will be 3 x this.
  // Must keep (TOTAL_SIZE + BUFF_BITLEN_VSYNC) * sizeof(out24v2) a multiple of 32/64 B
  // PSRAM EDMA block sizes (lcm(3, 64) = 192; 31100 + 388 = 31488 -> 94464 B = 492 * 192).
  #define BUFF_BITLEN_VSYNC            388    // Half rate data bit length + some clocks for vsync
  #define BUFF_BITLEN_CONFIG           (500)  // Config stuff
  #define MBI_PSRAM_DMA_ALIGN          32     // Matches ext_mem_bk_size = 1 (32-byte external memory access)

  // Set to 1 to automatically reset/restart DMA when out_eof stops advancing.
  #ifndef MBI_DMA_AUTO_RESTART
  #define MBI_DMA_AUTO_RESTART         1
  #endif

  /******** GCLK Calculation Bit Pulse Length and Data - ChatGPT generated **********/
  /* LLM Prompt

  Task Description:
  The goal is to generate and print a series of byte sequences based on the following specifications:

  Each sequence consists of 512 repeats of three bytes.
  In each repeat, the first two bytes are the same and the third byte has its Most Significant Bit (MSB) set to 1.
  Repeat the sequence generation 20 times, embedding the current repeat count (from 0 to 19) in the least significant bits (LSBs) of each byte in the sequence.
  Add 20 zero bytes before and after each sequence, with also has the repeat value in the LSBs.
  Instead of pre-allocating memory for the entire sequence, the byte value at a given position should be calculated on the fly.
  */

  const int BYTES_PER_REPEAT  = 3; // gclk pulse on 3rd byte, gives us enough time to send frame data then.
  const int REPEATS           = 513; // 513 gclks per the documentation
  const int SEQUENCE_SIZE     = BYTES_PER_REPEAT * REPEATS;
  const int REPEAT_COUNT      = 20; // 20 rows
  const int PADDING_SIZE      = 8; // some delay between row changes?
  const int TOTAL_SIZE        = (PADDING_SIZE + SEQUENCE_SIZE + PADDING_SIZE) * REPEAT_COUNT;

  // Number of DMA entries that hold the per-pixel greyscale data
  // (scan lines * channels per chip * chained ICs * 16 bits).
  // Used to flush the whole greyscale region to PSRAM in one Cache_WriteBack_Addr() call.
  #define MBI_GRAYSCALE_ENTRIES (PANEL_SCAN_LINES * PANEL_MBI_LED_CHANS * PANEL_MBI_CHAIN_LEN * 16)


  // Generate MBI5153 GCLK DATA for Byte 0 of parallel output.
  // Function to calculate the value of a byte at a specific position
  uint8_t getByteValue(int position) {
      int sequenceIndex = position / (PADDING_SIZE + SEQUENCE_SIZE + PADDING_SIZE);
      int offset = position % (PADDING_SIZE + SEQUENCE_SIZE + PADDING_SIZE);

      // Calculate position within the sequence
      int sequencePosition = offset - PADDING_SIZE;
      int byteIndex = sequencePosition % BYTES_PER_REPEAT;

      uint8_t repeatValue = sequenceIndex & 0x1F;  // Repeat value embedded in the LSBs

      // Handle padding
      if (offset < PADDING_SIZE || offset >= PADDING_SIZE + SEQUENCE_SIZE) {
          return repeatValue;
      }    

      // Calculate the byte value based on its position in the repeat
      if (byteIndex == 2) {
          return 0x80 | repeatValue;  // Third byte with MSB set
      } else {
          return repeatValue;  // First and second bytes
      }
  }

  /*
  // Function to print the sequence in binary format for verification
  void printSequence() {
      for (int i = 0; i < TOTAL_SIZE; ++i) {
          std::cout << std::bitset<8>(getByteValue(i)) << " ";
          if ((i + 1) % 8 == 0) std::cout << std::endl;
      }
  }

  int main() {
      // Print the final sequence
      printSequence();

      return 0;
  }

  */


  // CIE - Lookup table for converting between perceived LED brightness and PWM
  // https://gist.github.com/mathiasvr/19ce1d7b6caeab230934080ae1f1380e
  const uint16_t CIE[256] = {
      0,    0,    0,    0,    0,    1,    1,    1,    1,    1,    1,    1,    1,    1,    2,    2,
      2,    2,    2,    2,    2,    2,    2,    3,    3,    3,    3,    3,    3,    3,    3,    4,
      4,    4,    4,    4,    4,    5,    5,    5,    5,    5,    6,    6,    6,    6,    6,    7,
      7,    7,    7,    8,    8,    8,    8,    9,    9,    9,   10,   10,   10,   10,   11,   11,
    11,   12,   12,   12,   13,   13,   13,   14,   14,   15,   15,   15,   16,   16,   17,   17,
    17,   18,   18,   19,   19,   20,   20,   21,   21,   22,   22,   23,   23,   24,   24,   25,
    25,   26,   26,   27,   28,   28,   29,   29,   30,   31,   31,   32,   32,   33,   34,   34,
    35,   36,   37,   37,   38,   39,   39,   40,   41,   42,   43,   43,   44,   45,   46,   47,
    47,   48,   49,   50,   51,   52,   53,   54,   54,   55,   56,   57,   58,   59,   60,   61,
    62,   63,   64,   65,   66,   67,   68,   70,   71,   72,   73,   74,   75,   76,   77,   79,
    80,   81,   82,   83,   85,   86,   87,   88,   90,   91,   92,   94,   95,   96,   98,   99,
    100,  102,  103,  105,  106,  108,  109,  110,  112,  113,  115,  116,  118,  120,  121,  123,
    124,  126,  128,  129,  131,  132,  134,  136,  138,  139,  141,  143,  145,  146,  148,  150,
    152,  154,  155,  157,  159,  161,  163,  165,  167,  169,  171,  173,  175,  177,  179,  181,
    183,  185,  187,  189,  191,  193,  196,  198,  200,  202,  204,  207,  209,  211,  214,  216,
    218,  220,  223,  225,  228,  230,  232,  235,  237,  240,  242,  245,  247,  250,  252,  255,
  };


  /******************* Externs  ******************/
  DMA_DATA_TYPE *global_buffer_gclk_cdata   = NULL; // data for gclk + new payload of MBI serial colour data + vsync
  DMA_DATA_TYPE *global_buffer_configuration      = NULL; // for sending any other data

  lldesc_t *dma_ll_gclk_cdata = NULL;
  lldesc_t *dma_ll_configuration = NULL;

  /******************* ******  *******************/
  volatile bool dma_buffer_sent = false;
  static volatile int      interrupt_count = 0;
  static volatile uint32_t dma_restart_count = 0;
  static bool              s_dma_health_init = false;
  static uint32_t          s_last_check_ms = 0;
  static uint32_t          s_last_print_ms = 0;
  static int               s_last_check_eof = 0;
  static int               s_last_print_eof = 0;
  // Per-channel FNV-1a hashes of the last frame written by mbi_write_frame_rgb888()
  // (20 * 16 * 4 = 1280 B internal SRAM). Skips PSRAM RMW + msync for unchanged channels.
  static uint32_t          s_chan_hash[PANEL_SCAN_LINES][PANEL_MBI_LED_CHANS] = {};
  static bool              s_chan_hash_valid = false;
  static uint32_t          s_chan_state_tag = 0;


    static void IRAM_ATTR i2s_dma_isr(void* arg) {

      interrupt_count = interrupt_count + 1;

      // Clear flag so we can get retriggered
      SET_PERI_REG_BITS(I2S_INT_CLR_REG(I2S_NUM_0), I2S_OUT_EOF_INT_CLR_V,  1, I2S_OUT_EOF_INT_CLR_S);                      
      SET_PERI_REG_BITS(I2S_INT_CLR_REG(I2S_NUM_0), I2S_OUT_DONE_INT_CLR_V, 1, I2S_OUT_DONE_INT_CLR_S);                
      
      // at this point, the previously active buffer is free, go ahead and write to it
      dma_buffer_sent = true;

    }

    int get_interrupt_count(){
      return interrupt_count;
    }

    uint32_t get_dma_restart_count(){
      return dma_restart_count;
    }

    /*************************************************************************************/
    i2s_dev_t* getDev()
    {
        return &I2S0;
    }

    // Flush CPU D-Cache lines covering [addr, addr + size) to PSRAM.
    static inline void mbi_sync_cache(const void* addr, size_t size)
    {
#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM
        if (!addr || size == 0) return;
        constexpr uintptr_t kCacheLine = 32u;
        const uintptr_t start = reinterpret_cast<uintptr_t>(addr) & ~(kCacheLine - 1u);
        const uintptr_t end =
            (reinterpret_cast<uintptr_t>(addr) + size + (kCacheLine - 1u)) & ~(kCacheLine - 1u);
        const size_t alignedSize = static_cast<size_t>(end - start);
  #if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0))
        esp_cache_msync(reinterpret_cast<void*>(start), alignedSize,
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
  #else
        Cache_WriteBack_Addr(static_cast<uint32_t>(start), static_cast<uint32_t>(alignedSize));
  #endif
#else
        (void)addr;
        (void)size;
#endif
    }

    void _mbl_set_latch_for_config_buff(int latch_length, int &start_pos, bool stay_low = false) {

        for (int i = latch_length; i > 0; i--) {
          global_buffer_configuration[start_pos++].lat = (stay_low) ? 0:1;
        }
    }

    /* Need to set config for all MBI input on the panel at once as they all share the same latch pin */
    void _mbi_set_config_dma(int &dma_output_pos, uint16_t config_reg, bool latch, bool reg2) {

      MBI_LOGD(TAG, "_mbi_set_config_dma()");

      // Number of DCLK Rising Edge when LE is asserted
      // Write Configuration 1 = 4
      // Write Configuration 2 = 8
      int latch_trigger_point = (reg2) ? 8 : 4;

      for (int bit = 15; bit >= 0; bit--) {
        int bitval = ((config_reg >> bit) & 1);

          if (bitval) {
            // All PWM chips across all colour channels get the same config for now.
            global_buffer_configuration[dma_output_pos].b1 = global_buffer_configuration[dma_output_pos].b2 = global_buffer_configuration[dma_output_pos].b3 = global_buffer_configuration[dma_output_pos].b4 = 1;
            global_buffer_configuration[dma_output_pos].r1 = global_buffer_configuration[dma_output_pos].r2 = global_buffer_configuration[dma_output_pos].r3 = global_buffer_configuration[dma_output_pos].r4 = 1;
            global_buffer_configuration[dma_output_pos].g1 = global_buffer_configuration[dma_output_pos].g2 = global_buffer_configuration[dma_output_pos].g3 = global_buffer_configuration[dma_output_pos].g4 = 1;

          }

          if ((bit < latch_trigger_point) && (latch == true)) {  // for reg1, data latch on the last 4 bits when latch is true (on last send)
            global_buffer_configuration[dma_output_pos].lat = 1;
          }
          dma_output_pos++; // increment

      }  // iterate through bits
    }  // mbi_send_config_dma

    void _mbi_load_config_reg1(int &buff_start_pos) {

      int ghost_elimination   = 0b11;
      int line_num            = 20 - 1;
      int gray_scale          = 0; // 14 bit
      int gclk_multiplier     = 0; // multiplier off
      int current             = 15;  // 0-63 is the range. 15 is good.

      // Documentation says set bits E and F of Config1 Reg to 1
      uint16_t config_reg1_val = 0; 
      config_reg1_val = (config_reg1_val | (ghost_elimination << 14) | (line_num << 8) | (gray_scale << 7) | (gclk_multiplier << 6) | (current));

      for (int i = 0; i < PANEL_MBI_CHAIN_LEN; i++) {
        _mbi_set_config_dma(buff_start_pos, config_reg1_val, (i == (PANEL_MBI_CHAIN_LEN - 1)), false);  // on last mbi chip, latch
      }

    }  // mbi_send_config_reg1_dma

    void _mbi_load_config_reg2(int &buff_start_pos) {

      // F E D C B A 9 8 7 6 5 4 3 2 1 0
      // uint16_t config_reg2_val = 0b0001000000010000; // default value apparently      
      uint16_t config_reg2_val = 0b1001000000011110;  // removes ghosting except for red

      for (int i = 0; i < PANEL_MBI_CHAIN_LEN; i++) {
        _mbi_set_config_dma(buff_start_pos, config_reg2_val, (i == (PANEL_MBI_CHAIN_LEN - 1)), true);  // on last mbi chip, latch
      }
    }  // mbi_send_config_reg2_dma

    // Static
    inline void _gpio_pin_init(int pin)
    {
      if (pin >= 0)
      {
        gpio_pad_select_gpio(pin);
        gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
        gpio_set_drive_capability((gpio_num_t)pin, (gpio_drive_cap_t)3);      // esp32s3 as well?
      }
    }

    // esp32 s2 only
    inline int i2s_parallel_get_memory_width(int width) {
      switch(width) {
      case 8:
        return 1;
      case 16:
        return 2;
      case 24:
        return 4;
      default:
        return -ESP_ERR_INVALID_ARG;
      }
    }


  /* @brief Split the payload up and link to from x DMA descriptors. Number of descriptors needs to have been calculated correctly by ll_desc_get_required_num
    *
    * @param uint32_t count   : Number of DMA descriptors required
    * @param size_t   payload : Total size in (bytes) of payload to be linked to.
    * @param void *buffer     : Pointer to the first address of contigurious chunk of payload data.
    * @param bool loop_back   : Loop output endlessly by linking last DMA descriptor to first.
    * 
    * @return Pointer to lldesc_t malloc of size: count * sizeof(lldesc_t)
    */
    static lldesc_t * allocate_dma_descriptors_gb(uint32_t count, size_t payload_size, void *buffer, bool loop_back = true)
    {
        lldesc_t *dma = (lldesc_t *)heap_caps_malloc(count * sizeof(lldesc_t), MALLOC_CAP_DMA);
        if (dma == NULL) {
            ESP_LOGE("allocate_dma_descriptors()", "Could not allocate lldesc_t memory.");            
            return dma;
        }

        int n = 0;
        while (n < count) 
        {

            int dmachunklen = payload_size;
            if (dmachunklen > DMA_MAX) {
                dmachunklen = DMA_MAX;
            }

            dma[n].size = dmachunklen;
            dma[n].length = dmachunklen;

            dma[n].sosf = 0;
            dma[n].eof = 0;
            dma[n].owner = 1;     // 1 = dma   

            //dma[n].buf = (buffer);
            dma[n].buf = (uint8_t*)(buffer);

            MBI_LOGD(TAG, "Linking to payload buff at memory location 0x%08X.", (unsigned)(uintptr_t)dma[n].buf);

            payload_size -= dmachunklen;        
            //buffer += dmachunklen;  
            buffer = (uint8_t*)buffer + dmachunklen;  

            if ( n == (count-1) ) { // last element

              if (loop_back) {
                dma[n].empty = (uintptr_t)&dma[0];
                dma[n].eof = 1; // generate eof interrupt for the hell of it
                MBI_LOGD(TAG, "Linking lldesc_t pos %d back to pos 0", n);
              }
              else
              {
                dma[n].empty = 0; // null
                MBI_LOGD(TAG, "Terminating DMA descriptor linked list (EOF) at pos %d.", n);
              }

            } else {
              dma[n].empty = (uintptr_t)&dma[(n  + 1) % count];
              MBI_LOGD(TAG, "Linking lldesc_t pos %d to pos %d at memory location %08x.", n, (n+1), (unsigned)(uintptr_t)&dma[(n + 1) % count]);
            }
              MBI_LOGD(TAG, "Chunk len %d.", dmachunklen);


          n++;


        }

        return dma;
    }

    static int ll_desc_get_required_num(uint32_t bytes_len)
    {
        int ll_desc_required = (bytes_len + DMA_MAX - 1) / DMA_MAX;
        MBI_LOGD(TAG, "Need %d dma lldesc's", ll_desc_required);

        return ll_desc_required;
    }

    esp_err_t i2s_lcd_mode_setup() // The big one that gets everything setup.
    {
      esp_err_t ret = ESP_OK;

        // START: CONFIGURATION
        config_t _cfg;


        _cfg.bus_freq = 6*1000*1000; // Do not go above 6Mhz
        _cfg.parallel_width = 24;

        _cfg.pin_wr      = MBI_DCLK_PIN; // lcd clock
        _cfg.invert_pclk = false;

        // Ensure this order matches that of the struct from lsb to msb.

        _cfg.pin_d0  = ADDR_A_PIN; 
        _cfg.pin_d1  = ADDR_B_PIN; 
        _cfg.pin_d2  = ADDR_C_PIN; 
        _cfg.pin_d3  = ADDR_D_PIN; 
        _cfg.pin_d4  = ADDR_E_PIN; 
        _cfg.pin_d5  = -1; 
        _cfg.pin_d6  = MBI_LAT_PIN;
        _cfg.pin_d7  = MBI_GCLK_PIN;
        _cfg.pin_d8  = MBI_R1_PIN;  // start of second byte
        _cfg.pin_d9  = MBI_G1_PIN;
        _cfg.pin_d10 = MBI_B1_PIN;
        _cfg.pin_d11 = MBI_R2_PIN;
        _cfg.pin_d12 = MBI_G2_PIN;  
        _cfg.pin_d13 = MBI_B2_PIN; 
        _cfg.pin_d14 = -1;  
        _cfg.pin_d15 = -1; // end of byte 2
        _cfg.pin_d16 = MBI_R3_PIN; // start of third byte
        _cfg.pin_d17 = MBI_G3_PIN;
        _cfg.pin_d18 = MBI_B3_PIN;
        _cfg.pin_d19 = MBI_R4_PIN;
        _cfg.pin_d20 = MBI_G4_PIN;      
        _cfg.pin_d21 = MBI_B4_PIN;        
        _cfg.pin_d22 = -1;          
        _cfg.pin_d23 = DEBUG_PIN;  // end of third byte

        // END CONFIGURATION
              
        auto dev = getDev();
        volatile int iomux_signal_base;
        volatile int iomux_clock;
        int irq_source;

        periph_module_reset(PERIPH_I2S0_MODULE);
        periph_module_enable(PERIPH_I2S0_MODULE);

        iomux_clock = I2S0O_WS_OUT_IDX;
        irq_source = ETS_I2S0_INTR_SOURCE;

        if ( _cfg.parallel_width == 24)
        {
          ESP_LOGI(TAG, "Configuring signal base for 24bit");
          iomux_signal_base = I2S0O_DATA_OUT0_IDX;

        } else {

          ESP_LOGI(TAG, "Configuring signal base for 16bit");
          iomux_signal_base = I2S0O_DATA_OUT8_IDX;
        }

        // Setup GPIOs
        int bus_width = _cfg.parallel_width;

        // Clock output GPIO setup
        _gpio_pin_init(_cfg.pin_wr); // clock

        // Data output GPIO setup
        int8_t* pins = _cfg.pin_data;  

        for(int i = 0; i < bus_width; i++)  {
        _gpio_pin_init(pins[i]);
        }

        // Route clock signal to clock pin (can route to two pins if we want)
        gpio_matrix_out(_cfg.pin_wr, iomux_clock, _cfg.invert_pclk, 0); // inverst clock if required

        // Route data pins
        for (size_t i = 0; i < bus_width; i++) {
          if (pins[i] >= 0) {
            gpio_matrix_out(pins[i], iomux_signal_base + i, false, false);
          }
        }

        ////////////////////////////// Clock configuration //////////////////////////////
        // Code borrowed from: https://github.com/espressif/esp-iot-solution/blob/master/components/bus/i2s_lcd_esp32s2_driver.c
        //unsigned int _div_num = (unsigned int) (160000000L / _cfg.bus_freq / i2s_parallel_get_memory_width(ESP32_I2S_DEVICE, bus_width));       

        // Configure the clock
        dev->clkm_conf.val = 0;
        
#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM
        // 2.500 MHz clean integer target: 160 MHz / (16 + 0/63) / 4 = 2.500 MHz
        // Alternatives:
        //   div_num = 14, div_b = 0  -> 2.857 MHz (integer)
        //   div_num = 18, div_b = 0  -> 2.222 MHz (integer)
        //   div_num = 20, div_b = 0  -> 2.000 MHz (integer)
        dev->clkm_conf.clkm_div_num = 16;
        dev->clkm_conf.clkm_div_b = 0;
#else
        // 7Mhz Target
        dev->clkm_conf.clkm_div_num = 5;  
        dev->clkm_conf.clkm_div_b = 45; 
#endif        
        
        dev->clkm_conf.clkm_div_a = 63;   // Fractional denominator (shared)
        
        MBI_LOGD(TAG, "I2S clock divider (clkm_div_num) is: %d", (dev->clkm_conf.clkm_div_num));

        {
          const float div_total = dev->clkm_conf.clkm_div_num +
                                  (static_cast<float>(dev->clkm_conf.clkm_div_b) /
                                   static_cast<float>(dev->clkm_conf.clkm_div_a));
          const float effective_mhz =
              (160.0f / div_total) / static_cast<float>(i2s_parallel_get_memory_width(24));
          ESP_LOGI(TAG, "I2S effective output frequency: %.3f MHz (div=%u+%u/%u)",
                   effective_mhz,
                   static_cast<unsigned>(dev->clkm_conf.clkm_div_num),
                   static_cast<unsigned>(dev->clkm_conf.clkm_div_b),
                   static_cast<unsigned>(dev->clkm_conf.clkm_div_a));
        }

        dev->clkm_conf.clk_sel = 2; // 160Mhz clock source
        dev->clkm_conf.clk_en = 1;

        // Configure sampling rate
        //dev->sample_rate_conf.tx_bck_div_num = 40000000 / 2000000; // Fws = Fbck / 2

        /* ESP32-S2 TRM IS CLEAR: Note that I2S_TX_BCK_DIV_NUM[5:0] must not be configured as 1.*/
        dev->sample_rate_conf.tx_bck_div_num = 2; 

        dev->sample_rate_conf.tx_bits_mod = _cfg.parallel_width;

        dev->timing.val = 0;

        dev->int_ena.val = 0;
        dev->int_clr.val = ~0;

        dev->conf2.val = 0;
        dev->conf2.lcd_en = 1;

        // Configuration data format
        dev->conf.val = 0;
      // dev->conf.tx_right_first = 1; // doesn't change anything if 0
      // dev->conf.tx_msb_right = 1;   // doesn't change anything if 0
        dev->conf.tx_dma_equal = 1;

#if (ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0))
        // Removed from i2s_dev_t in ESP-IDF 5.5 - only write it on older IDFs
        dev->conf1.tx_pcm_bypass = 1;
#endif
        dev->conf1.tx_stop_en = 1;

        dev->fifo_conf.val = 0;
        dev->fifo_conf.tx_data_num = 32;
        dev->fifo_conf.dscr_en = 1;    

        // Not requried for S2?
        dev->fifo_conf.tx_fifo_mod_force_en = 1;       
        dev->fifo_conf.tx_fifo_mod = 1;   // frequenc
        dev->conf_chan.tx_chan_mod = 0;//remove


#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM
        // External (PSRAM) DMA block size: 0 = 16 B, 1 = 32 B, 2 = 64 B.
        // Match dma_alignment_bytes = 32 in i2s_dma_buff_allocate().
        dev->lc_conf.ext_mem_bk_size = 1; // 32 byte external memory access
#else
        dev->lc_conf.ext_mem_bk_size = 0;
#endif
#if (ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0))
        // Removed from i2s_dev_t in ESP-IDF 5.5 - only write it on older IDFs
        dev->fifo_conf.tx_24msb_en = 0;
#endif

        dev->int_ena.out_eof  = 1;

        // Setup I2S Interrupt
        //SET_PERI_REG_BITS(I2S_INT_ENA_REG(I2S_NUM_0), I2S_OUT_EOF_INT_ENA_V, 1, I2S_OUT_EOF_INT_ENA_S);

        // Allocate a level 1 intterupt: lowest priority, as ISR isn't urgent and may take a long time to complete
        ret = esp_intr_alloc(irq_source, (int)(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL1), i2s_dma_isr, NULL, NULL);
      
        return ret;
      }

    esp_err_t i2s_dma_buff_allocate()
    {

        // Allocate the buffer for new greyscale data, at the same time as sending out gclks,
        // and finishing off with a vsync.
        {
          size_t alloc_size_bytes  = (TOTAL_SIZE+BUFF_BITLEN_VSYNC) * sizeof(DMA_DATA_TYPE); // Up to 44,000  pulses of 24 bits in parallel.
          size_t actual_size = 0;

#if defined(MBI_OUTPUT_IN_PSRAM) && MBI_OUTPUT_IN_PSRAM
  #if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0))
          ESP_LOGI(TAG, "Allocating PSRAM DMA memory for global_buffer_gclk_cdata.");
          esp_dma_mem_info_t dma_mem_info = {};
          dma_mem_info.extra_heap_caps     = MALLOC_CAP_SPIRAM;
          dma_mem_info.dma_alignment_bytes = MBI_PSRAM_DMA_ALIGN;
          esp_err_t err = esp_dma_capable_malloc(alloc_size_bytes, &dma_mem_info, (void **) &global_buffer_gclk_cdata, &actual_size);
          if (err != ESP_OK || !global_buffer_gclk_cdata) {
              ESP_LOGE(TAG, "esp_dma_capable_malloc failed for global_buffer_gclk_cdata: %d", (int)err);
              return err == ESP_OK ? ESP_ERR_NO_MEM : err;
          }
  #elif (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0))
          ESP_LOGI(TAG, "Allocating PSRAM DMA memory for global_buffer_gclk_cdata (esp_dma_malloc).");
          esp_err_t err = esp_dma_malloc(alloc_size_bytes, ESP_DMA_MALLOC_FLAG_PSRAM, (void **) &global_buffer_gclk_cdata, &actual_size);
          if (err != ESP_OK || !global_buffer_gclk_cdata) {
              ESP_LOGE(TAG, "esp_dma_malloc failed for global_buffer_gclk_cdata: %d", (int)err);
              return err == ESP_OK ? ESP_ERR_NO_MEM : err;
          }
  #else
          ESP_LOGI(TAG, "Allocating PSRAM DMA memory for global_buffer_gclk_cdata (heap_caps fallback).");
          actual_size = (alloc_size_bytes + MBI_PSRAM_DMA_ALIGN - 1u) & ~(static_cast<size_t>(MBI_PSRAM_DMA_ALIGN) - 1u);
          global_buffer_gclk_cdata = static_cast<DMA_DATA_TYPE *>(heap_caps_aligned_alloc(MBI_PSRAM_DMA_ALIGN, actual_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA));
          if (!global_buffer_gclk_cdata) {
              ESP_LOGE(TAG, "heap_caps_aligned_alloc failed for global_buffer_gclk_cdata");
              return ESP_ERR_NO_MEM;
          }
  #endif
#else
          ESP_LOGI(TAG, "Allocating SRAM DMA memory for global_buffer_gclk_cdata.");
          global_buffer_gclk_cdata = static_cast<DMA_DATA_TYPE *>(heap_caps_malloc(alloc_size_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
          if (!global_buffer_gclk_cdata) {
              ESP_LOGE(TAG, "global_buffer_gclk_cdata malloc failed.");
              return ESP_ERR_NO_MEM;
          }

          actual_size = alloc_size_bytes;
#endif

          size_t alignment_offset = actual_size - alloc_size_bytes;

          ESP_LOGI(TAG, "Actual size is: %u bytes (alignment offset: %u)", (unsigned) actual_size, (unsigned) alignment_offset);

          // Zero out full aligned allocation
          memset(global_buffer_gclk_cdata, 0, actual_size);

          mbi_sync_cache(global_buffer_gclk_cdata, actual_size);

          // dma ll desc
          int dma_node_cnt = ll_desc_get_required_num(alloc_size_bytes); 
          dma_ll_gclk_cdata =  allocate_dma_descriptors_gb(dma_node_cnt, alloc_size_bytes, global_buffer_gclk_cdata, true);

        } // end gclk buffer allocation


        // Always keep the small one-shot configuration buffer (1500 bytes) in internal DMA SRAM.
        {
          size_t alloc_size_bytes  = BUFF_BITLEN_CONFIG * sizeof(DMA_DATA_TYPE); 
          size_t actual_size = alloc_size_bytes;

          ESP_LOGI(TAG, "Allocating internal SRAM DMA memory for global_buffer_configuration.");
          global_buffer_configuration = static_cast<DMA_DATA_TYPE *>(heap_caps_malloc(alloc_size_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
          if (!global_buffer_configuration) {
              ESP_LOGE(TAG, "global_buffer_configuration malloc failed.");
              return ESP_ERR_NO_MEM;
          }

          size_t alignment_offset = actual_size - alloc_size_bytes;

          ESP_LOGI(TAG, "Actual size is: %u bytes (alignment offset: %u)", (unsigned) actual_size, (unsigned) alignment_offset);

          // Zero out full allocation
          memset(global_buffer_configuration, 0, actual_size);

          // dma ll desc
          int dma_node_cnt = ll_desc_get_required_num(alloc_size_bytes); // Number of DMA nodes  xxxxx / 4092
          dma_ll_configuration =  allocate_dma_descriptors_gb(dma_node_cnt, alloc_size_bytes, global_buffer_configuration, false); //,false);     

        }       

        return ESP_OK;

    } // dma_allocate

    esp_err_t mbi_load_inital_dma_data() {

      { // block 0 vsync

          /*
          // Populate with vsync data 
          int start_pos = TOTAL_SIZE+(BUFF_BITLEN_VSYNC/2);
          int latch_length = 3; 
          for (int i = latch_length; i > 0; i--) {        
            global_buffer_gclk_cdata[start_pos++].lat = 1;                      
          }
          */
         dma_set_vsync();

      }

      { // block 1 gclk (no latches yet)

              // Part 1 - Load the GCLK data 
              // NOTE: As we use a bit in byte0 for the LATCH as well, we need to ensure this is written after this is loaded.
              //int bitlen = sizeof(dma_gclk_addr_full_clk_rate);
              int bitlen = TOTAL_SIZE;
              for (int i = 0; i < bitlen; i++) {
                    // Load it twice
                    global_buffer_gclk_cdata[i].byte0         = getByteValue(i);
              }

              // Part 2, the greyscale data latches in the right spot. Assume greyscale data will start from postion 0 in this buffer.
              int counter = 0;
              for (int row = 0; row < PANEL_SCAN_LINES; row++) { // rows
                for (int chan = 0; chan < PANEL_MBI_LED_CHANS; chan++) { // channels per chip
                  for (int ic = 0; ic < PANEL_MBI_CHAIN_LEN; ic++) {  // number of chained ICs

                   global_buffer_gclk_cdata[counter].lat = 0;

                    // data latch on the last bit, when sending the last byte set latch=1
                    int latch = 0;
                    if (ic == 4) {
                      latch = 1;
                    }  // latch on last channel / ic

                    int bit_offset = 16;
                    while (bit_offset > 0)  // shift out MSB first per the documentation.
                    {
                      bit_offset--;  // start from 15

                      if (latch == 1 && bit_offset == 0) {
                        global_buffer_gclk_cdata[counter].lat = 1;
                      }
                      counter++;
                    }
                  }
                }
              } // end latch config for greyscale data
              // Single contiguous writeback for the entire GCLK + VSYNC DMA buffer.
              mbi_sync_cache(global_buffer_gclk_cdata,
                             (TOTAL_SIZE + BUFF_BITLEN_VSYNC) * sizeof(DMA_DATA_TYPE));
        } //end block 1

        // Load configuration / Start-up Data
        {
              int start_pos = 10;
              MBI_LOGD(TAG, "0. Start Pos is: %d.", start_pos);

              // Send Reset - 10 clocks of dclock rising edge
              _mbl_set_latch_for_config_buff(10, start_pos);
              MBI_LOGD(TAG, "1. Start Pos is: %d.", start_pos);

              // Stay low for a bit
              _mbl_set_latch_for_config_buff(2, start_pos, true); // stay low
              MBI_LOGD(TAG, "2. Start Pos is: %d.", start_pos);

              // Send preactive - 14 clocks of dclock rising edge
              _mbl_set_latch_for_config_buff(14, start_pos); // stay low
              MBI_LOGD(TAG, "3. Start Pos is: %d.", start_pos);

              // Stay low for a bit
              _mbl_set_latch_for_config_buff(6, start_pos, true); // stay low
              MBI_LOGD(TAG, "4. Start Pos is: %d.", start_pos);

              start_pos += 16; // add a bit of space

              _mbi_load_config_reg1(start_pos);
              MBI_LOGD(TAG, "5. Start Pos is: %d.", start_pos);

              // Stay low for a bit
              _mbl_set_latch_for_config_buff(2, start_pos, true); // stay low
              MBI_LOGD(TAG, "5a. Start Pos is: %d.", start_pos);

              _mbl_set_latch_for_config_buff(10, start_pos); // reset
              MBI_LOGD(TAG, "6. Start Pos is: %d.", start_pos);                                    

              // 
              //     // Send preactive - 14 clocks of dclock rising edge
              //     _mbl_set_latch_for_config_buff(14, start_pos); // stay low
              //     ESP_LOGI(TAG, "6. Start Pos is: %d.", start_pos);                          

              //     // Stay low for a bit
              //     _mbl_set_latch_for_config_buff(2, start_pos, true); // stay low
              //     ESP_LOGI(TAG, "7. Start Pos is: %d.", start_pos);                          

              //     _mbi_load_config_reg1(start_pos);
              //     ESP_LOGI(TAG, "8. Start Pos is: %d.", start_pos);                          
              // 
        } // start-up


      // Load just GCLK data
      return ESP_OK;
    }    

    esp_err_t mbi_send_config()
    {
      auto dev = getDev();

      // Configure DMA burst mode (preserve ext_mem_bk_size set in i2s_lcd_mode_setup)
      dev->lc_conf.out_data_burst_en = 1;
      dev->lc_conf.outdscr_burst_en = 1;
     

      while (!dev->state.tx_idle);
      dev->conf.tx_start = 0;
      dev->conf.tx_reset = 1;
      dev->conf.tx_reset = 0;
      dev->conf.tx_fifo_reset = 1;
      dev->conf.tx_fifo_reset = 0;

      // ensure to link to the dma_ll var!!
      dev->out_link.addr = ((uint32_t)&dma_ll_configuration[0]) & 0xfffff;
      dev->out_link.start = 1;
      ets_delay_us(1);
      dev->conf.tx_start = 1;

      return ESP_OK;

    } // end 

    esp_err_t mbi_start_output_loop()
    {
      auto dev = getDev();

      // Configure DMA burst mode (preserve ext_mem_bk_size set in i2s_lcd_mode_setup)
      dev->lc_conf.out_data_burst_en = 1;
      dev->lc_conf.outdscr_burst_en = 1;      

      while (!dev->state.tx_idle);
      dev->conf.tx_start = 0;
      dev->conf.tx_reset = 1;
      dev->conf.tx_reset = 0;
      dev->conf.tx_fifo_reset = 1;
      dev->conf.tx_fifo_reset = 0;

      // ensure to link to the dma_ll var!!
      dev->out_link.addr = ((uint32_t)&dma_ll_gclk_cdata[0]) & 0xfffff;
      dev->out_link.start = 1;
      ets_delay_us(1);
      dev->conf.tx_start = 1;

      s_dma_health_init = false;
      ets_delay_us(200);
      ESP_LOGI(TAG, "DMA diag: gclk_buf=%p cfg_buf=%p ll_gclk=%p ll_cfg=%p eof_cnt=%d",
               static_cast<void*>(global_buffer_gclk_cdata),
               static_cast<void*>(global_buffer_configuration),
               static_cast<void*>(dma_ll_gclk_cdata),
               static_cast<void*>(dma_ll_configuration),
               get_interrupt_count());
      ESP_LOGI(TAG, "DMA regs: clkm=0x%08lx lc_conf=0x%08lx state=0x%08lx lc_state0=0x%08lx int_raw=0x%08lx",
               static_cast<unsigned long>(dev->clkm_conf.val),
               static_cast<unsigned long>(dev->lc_conf.val),
               static_cast<unsigned long>(dev->state.val),
               static_cast<unsigned long>(dev->lc_state0.val),
               static_cast<unsigned long>(dev->int_raw.val));

      return ESP_OK;

    } // end 

    esp_err_t mbi_restart_dma()
    {
      if (dma_ll_gclk_cdata == NULL || global_buffer_gclk_cdata == NULL) {
        return ESP_ERR_INVALID_STATE;
      }

      auto dev = getDev();
      dma_restart_count = dma_restart_count + 1;

      // Ensure latest greyscale writes are flushed to PSRAM before restarting DMA
      mbi_cache_writeback();

      // Stop TX and DMA link without blocking forever if the peripheral is wedged
      dev->out_link.stop = 1;
      dev->conf.tx_start = 0;

      // Reset DMA out-link, AHB master/FIFO, I2S TX, and TX FIFO
      dev->lc_conf.out_rst = 1;
      dev->lc_conf.ahbm_rst = 1;
      dev->lc_conf.ahbm_fifo_rst = 1;
      dev->lc_conf.out_rst = 0;
      dev->lc_conf.ahbm_rst = 0;
      dev->lc_conf.ahbm_fifo_rst = 0;

      dev->conf.tx_reset = 1;
      dev->conf.tx_reset = 0;
      dev->conf.tx_fifo_reset = 1;
      dev->conf.tx_fifo_reset = 0;

      // Wait briefly for TX idle (bounded timeout so a stuck bus can't hang)
      uint32_t wait_us = 0;
      while (!dev->state.tx_idle && wait_us < 1000) {
        ets_delay_us(1);
        wait_us++;
      }

      // Preserve ext_mem_bk_size and re-enable burst mode + EOF interrupt
      dev->lc_conf.out_data_burst_en = 1;
      dev->lc_conf.outdscr_burst_en = 1;
      dev->int_clr.val = ~0;
      dev->int_ena.out_eof = 1;

      dev->out_link.addr = ((uint32_t)&dma_ll_gclk_cdata[0]) & 0xfffff;
      dev->out_link.start = 1;
      ets_delay_us(1);
      dev->conf.tx_start = 1;

      return ESP_OK;
    }

    void mbi_check_dma_health(uint32_t now_ms)
    {
      if (dma_ll_gclk_cdata == NULL || global_buffer_gclk_cdata == NULL) {
        return;
      }

      if (!s_dma_health_init) {
        s_dma_health_init = true;
        s_last_check_ms = now_ms;
        s_last_print_ms = now_ms;
        s_last_check_eof = get_interrupt_count();
        s_last_print_eof = s_last_check_eof;
        return;
      }

      // Signed delta handles 32-bit millis() wraparound and ignores stale timestamps
      // (e.g. a cached loop() `now` passed after show() already updated s_last_check_ms).
      if (static_cast<int32_t>(now_ms - s_last_check_ms) < 1000) {
        return;
      }
      s_last_check_ms = now_ms;

      auto dev = getDev();
      const int eof_now = get_interrupt_count();
      if (eof_now == s_last_check_eof) {
        ESP_LOGW(TAG, "I2S DMA stalled (out_eof=%d) st=0x%08lx lc0=0x%08lx raw=0x%08lx ist=0x%08lx ena=0x%08lx",
                 eof_now,
                 static_cast<unsigned long>(dev->state.val),
                 static_cast<unsigned long>(dev->lc_state0.val),
                 static_cast<unsigned long>(dev->int_raw.val),
                 static_cast<unsigned long>(dev->int_st.val),
                 static_cast<unsigned long>(dev->int_ena.val));
#if MBI_DMA_AUTO_RESTART
        const esp_err_t err = mbi_restart_dma();
        if (err != ESP_OK) {
          ESP_LOGE(TAG, "mbi_restart_dma() failed: %d", static_cast<int>(err));
        }
#endif
      }
      s_last_check_eof = eof_now;

      const int32_t elapsed_ms = static_cast<int32_t>(now_ms - s_last_print_ms);
      if (elapsed_ms >= 10000) {
        const int eof_delta = eof_now - s_last_print_eof;
        const float eof_rate = (static_cast<float>(eof_delta) * 1000.0f) / static_cast<float>(elapsed_ms);
        ESP_LOGI(TAG, "DMA health: out_eof=%d (%.1f/s, restarts=%u) st=0x%08lx lc0=0x%08lx raw=0x%08lx",
                 eof_now,
                 eof_rate,
                 static_cast<unsigned>(get_dma_restart_count()),
                 static_cast<unsigned long>(dev->state.val),
                 static_cast<unsigned long>(dev->lc_state0.val),
                 static_cast<unsigned long>(dev->int_raw.val));
        ESP_LOGI(TAG, "DMA mem: sram=%u/%u (max=%u) psram=%u/%u",
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_total_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
                 static_cast<unsigned>(heap_caps_get_total_size(MALLOC_CAP_SPIRAM)));
        s_last_print_ms = now_ms;
        s_last_print_eof = eof_now;
      }
    }

    void mbi_clear()
    {
        s_chan_hash_valid = false;
        // Only the greyscale region (0..MBI_GRAYSCALE_ENTRIES-1) carries RGB pixel data.
        // Caller invokes mbi_cache_writeback() once after clearing.
        for (int i = 0; i < MBI_GRAYSCALE_ENTRIES; i++) {
          global_buffer_gclk_cdata[i].byte1 = 0;
          global_buffer_gclk_cdata[i].byte2 = 0;
        }
    }

  /**
   * This function sets or clears a series of bytes in the `global_buffer_gclk_cdata` buffer
   * to indicate the presence of a VSYNC signal. However, calling these function
   * during program execution while the DMA engine is asynchronously sending out
   * data can lead to unpredictable results.
   * 
   * The problem lies in the fact that `latch_length` is hardcoded to 3, meaning 
   * it sets three consecutive bits in the buffer to 1. However, there's no 
   * guarantee that exactly three sequential HIGH values of the LATch pin will be 
   * transmitted by the DMA engine. Since the DMA operation is asynchronous, 
   * the engine might be in the middle of transmitting the buffer when this 
   * function is called. As a result, the DMA might send out a partial (1 or 2 pulses)
   * leading to the MBI panels thinking it's a greyscale LATCH or VSYNC 
   * being transmitted which will screw up, what is displayed on the physical panel.
   * 
   * In summary, because the DMA engine can transmit data at any time, modifying 
   * the buffer while the DMA operation is in progress can result in race conditions, 
   * where the `latch_length` of 3 bytes might not correspond to what actually gets 
   * sent out. This could potentially cause synchronization issues or other 
   * erratic behavior in the data being transmitted.
   */
    void dma_set_vsync()
    {
          // Populate vsync data
          const int start_pos = TOTAL_SIZE + (BUFF_BITLEN_VSYNC / 2);
          constexpr int latch_length = 3;
          for (int i = 0; i < latch_length; i++) {
            global_buffer_gclk_cdata[start_pos + i].lat = 1;
          }
          mbi_sync_cache(&global_buffer_gclk_cdata[start_pos],
                         latch_length * sizeof(DMA_DATA_TYPE));
    }

    void dma_clr_vsync() // essentially stops the panel updating.
    {
          // Clear the vsync data
          const int start_pos = TOTAL_SIZE + (BUFF_BITLEN_VSYNC / 2);
          constexpr int latch_length = 3;
          for (int i = 0; i < latch_length; i++) {
            global_buffer_gclk_cdata[start_pos + i].lat = 0;
          }
          mbi_sync_cache(&global_buffer_gclk_cdata[start_pos],
                         latch_length * sizeof(DMA_DATA_TYPE));
    }

    IRAM_ATTR void mbi_set_pixel(int16_t x, int16_t y, uint8_t r_data, uint8_t g_data, uint8_t b_data) {

        if (x < 0 || y < 0 || x >= PANEL_PHY_RES_X || y >= PANEL_PHY_RES_Y) {
            return;
        }
        s_chan_hash_valid = false;

        // CIE correction
        r_data = CIE[r_data];
        g_data = CIE[g_data];
        b_data = CIE[b_data];

        x += 2;

        int y_normalised = y % PANEL_SCAN_LINES;
        int bit_start_pos = (1280 * y_normalised) + ((x % 16) * 80) + ((x / 16) * 16);
        int rgb_channel = (y / PANEL_SCAN_LINES);

        uint8_t mask;

      /*
        MBI5153 provides a selectable 14-bit or 13-bit gray scale by setting the configuration register1 bit [7]. The default 
        value is set to ’0’ for 14-bit color depth. In 14-bit gray scale mode, users should still send 16-bit data with 2-bit ‘0’ in 
        LSB bits. For example, {14’h1234, 2’h0}. 

        RGB colour data provided is only 8bits, so we'll fill it from bit 16 down to bit 8
      */    
        for (int subpixel_colour_bit = 7; subpixel_colour_bit >= 0; --subpixel_colour_bit) {
            mask = 1 << subpixel_colour_bit;
            switch (rgb_channel) {
                case 0:
                    global_buffer_gclk_cdata[bit_start_pos].r1 = (mask & r_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].g1 = (mask & g_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].b1 = (mask & b_data) ? 1 : 0;
                    break;
                case 1:
                    global_buffer_gclk_cdata[bit_start_pos].r2 = (mask & r_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].g2 = (mask & g_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].b2 = (mask & b_data) ? 1 : 0;
                    break;
                case 2:
                    global_buffer_gclk_cdata[bit_start_pos].r3 = (mask & r_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].g3 = (mask & g_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].b3 = (mask & b_data) ? 1 : 0;
                    break;
                case 3:
                    global_buffer_gclk_cdata[bit_start_pos].r4 = (mask & r_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].g4 = (mask & g_data) ? 1 : 0;
                    global_buffer_gclk_cdata[bit_start_pos].b4 = (mask & b_data) ? 1 : 0;
                    break;
            }
            bit_start_pos++;
        }
    }

    /**
     * Linear, cache-friendly full-frame update from a tightly packed RGB888 framebuffer.
     *
     * Walks global_buffer_gclk_cdata strictly sequentially (0..MBI_GRAYSCALE_ENTRIES-1),
     * combining all 4 vertical channels (y_norm + 0/20/40/60) into a single write of
     * byte1/byte2 per bit-plane instead of 4x strided read-modify-writes.
     *
     * Flushes dirty contiguous channel ranges per scan line (full line is
     * 1280 * 3 = 3840 bytes, well inside ESP32-S2's 8 KB D-Cache) with
     * mbi_sync_cache() while its lines are still hot in cache.
     */
    void mbi_write_frame_rgb888(const uint8_t* rgb, uint16_t width, uint16_t height,
                                uint8_t brightness, bool swap_bg)
    {
        if (!rgb || !global_buffer_gclk_cdata) return;

        const uint32_t stateTag =
            (static_cast<uint32_t>(brightness) << 24) |
            (swap_bg ? (1u << 23) : 0u) |
            (static_cast<uint32_t>(width & 0x7FFu) << 11) |
            static_cast<uint32_t>(height & 0x7FFu);
        const bool reuseHashes = s_chan_hash_valid && (s_chan_state_tag == stateTag);

        auto hashMix = [](uint32_t h, uint8_t v) {
            return (h ^ v) * 16777619u;
        };

        auto hashChannel = [&](int x, int y, uint32_t& h) {
            if (x < 0 || y < 0 || x >= static_cast<int>(width) || y >= static_cast<int>(height)) {
                h = hashMix(h, 0xA5u);
                return;
            }
            const size_t idx = (static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 3u;
            h = hashMix(h, rgb[idx + 0]);
            h = hashMix(h, rgb[idx + 1]);
            h = hashMix(h, rgb[idx + 2]);
        };

        auto loadChannel = [&](int x, int y, uint8_t& rOut, uint8_t& gOut, uint8_t& bOut) {
            if (x < 0 || y < 0 || x >= static_cast<int>(width) || y >= static_cast<int>(height)) {
                rOut = gOut = bOut = 0;
                return;
            }
            const size_t idx = (static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 3u;
            uint8_t r = rgb[idx + 0];
            uint8_t g = rgb[idx + 1];
            uint8_t b = rgb[idx + 2];
            if (brightness < 255) {
                const uint16_t scale = static_cast<uint16_t>(brightness) + 1u;
                r = static_cast<uint8_t>((static_cast<uint16_t>(r) * scale) >> 8);
                g = static_cast<uint8_t>((static_cast<uint16_t>(g) * scale) >> 8);
                b = static_cast<uint8_t>((static_cast<uint16_t>(b) * scale) >> 8);
            }
            if (swap_bg) {
                const uint8_t tmp = g;
                g = b;
                b = tmp;
            }
            rOut = static_cast<uint8_t>(CIE[r]);
            gOut = static_cast<uint8_t>(CIE[g]);
            bOut = static_cast<uint8_t>(CIE[b]);
        };

        constexpr int kEntriesPerScanLine = PANEL_MBI_LED_CHANS * PANEL_MBI_CHAIN_LEN * 16; // 1280
        constexpr int kEntriesPerChan = PANEL_MBI_CHAIN_LEN * 16;                           // 80

        for (int y_norm = 0; y_norm < PANEL_SCAN_LINES; ++y_norm) {
            const int rowBase = y_norm * kEntriesPerScanLine;
            int firstDirtyChan = PANEL_MBI_LED_CHANS;
            int lastDirtyChan = -1;

            for (int chan = 0; chan < PANEL_MBI_LED_CHANS; ++chan) {
                // Hash this channel directly from internal SRAM before touching PSRAM.
                uint32_t h = 2166136261u;
                for (int ic = 0; ic < PANEL_MBI_CHAIN_LEN; ++ic) {
                    const int x = ic * PANEL_MBI_LED_CHANS + chan - 2;
                    hashChannel(x, y_norm,                        h);
                    hashChannel(x, y_norm + PANEL_SCAN_LINES,     h);
                    hashChannel(x, y_norm + PANEL_SCAN_LINES * 2, h);
                    hashChannel(x, y_norm + PANEL_SCAN_LINES * 3, h);
                }

                if (reuseHashes && s_chan_hash[y_norm][chan] == h) {
                    continue;
                }
                s_chan_hash[y_norm][chan] = h;
                if (chan < firstDirtyChan) firstDirtyChan = chan;
                if (chan > lastDirtyChan)  lastDirtyChan = chan;

                const int chanBase = rowBase + chan * kEntriesPerChan;
                for (int ic = 0; ic < PANEL_MBI_CHAIN_LEN; ++ic) {
                    const int x_mbi = ic * PANEL_MBI_LED_CHANS + chan;
                    const int x = x_mbi - 2;
                    DMA_DATA_TYPE* dst = &global_buffer_gclk_cdata[chanBase + ic * 16];

                    if (x < 0 || x >= PANEL_PHY_RES_X) {
                        for (int k = 0; k < 8; ++k) {
                            dst[k].byte1 = 0;
                            dst[k].byte2 = 0;
                        }
                        continue;
                    }

                    uint8_t r0, g0, b0, r1, g1, b1, r2, g2, b2, r3, g3, b3;
                    loadChannel(x, y_norm,                        r0, g0, b0);
                    loadChannel(x, y_norm + PANEL_SCAN_LINES,     r1, g1, b1);
                    loadChannel(x, y_norm + PANEL_SCAN_LINES * 2, r2, g2, b2);
                    loadChannel(x, y_norm + PANEL_SCAN_LINES * 3, r3, g3, b3);

                    for (int k = 0; k < 8; ++k) {
                        const uint8_t m = static_cast<uint8_t>(0x80u >> k);
                        uint8_t v1 = 0;
                        if (r0 & m) v1 |= 0x01u;
                        if (g0 & m) v1 |= 0x02u;
                        if (b0 & m) v1 |= 0x04u;
                        if (r1 & m) v1 |= 0x08u;
                        if (g1 & m) v1 |= 0x10u;
                        if (b1 & m) v1 |= 0x20u;

                        uint8_t v2 = 0;
                        if (r2 & m) v2 |= 0x01u;
                        if (g2 & m) v2 |= 0x02u;
                        if (b2 & m) v2 |= 0x04u;
                        if (r3 & m) v2 |= 0x08u;
                        if (g3 & m) v2 |= 0x10u;
                        if (b3 & m) v2 |= 0x20u;

                        dst[k].byte1 = v1;
                        dst[k].byte2 = v2;
                    }
                }
            }

            if (lastDirtyChan >= firstDirtyChan) {
                const int dirtyStart = rowBase + firstDirtyChan * kEntriesPerChan;
                const int dirtyEntries = (lastDirtyChan - firstDirtyChan + 1) * kEntriesPerChan;
                mbi_sync_cache(&global_buffer_gclk_cdata[dirtyStart],
                               dirtyEntries * sizeof(DMA_DATA_TYPE));
            }
        }

        s_chan_hash_valid = true;
        s_chan_state_tag = stateTag;
    }

    /**
     * Flush the entire per-pixel greyscale region from the CPU cache to PSRAM in a
     * single call. Call this after mbi_clear() or manual mbi_set_pixel() writes.
     */
    void mbi_cache_writeback()
    {
        mbi_sync_cache(global_buffer_gclk_cdata,
                       MBI_GRAYSCALE_ENTRIES * sizeof(DMA_DATA_TYPE));
    }

    void mbi_update()
    {
        // Do nothing as vsync is permanently on 

    }

    // Do it all
    esp_err_t mbi_start()
    {
        ESP_LOGI(TAG, "mbi_start(): built with ESP-IDF %s", esp_get_idf_version());

        ESP_ERROR_CHECK(i2s_lcd_mode_setup());

        esp_err_t err = i2s_dma_buff_allocate();
        if (err != ESP_OK) return err;
        mbi_load_inital_dma_data();
        mbi_send_config();
        mbi_start_output_loop();

        return ESP_OK;
    }


