// SPDX-License-Identifier: GPL-3.0-or-later
// Basic example: RGB gradients and moving color bar on a 128x64 1/32 S-PWM HUB75E panel.

#include <Arduino.h>
#include <ESP32-SPWM-MatrixPanel-DMA.h>

spwm::SpwmMatrixPanel matrix;

void setup() {
  Serial.begin(115200);
  delay(200);

  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::FM6373;       // Try SM16380, DP3264, ICND2055, FM6363, MBI5153...
  cfg.row_mux      = spwm::RowMuxType::BINARY_ABCDE;
  cfg.panel_width  = 128;
  cfg.panel_height = 64;
  cfg.scan_lines   = 32;
  cfg.brightness   = 180;

#if defined(CONFIG_IDF_TARGET_ESP32P4)
  cfg.pins = spwm::Pins::seengreatP4();
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
  cfg.pins = spwm::Pins::lolinS2Mini();
#elif defined(CONFIG_IDF_TARGET_ESP32)
  cfg.pins = spwm::Pins::trinityESP32();
  cfg.clock_mode = spwm::ClockMode::HARDWARE_PCLK;
#else
  cfg.pins = spwm::Pins::seengreatS3();
#endif

  if (!matrix.begin(cfg)) {
    Serial.println("ERROR: SpwmMatrixPanel::begin() failed!");
    while (true) delay(1000);
  }
  Serial.printf("Started %s (%ux%u)\n", matrix.backendName(), matrix.width(), matrix.height());
}

void loop() {
  static uint16_t offset = 0;
  const uint16_t w = matrix.width();
  const uint16_t h = matrix.height();

  for (uint16_t y = 0; y < h; ++y) {
    for (uint16_t x = 0; x < w; ++x) {
      uint8_t r = static_cast<uint8_t>((x * 255u) / w);
      uint8_t g = static_cast<uint8_t>((y * 255u) / h);
      uint8_t b = static_cast<uint8_t>(((x + offset) * 255u) / w);
      matrix.drawPixelRGB888(x, y, r, g, b);
    }
  }
  matrix.show();
  offset = (offset + 2u) % w;
}
