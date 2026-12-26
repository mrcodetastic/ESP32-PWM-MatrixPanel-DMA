// SPDX-License-Identifier: GPL-3.0-or-later
// Multi-panel chained / serpentine layout example (2x1 = 256x64).

#include <Arduino.h>
#include <ESP32-SPWM-MatrixPanel-DMA.h>

spwm::SpwmMatrixPanel matrix;

void setup() {
  Serial.begin(115200);

  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::SM16380;
  cfg.row_mux      = spwm::RowMuxType::BINARY_ABCDE;
  cfg.panel_width  = 128;
  cfg.panel_height = 64;
  cfg.scan_lines   = 32;
  cfg.panels_x     = 2;
  cfg.panels_y     = 1;
  cfg.serpentine   = false;
  cfg.chain_origin = spwm::ChainOrigin::TOP_LEFT;
  cfg.pins         = spwm::Pins::seengreatS3();

  if (!matrix.begin(cfg)) {
    Serial.println("Failed to init 2x1 chain (ensure PSRAM is enabled on S3/P4).");
    while (true) delay(1000);
  }
}

void loop() {
  matrix.clear();
  // Draw distinct colored borders on left and right chained panels
  for (uint16_t x = 0; x < 128; ++x) {
    matrix.drawPixelRGB888(x, 0, 255, 0, 0);
    matrix.drawPixelRGB888(x, 63, 255, 0, 0);
    matrix.drawPixelRGB888(x + 128, 0, 0, 255, 0);
    matrix.drawPixelRGB888(x + 128, 63, 0, 255, 0);
  }
  matrix.show();
  delay(100);
}
