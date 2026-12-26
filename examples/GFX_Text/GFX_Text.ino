// SPDX-License-Identifier: GPL-3.0-or-later
// Adafruit_GFX text & shape example for ESP32-PWM-MatrixPanel-DMA.

#include <Arduino.h>
#include <spwm_gfx.h>

spwm::PanelConfig makeConfig() {
  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::SM16380;
  cfg.row_mux      = spwm::RowMuxType::BINARY_ABCDE;
  cfg.panel_width  = 128;
  cfg.panel_height = 64;
  cfg.scan_lines   = 32;
  cfg.pins         = spwm::Pins::seengreatS3();
  return cfg;
}

spwm::SpwmMatrixPanelGFX gfx(makeConfig());

void setup() {
  Serial.begin(115200);
  if (!gfx.begin()) {
    Serial.println("Matrix init failed!");
    while (true) delay(1000);
  }
  gfx.setTextWrap(false);
  gfx.setBrightness(160);
}

void loop() {
  static int16_t scroll_x = 128;
  gfx.fillScreen(0);
  gfx.drawRect(0, 0, gfx.width(), gfx.height(), spwm::SpwmMatrixPanel::color565(0, 120, 255));
  gfx.setTextColor(spwm::SpwmMatrixPanel::color565(255, 220, 40));
  gfx.setTextSize(2);
  gfx.setCursor(scroll_x, 24);
  gfx.print("ESP32 S-PWM DMA!");
  gfx.show();

  scroll_x -= 1;
  if (scroll_x < -220) scroll_x = gfx.width();
  delay(20);
}
