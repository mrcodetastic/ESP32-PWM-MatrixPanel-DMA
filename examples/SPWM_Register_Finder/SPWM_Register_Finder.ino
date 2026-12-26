// SPDX-License-Identifier: GPL-3.0-or-later
// Interactive S-PWM Register & Timing Finder (Serial CLI + BOOT button cycler).
// Flash once, open Serial Monitor at 115200 baud, and cycle Chip / RegProfile /
// RowMux / OE Look-Ahead / Grayscale MSB live without recompiling!

#include <Arduino.h>
#include <ESP32-SPWM-MatrixPanel-DMA.h>

constexpr int BUTTON_PIN = 0; // Onboard BOOT button (active-LOW) on most ESP32/S3/P4 dev boards

spwm::SpwmMatrixPanel    matrix;
spwm::SpwmRegisterFinder finder(matrix);

static void serialPrinter(const char *text, void *) {
  Serial.print(text);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::FM6373;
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
    Serial.println("ERROR: Panel initialization failed.");
    while (true) delay(1000);
  }

  finder.setPrinter(serialPrinter);
  finder.loadFromNvs(); // Restore previously saved winning config if present
  finder.begin();
}

void loop() {
  // 1. Handle interactive Serial CLI commands
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c != '\r' && c != '\n') {
      finder.handleKey(c);
    }
  }

  // 2. Single-button cycler: short press = next register profile, long press (>1.2s) = save to NVS
  static bool last_pressed = false;
  static uint32_t press_start_ms = 0;
  const bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  if (pressed && !last_pressed) {
    press_start_ms = millis();
  } else if (!pressed && last_pressed) {
    const uint32_t held = millis() - press_start_ms;
    if (held > 1200u) {
      finder.handleKey('s');
      finder.handleKey('e');
    } else if (held > 40u) {
      finder.handleKey('n');
    }
  }
  last_pressed = pressed;

  // 3. Animate TEXTSCROLL / TEAR diagnostic scenes
  finder.tick(millis());
  delay(5);
}
