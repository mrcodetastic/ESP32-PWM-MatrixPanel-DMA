/******************************************************************************************
 * @file        main.cpp
 * @author      github.com/mrcodetastic
 * @date        2024
 * @brief       ESP32-S3 implementation for a MBI5135 PWM chip based LED Matrix Panel
 ******************************************************************************************/

#include <Matrix.h>
#include <algorithm>
#include <array>
#include <esp_system.h>
#include <esp_timer.h>

Matrix matrix;

namespace {

constexpr float kTwoPiF = 6.283185307179586f;
constexpr float kInvMbiResY = 1.0f / static_cast<float>(PANEL_MBI_RES_Y);
constexpr float kInvMbiResY32 = 1.0f / (static_cast<float>(PANEL_MBI_RES_Y) * 32.0f);
constexpr float kInvThree = 1.0f / 3.0f;
constexpr int32_t kWeightScaleQ12 = 4096;

struct RowWeights {
  std::array<int32_t, PANEL_PHY_RES_Y> rgb_q12;
  std::array<int32_t, PANEL_PHY_RES_Y> white_q12;
};

// Precompute vertical value/saturation blend weights once at compile time so
// the inner pixel loop does zero floating-point divisions or float-to-int casts.
constexpr RowWeights makeRowWeights() {
  RowWeights weights = {};
  for (int y = 0; y < PANEL_PHY_RES_Y; ++y) {
    if (y * 2 < PANEL_MBI_RES_Y) {
      const float ty = (2.0f * static_cast<float>(y) + 1.0f) * kInvMbiResY;
      weights.rgb_q12[y] = static_cast<int32_t>(ty * kWeightScaleQ12 + 0.5f);
      weights.white_q12[y] = 0;
    } else {
      const float ty =
          (2.0f * static_cast<float>(PANEL_MBI_RES_Y - y) - 1.0f) * kInvMbiResY;
      const int32_t t_q12 = static_cast<int32_t>(ty * kWeightScaleQ12 + 0.5f);
      weights.rgb_q12[y] = t_q12;
      weights.white_q12[y] = kWeightScaleQ12 - t_q12;
    }
  }
  return weights;
}

constexpr RowWeights kRowWeights = makeRowWeights();

}  // namespace

// Start the App
void setup(void) {
  Serial.begin(115200);
  // Serial.setDebugOutput(true); // Enable debug output for Serial to CDC interface

  delay(100);
  Serial.println("Starting....");

  Serial.print("setup() running on core ");
  Serial.println(xPortGetCoreID());
  delay(100);  // let cdc get setup

  matrix.start();

  delay(100);

  matrix.flushFramebuffer();
  matrix.drawLine(0, 0, PANEL_PHY_RES_X - 1, PANEL_PHY_RES_Y - 1, RGB(255, 255, 255));
  matrix.drawLine(PANEL_PHY_RES_X - 1, 0, 0, PANEL_PHY_RES_Y - 1, RGB(255, 255, 255));
  matrix.update();
  delay(1000);

  matrix.fillScreen(RGB(255, 0, 0));
  matrix.update();
  delay(1000);

  matrix.fillScreen(RGB(0, 255, 0));
  matrix.update();
  delay(1000);

  matrix.fillScreen(RGB(0, 0, 255));
  matrix.update();
  delay(1000);
}

void loop() {
#if defined(MATRIX_PROFILE)
  const int64_t loop_start_us = esp_timer_get_time();
  static uint32_t profile_frame_count = 0;
  static int64_t profile_render_time_us = 0;
  static int64_t profile_loop_time_us = 0;
#endif

  const uint32_t now_ms = millis();
  const float t = static_cast<float>(now_ms % 6000U) * (1.0f / 6000.0f);
  const float tt = static_cast<float>(now_ms % 28000U) * (1.0f / 28000.0f);

  // 1. Compute 1D column hue & shade once per physical column using pure 32-bit
  //    single-precision hardware FPU math (no 64-bit double sin/PI promotion),
  //    storing Q8 fixed-point column multipliers on the stack.
  int32_t col_rf_q8[PANEL_PHY_RES_X];
  int32_t col_gf_q8[PANEL_PHY_RES_X];
  int32_t col_bf_q8[PANEL_PHY_RES_X];
  int32_t col_f_q8[PANEL_PHY_RES_X];

  for (int x = 0; x < PANEL_PHY_RES_X; ++x) {
    const float xf = static_cast<float>(x);
    const float f = ((sinf(tt - xf * kInvMbiResY32) * kTwoPiF + 1.0f) * 0.5f) * 255.0f;

    const float base_phase = t + (xf * kInvMbiResY) * kInvThree;
    const float r = std::clamp(cosf(kTwoPiF * base_phase) + 0.5f, 0.0f, 1.0f);
    const float g = std::clamp(cosf(kTwoPiF * (base_phase + kInvThree)) + 0.5f, 0.0f, 1.0f);
    const float b = std::clamp(cosf(kTwoPiF * (base_phase + 2.0f * kInvThree)) + 0.5f, 0.0f, 1.0f);

    const float f_scaled = f * 256.0f;
    col_rf_q8[x] = static_cast<int32_t>(r * f_scaled);
    col_gf_q8[x] = static_cast<int32_t>(g * f_scaled);
    col_bf_q8[x] = static_cast<int32_t>(b * f_scaled);
    col_f_q8[x] = static_cast<int32_t>(f_scaled);
  }

  // 2. Traverse row-major (for y, then for x) using pure integer fixed-point
  //    shifts so writes to framebuffer[y][x+2] are sequential in cache.
  for (uint8_t y = 0; y < PANEL_PHY_RES_Y; ++y) {
    const int32_t w_rgb = kRowWeights.rgb_q12[y];
    const int32_t w_white = kRowWeights.white_q12[y];

    if (w_white == 0) {
      for (uint8_t x = 0; x < PANEL_PHY_RES_X; ++x) {
        const uint8_t r8 = static_cast<uint8_t>((col_rf_q8[x] * w_rgb) >> 20);
        const uint8_t g8 = static_cast<uint8_t>((col_gf_q8[x] * w_rgb) >> 20);
        const uint8_t b8 = static_cast<uint8_t>((col_bf_q8[x] * w_rgb) >> 20);
        matrix.setPixelUnchecked(x, y, RGB(r8, g8, b8));
      }
    } else {
      for (uint8_t x = 0; x < PANEL_PHY_RES_X; ++x) {
        const int32_t white_term = col_f_q8[x] * w_white;
        const uint8_t r8 = static_cast<uint8_t>((col_rf_q8[x] * w_rgb + white_term) >> 20);
        const uint8_t g8 = static_cast<uint8_t>((col_gf_q8[x] * w_rgb + white_term) >> 20);
        const uint8_t b8 = static_cast<uint8_t>((col_bf_q8[x] * w_rgb + white_term) >> 20);
        matrix.setPixelUnchecked(x, y, RGB(r8, g8, b8));
      }
    }
  }

  matrix.setPixelUnchecked(2, 2, RGB(0, 0, 255));

#if defined(MATRIX_PROFILE)
  const int64_t render_done_us = esp_timer_get_time();
#endif
  matrix.update();
#if defined(MATRIX_PROFILE)
  const int64_t loop_done_us = esp_timer_get_time();
  profile_render_time_us += render_done_us - loop_start_us;
  profile_loop_time_us += loop_done_us - loop_start_us;
  ++profile_frame_count;

  constexpr int64_t PROFILE_INTERVAL_US = 5000000;
  if (profile_loop_time_us >= PROFILE_INTERVAL_US) {
    const uint32_t frames = profile_frame_count;
    const int64_t render_time_us = profile_render_time_us;
    const int64_t loop_time_us = profile_loop_time_us;

    // Start the next measurement window before logging so serial time is excluded.
    profile_frame_count = 0;
    profile_render_time_us = 0;
    profile_loop_time_us = 0;

    const double render_fps =
        render_time_us > 0 ? frames * 1000000.0 / render_time_us : 0.0;
    const double loop_fps =
        loop_time_us > 0 ? frames * 1000000.0 / loop_time_us : 0.0;
    ESP_LOGW("main", "profile (%u frames): render=%.2f FPS, render+update=%.2f FPS",
             (unsigned)frames, render_fps, loop_fps);
  }
#endif
}
