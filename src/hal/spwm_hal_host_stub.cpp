// SPDX-License-Identifier: GPL-3.0-or-later
// Host/PC loopback capture HAL for native unit testing and waveform verification.

#if !defined(ESP_PLATFORM) && !defined(ARDUINO_ARCH_ESP32)

#include "spwm_hal.h"

#include <vector>

namespace spwm {

class HalHostStub final : public ISpwmHal {
 public:
  bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) override {
    cfg_ = cfg;
    stats_ = DriverStats{};
    running_ = true;
    if (!rebuildScanRing(encoder)) return false;
    return submitConfigProgram(encoder);
  }

  void end() override {
    running_ = false;
    last_scan_.clear();
    last_config_.clear();
    last_upload_.clear();
  }

  bool rebuildScanRing(SpwmEncoder &encoder) override {
    last_scan_.assign(encoder.estimateScanRingWords(), 0);
    StreamWriter sw;
    sw.reset(last_scan_.data(), last_scan_.size());
    if (!encoder.encodeScanRing(sw)) return false;
    last_scan_.resize(sw.count);
    stats_.sram_bytes_used = static_cast<uint32_t>(last_scan_.size() * sizeof(uint16_t) * 2u);
    return true;
  }

  bool submitConfigProgram(SpwmEncoder &encoder) override {
    last_config_.assign(encoder.estimateConfigProgramWords(), 0);
    StreamWriter sw;
    sw.reset(last_config_.data(), last_config_.size());
    if (!encoder.encodeFullConfig(sw)) return false;
    last_config_.resize(sw.count);
    return true;
  }

  bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) override {
    if (!running_ || !rgb888) return false;
    last_upload_.assign(encoder.estimateUploadProgramWords(true), 0);
    StreamWriter sw;
    sw.reset(last_upload_.data(), last_upload_.size());
    if (!encoder.encodeFrameUploadRgb888(sw, rgb888, true)) return false;
    last_upload_.resize(sw.count);
    stats_.frames_uploaded++;
    stats_.psram_bytes_used = static_cast<uint32_t>(last_upload_.size() * sizeof(uint16_t) * 2u);
    return true;
  }

  bool submitFrameRgb565(SpwmEncoder &encoder, const uint16_t *rgb565) override {
    if (!running_ || !rgb565) return false;
    last_upload_.assign(encoder.estimateUploadProgramWords(true), 0);
    StreamWriter sw;
    sw.reset(last_upload_.data(), last_upload_.size());
    if (!encoder.encodeFrameUploadRgb565(sw, rgb565, true)) return false;
    last_upload_.resize(sw.count);
    stats_.frames_uploaded++;
    stats_.psram_bytes_used = static_cast<uint32_t>(last_upload_.size() * sizeof(uint16_t) * 2u);
    return true;
  }

  bool waitIdle(uint32_t) override { return true; }
  void pauseForFlash() override {}
  void resumeFromFlash() override {}

  DriverStats stats() const override { return stats_; }
  const char *backendName() const override { return "Host PC Loopback Stub HAL"; }

  const std::vector<uint16_t> &lastScan() const { return last_scan_; }
  const std::vector<uint16_t> &lastConfig() const { return last_config_; }
  const std::vector<uint16_t> &lastUpload() const { return last_upload_; }

 private:
  PanelConfig           cfg_{};
  DriverStats           stats_{};
  bool                  running_ = false;
  std::vector<uint16_t> last_scan_;
  std::vector<uint16_t> last_config_;
  std::vector<uint16_t> last_upload_;
};

ISpwmHal *createPlatformHal(const PanelConfig &) {
  return new HalHostStub();
}

}  // namespace spwm

#endif
