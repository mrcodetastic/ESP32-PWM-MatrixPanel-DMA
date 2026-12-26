// SPDX-License-Identifier: GPL-3.0-or-later
// Hardware DMA Transport HAL interface (Descriptor-Splice & Bounce-Ring modes).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "spwm_encoder.h"
#include "spwm_types.h"

namespace spwm {

class ISpwmHal {
 public:
  virtual ~ISpwmHal() = default;

  // Allocate DMA buffers/descriptors, configure peripheral & GPIOs, and start idle scan.
  virtual bool begin(const PanelConfig &cfg, SpwmEncoder &encoder) = 0;

  // Stop DMA cleanly and release all hardware/memory resources.
  virtual void end() = 0;

  // Re-encode the active free-running scan rings (e.g., after live mux/timing tuning).
  virtual bool rebuildScanRing(SpwmEncoder &encoder) = 0;

  // Transmit a one-shot configuration register program (blocks until spliced & completed).
  virtual bool submitConfigProgram(SpwmEncoder &encoder) = 0;

  // Submit a full RGB565 or RGB888 frame to the panel.
  // - Descriptor-Splice HALs encode into the inactive PSRAM upload program and splice it
  //   atomically at the end of the current internal-SRAM scan pass.
  // - Bounce-Ring HALs latch the framebuffer pointer and stream slices on the fly from SRAM.
  virtual bool submitFrameRgb888(SpwmEncoder &encoder, const uint8_t *rgb888) = 0;
  virtual bool submitFrameRgb565(SpwmEncoder &encoder, const uint16_t *rgb565) = 0;

  // Wait for any in-flight frame upload to hand back off to the idle scan ring.
  virtual bool waitIdle(uint32_t timeout_ms = 500) = 0;

  // Bracket NVS / SPIFFS / OTA flash writes so PSRAM DMA never contends with flash cache.
  virtual void pauseForFlash() = 0;
  virtual void resumeFromFlash() = 0;

  // Periodic health check (optional stall auto-recovery).
  virtual void checkHealth() {}

  virtual DriverStats stats() const = 0;
  virtual const char *backendName() const = 0;
};

// Factory that instantiates the appropriate HAL for the active compilation target & config.
ISpwmHal *createPlatformHal(const PanelConfig &cfg);

}  // namespace spwm
