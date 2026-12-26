// SPDX-License-Identifier: GPL-3.0-or-later
// Built-in S-PWM register profile catalog (sourced from DMD_STM32 GPL-3.0,
// kingdo9/rpi-rgb-led-matrix_pwm_experiment, and MBI5153/ICN2053 captures).
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "spwm_types.h"

namespace spwm {

// Total number of compiled-in register profiles across all chip families.
size_t getBuiltInProfileCount();

// Access a built-in profile by global index (0 .. getBuiltInProfileCount() - 1).
const RegisterProfile *getBuiltInProfile(size_t index);

// Find the best default profile for (chip, scan_lines), optionally matching a specific reg_id.
// If reg_id == 0, returns the first profile matching chip (preferring exact scan_lines match).
const RegisterProfile *findBuiltInProfile(ChipType chip, uint8_t scan_lines, uint16_t reg_id = 0);

// Count built-in profiles matching a chip (and optional scan_lines; 0 = any scan).
size_t countProfilesForChip(ChipType chip, uint8_t scan_lines = 0);

// Get the N-th built-in profile matching (chip, scan_lines; 0 = any scan).
const RegisterProfile *getProfileForChip(ChipType chip, size_t n, uint8_t scan_lines = 0);

}  // namespace spwm
