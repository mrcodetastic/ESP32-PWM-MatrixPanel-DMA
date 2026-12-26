// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "spwm_types.h"

namespace spwm {

// Return the immutable declarative specification for a supported S-PWM chip.
const ChipSpec &getChipSpec(ChipType chip);

// Look up a ChipType by case-insensitive name ("FM6373", "SM16380", etc.).
bool parseChipName(const char *name, ChipType &out_chip);

// Return human-readable name for a ChipType or RowMuxType.
const char *chipName(ChipType chip);
const char *rowMuxName(RowMuxType mux);
const char *timingGroupName(TimingGroup group);

}  // namespace spwm
