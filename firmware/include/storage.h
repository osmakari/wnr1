#pragma once

#include "config.h"

namespace wnr1_storage {

// Loads MachineConfig from ESP32 NVS ("wnr1" namespace).
// Returns true if valid stored config was found, false if defaults were loaded.
bool loadConfig(MachineConfig& out_cfg);

// Persists MachineConfig to ESP32 NVS ("wnr1" namespace).
bool saveConfig(const MachineConfig& cfg);

}  // namespace wnr1_storage
