#pragma once

#include <stdint.h>
#include "config.h"

// Callback abstraction so the driver runs identically on ESP32 GPIO and in host unit tests.
using PinWriteFn = void (*)(uint8_t pin, uint8_t level);

class Stepper28BYJ {
 public:
  Stepper28BYJ() = default;

  void begin(uint8_t in1, uint8_t in2, uint8_t in3, uint8_t in4,
             bool enabled = true, PinWriteFn writer = nullptr);

  void setEnabled(bool enabled);
  bool isEnabled() const { return enabled_; }

  void setStepMode(StepMode mode);
  StepMode stepMode() const { return mode_; }

  void setInvertDir(bool invert) { invert_dir_ = invert; }
  bool invertDir() const { return invert_dir_; }

  // Advance motor by +1 or -1 logical step and energize coils
  void step(int8_t dir);

  // Re-energize current phase (hold torque)
  void hold();

  // De-energize all 4 ULN2003 coils (zero power / zero heat)
  void release();

  bool isEnergized() const { return energized_; }
  uint8_t phaseIndex() const { return phase_index_; }
  int64_t stepCount() const { return step_count_; }
  void setStepCount(int64_t count) { step_count_ = count; }

  // Inspect active 4-bit coil mask (bit0=IN1 .. bit3=IN4)
  uint8_t activeCoilMask() const;

 private:
  void applyPhase(uint8_t mask);

  uint8_t    pins_[4]    = {0, 0, 0, 0};
  PinWriteFn writer_     = nullptr;
  bool       enabled_    = false;
  bool       invert_dir_ = false;
  bool       energized_  = false;
  StepMode   mode_       = STEP_MODE_HALF;
  uint8_t    phase_index_ = 0;  // 0..7 in half-step, 0..3 in full-step
  int64_t    step_count_  = 0;
};
