#include "stepper_28byj.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

namespace {

// 8-phase half-step sequence for 28BYJ-48 + ULN2003 (bits: IN4..IN1)
constexpr uint8_t kHalfStepSeq[8] = {
    0b0001,  // IN1
    0b0011,  // IN1 + IN2
    0b0010,  // IN2
    0b0110,  // IN2 + IN3
    0b0100,  // IN3
    0b1100,  // IN3 + IN4
    0b1000,  // IN4
    0b1001   // IN4 + IN1
};

// 4-phase dual-coil full-step sequence (higher holding & pull-out torque)
constexpr uint8_t kFullStepSeq[4] = {
    0b0011,  // IN1 + IN2
    0b0110,  // IN2 + IN3
    0b1100,  // IN3 + IN4
    0b1001   // IN4 + IN1
};

void defaultPinWriter(uint8_t pin, uint8_t level) {
#ifdef ARDUINO
  digitalWrite(pin, level ? HIGH : LOW);
#else
  (void)pin;
  (void)level;
#endif
}

}  // namespace

void Stepper28BYJ::begin(uint8_t in1, uint8_t in2, uint8_t in3, uint8_t in4,
                         bool enabled, PinWriteFn writer) {
  pins_[0] = in1;
  pins_[1] = in2;
  pins_[2] = in3;
  pins_[3] = in4;
  writer_ = writer ? writer : defaultPinWriter;
  enabled_ = enabled;
  phase_index_ = 0;
  step_count_ = 0;
  energized_ = false;

#ifdef ARDUINO
  if (enabled_) {
    for (uint8_t i = 0; i < 4; ++i) {
      pinMode(pins_[i], OUTPUT);
    }
  }
#endif
  release();
}

void Stepper28BYJ::setEnabled(bool enabled) {
  if (!enabled && energized_) {
    release();
  }
  enabled_ = enabled;
}

void Stepper28BYJ::setStepMode(StepMode mode) {
  if (mode_ == mode) return;
  mode_ = mode;
  // Keep phase_index_ within the new table bounds
  if (mode_ == STEP_MODE_FULL) {
    phase_index_ = (phase_index_ / 2) & 0x03;
  } else {
    phase_index_ = (phase_index_ * 2) & 0x07;
  }
  if (energized_) {
    hold();
  }
}

void Stepper28BYJ::step(int8_t dir) {
  if (dir == 0) return;

  const int8_t logical_dir = (dir > 0) ? 1 : -1;
  step_count_ += logical_dir;

  if (!enabled_) return;

  const int8_t hw_dir = invert_dir_ ? -logical_dir : logical_dir;
  const uint8_t mod = (mode_ == STEP_MODE_HALF) ? 8 : 4;
  phase_index_ = static_cast<uint8_t>((phase_index_ + mod + hw_dir) % mod);
  energized_ = true;
  applyPhase(activeCoilMask());
}

void Stepper28BYJ::hold() {
  if (!enabled_) return;
  energized_ = true;
  applyPhase(activeCoilMask());
}

void Stepper28BYJ::release() {
  energized_ = false;
  if (!enabled_ || !writer_) return;
  applyPhase(0b0000);
}

uint8_t Stepper28BYJ::activeCoilMask() const {
  if (!energized_) return 0;
  if (mode_ == STEP_MODE_HALF) {
    return kHalfStepSeq[phase_index_ & 0x07];
  }
  return kFullStepSeq[phase_index_ & 0x03];
}

void Stepper28BYJ::applyPhase(uint8_t mask) {
  if (!writer_) return;
  for (uint8_t i = 0; i < 4; ++i) {
    writer_(pins_[i], (mask >> i) & 0x01);
  }
}
