#include "motion_engine.h"

#include <math.h>
#include <stdlib.h>

namespace {

constexpr double kMinStepRateHz   = 20.0;      // Minimum crawl/start speed (steps/s)
constexpr double kMinDurationSec  = 1e-6;
constexpr double kMaxIntervalUs   = 50000.0;   // Cap single step period at 50 ms

inline int64_t posToSteps(double pos_units, double steps_per_unit) {
  return static_cast<int64_t>(llround(pos_units * steps_per_unit));
}

}  // namespace

void MotionEngine::begin(const MachineConfig& cfg, Stepper28BYJ* steppers[AXIS_COUNT], uint64_t now_us) {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    steppers_[i] = steppers[i];
    planned_pos_[i] = 0.0;
    planned_steps_[i] = 0;
  }
  queue_head_ = 0;
  queue_tail_ = 0;
  queue_count_ = 0;
  block_active_ = false;
  state_ = MachineState::IDLE;
  last_activity_us_ = now_us;
  applyConfig(cfg);
}

void MotionEngine::applyConfig(const MachineConfig& cfg) {
  cfg_ = cfg;
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (steppers_[i]) {
      steppers_[i]->setStepMode(static_cast<StepMode>(cfg_.step_mode));
      steppers_[i]->setInvertDir(cfg_.invert_dir[i]);
      // Keep logical positions consistent with step counters when idle
      if (!isBusy()) {
        planned_steps_[i] = posToSteps(planned_pos_[i], cfg_.steps_per_unit[i]);
        steppers_[i]->setStepCount(planned_steps_[i]);
      }
    }
  }
}

bool MotionEngine::pushBlock(const MotionBlock& blk) {
  if (state_ == MachineState::ESTOP) return false;
  if (queue_count_ >= MOTION_QUEUE_CAPACITY) return false;
  queue_[queue_tail_] = blk;
  queue_tail_ = static_cast<uint8_t>((queue_tail_ + 1) % MOTION_QUEUE_CAPACITY);
  queue_count_++;
  return true;
}

bool MotionEngine::popBlock(MotionBlock& out) {
  if (queue_count_ == 0) return false;
  out = queue_[queue_head_];
  queue_head_ = static_cast<uint8_t>((queue_head_ + 1) % MOTION_QUEUE_CAPACITY);
  queue_count_--;
  return true;
}

bool MotionEngine::enqueueMove(const double target_pos[AXIS_COUNT],
                               double feed_mm_min,
                               double spindle_rpm,
                               bool rapid) {
  if (state_ == MachineState::ESTOP) return false;
  if (queue_count_ >= MOTION_QUEUE_CAPACITY) return false;

  int64_t next_steps[AXIS_COUNT];
  double  delta_units[AXIS_COUNT];
  uint32_t max_steps = 0;

  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    const bool axis_enabled = (steppers_[i] != nullptr && steppers_[i]->isEnabled());
    const double tgt = axis_enabled ? target_pos[i] : planned_pos_[i];
    next_steps[i] = posToSteps(tgt, cfg_.steps_per_unit[i]);
    delta_units[i] = fabs(tgt - planned_pos_[i]);
    const int64_t dsteps = next_steps[i] - planned_steps_[i];
    const uint32_t abs_s = static_cast<uint32_t>(dsteps >= 0 ? dsteps : -dsteps);
    if (abs_s > max_steps) {
      max_steps = abs_s;
    }
  }

  // Zero-step move: still update fractional planned_pos_ so small sub-step moves accumulate cleanly!
  if (max_steps == 0) {
    for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
      if (steppers_[i] && steppers_[i]->isEnabled()) {
        planned_pos_[i] = target_pos[i];
      }
    }
    return true;
  }

  // Compute minimum safe move duration respecting BOTH requested feed/RPM AND hardware max rates.
  double min_duration_s = kMinDurationSec;

  // 1. Hardware speed ceilings per axis
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (delta_units[i] > 0.0 && cfg_.max_rate_per_sec[i] > 0.0) {
      const double t_hw = delta_units[i] / cfg_.max_rate_per_sec[i];
      if (t_hw > min_duration_s) min_duration_s = t_hw;
    }
  }

  // 2. Requested feedrate F (linear X/Y mm/min) and spindle speed S (A RPM) for G1 moves
  if (!rapid) {
    const double linear_dist = hypot(delta_units[AXIS_X], delta_units[AXIS_Y]);
    if (linear_dist > 0.0 && feed_mm_min > 0.0) {
      const double t_lin = linear_dist / (feed_mm_min / 60.0);
      if (t_lin > min_duration_s) min_duration_s = t_lin;
    }
    if (delta_units[AXIS_A] > 0.0 && spindle_rpm > 0.0) {
      const double a_deg_s = (spindle_rpm * 360.0) / 60.0;
      const double t_rot = delta_units[AXIS_A] / a_deg_s;
      if (t_rot > min_duration_s) min_duration_s = t_rot;
    }
  }

  // Dominant-axis nominal step frequency
  double nominal_hz = static_cast<double>(max_steps) / min_duration_s;
  if (nominal_hz < kMinStepRateHz) {
    nominal_hz = kMinStepRateHz;
  }

  // Compute limiting acceleration projected onto dominant-axis steps/s^2
  double accel_hz2 = 1e9;
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    const int64_t ds = next_steps[i] - planned_steps_[i];
    const double abs_s = static_cast<double>(ds >= 0 ? ds : -ds);
    if (abs_s > 0.0 && cfg_.accel_per_sec2[i] > 0.0) {
      const double axis_accel_steps = cfg_.accel_per_sec2[i] * cfg_.steps_per_unit[i];
      const double projected = axis_accel_steps * (static_cast<double>(max_steps) / abs_s);
      if (projected < accel_hz2) accel_hz2 = projected;
    }
  }
  if (accel_hz2 >= 1e8 || accel_hz2 <= 0.0) {
    accel_hz2 = 1000.0;
  }

  MotionBlock blk{};
  blk.type = BlockType::MOVE;
  blk.nominal_step_rate_hz = nominal_hz;
  blk.accel_steps_s2 = accel_hz2;
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    const bool axis_enabled = (steppers_[i] != nullptr && steppers_[i]->isEnabled());
    blk.target_pos[i] = axis_enabled ? target_pos[i] : planned_pos_[i];
    blk.target_steps[i] = next_steps[i];
  }

  if (!pushBlock(blk)) return false;

  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    planned_pos_[i] = blk.target_pos[i];
    planned_steps_[i] = blk.target_steps[i];
  }
  return true;
}

bool MotionEngine::enqueueDwell(uint32_t ms) {
  MotionBlock blk{};
  blk.type = BlockType::DWELL;
  blk.dwell_ms = ms;
  return pushBlock(blk);
}

bool MotionEngine::enqueueReleaseCoils() {
  MotionBlock blk{};
  blk.type = BlockType::RELEASE_COILS;
  return pushBlock(blk);
}

bool MotionEngine::enqueueHoldCoils() {
  MotionBlock blk{};
  blk.type = BlockType::HOLD_COILS;
  return pushBlock(blk);
}

void MotionEngine::setLogicalPosition(const double pos[AXIS_COUNT]) {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    planned_pos_[i] = pos[i];
    planned_steps_[i] = posToSteps(pos[i], cfg_.steps_per_unit[i]);
    if (steppers_[i]) {
      steppers_[i]->setStepCount(planned_steps_[i]);
    }
  }
}

void MotionEngine::holdAllNow() {
  if (state_ == MachineState::ESTOP) return;
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (steppers_[i] && steppers_[i]->isEnabled()) {
      steppers_[i]->hold();
    }
  }
}

void MotionEngine::releaseAllNow() {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (steppers_[i]) {
      steppers_[i]->release();
    }
  }
}

void MotionEngine::pause() {
  if (state_ == MachineState::RUN) {
    state_ = MachineState::PAUSE;
  }
}

void MotionEngine::resume(uint64_t now_us) {
  if (state_ == MachineState::PAUSE) {
    state_ = block_active_ || queue_count_ > 0 ? MachineState::RUN : MachineState::IDLE;
    next_step_us_ = now_us;
    last_activity_us_ = now_us;
  }
}

void MotionEngine::emergencyStop() {
  state_ = MachineState::ESTOP;
  block_active_ = false;
  queue_head_ = 0;
  queue_tail_ = 0;
  queue_count_ = 0;
  releaseAllNow();
  // Sync planned positions back to actual physical step counts
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    planned_steps_[i] = currentSteps(static_cast<AxisId>(i));
    planned_pos_[i] = currentPos(static_cast<AxisId>(i));
  }
}

bool MotionEngine::clearEstop() {
  if (state_ != MachineState::ESTOP) return true;
  state_ = MachineState::IDLE;
  return true;
}

void MotionEngine::computeStepInterval(uint32_t step_idx) {
  const double v_max = active_block_.nominal_step_rate_hz;
  const double v_min = (kMinStepRateHz < v_max) ? kMinStepRateHz : v_max;
  const double a = active_block_.accel_steps_s2;

  double v = v_max;
  if (step_idx < accel_steps_) {
    // v = sqrt(v_min^2 + 2 * a * s)
    v = sqrt(v_min * v_min + 2.0 * a * static_cast<double>(step_idx));
  } else if (step_idx >= decel_start_step_) {
    const uint32_t rem = (total_major_steps_ > step_idx) ? (total_major_steps_ - 1 - step_idx) : 0;
    v = sqrt(v_min * v_min + 2.0 * a * static_cast<double>(rem));
  }

  if (v > v_max) v = v_max;
  if (v < v_min) v = v_min;

  double interval_us = 1000000.0 / v;
  if (interval_us > kMaxIntervalUs) interval_us = kMaxIntervalUs;
  if (interval_us < 200.0) interval_us = 200.0;  // Safe lower guard for 28BYJ-48
  cur_step_interval_us_ = interval_us;
}

void MotionEngine::startNextBlock(uint64_t now_us) {
  while (!block_active_ && queue_count_ > 0) {
    if (!popBlock(active_block_)) return;

    if (active_block_.type == BlockType::RELEASE_COILS) {
      releaseAllNow();
      continue;
    }
    if (active_block_.type == BlockType::HOLD_COILS) {
      holdAllNow();
      continue;
    }
    if (active_block_.type == BlockType::DWELL) {
      block_active_ = true;
      state_ = MachineState::RUN;
      dwell_end_us_ = now_us + static_cast<uint64_t>(active_block_.dwell_ms) * 1000ULL;
      last_activity_us_ = now_us;
      return;
    }

    // BlockType::MOVE — initialize Bresenham DDA across all axes
    total_major_steps_ = 0;
    for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
      const int64_t cur = currentSteps(static_cast<AxisId>(i));
      const int64_t delta = active_block_.target_steps[i] - cur;
      step_dir_[i] = (delta > 0) ? 1 : ((delta < 0) ? -1 : 0);
      abs_delta_[i] = static_cast<uint32_t>(delta >= 0 ? delta : -delta);
      if (abs_delta_[i] > total_major_steps_) {
        total_major_steps_ = abs_delta_[i];
      }
    }

    if (total_major_steps_ == 0) {
      continue;
    }

    for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
      dda_err_[i] = static_cast<int64_t>(total_major_steps_ / 2);
    }

    // Trapezoidal / triangular acceleration ramp distances
    const double v_max = active_block_.nominal_step_rate_hz;
    const double v_min = (kMinStepRateHz < v_max) ? kMinStepRateHz : v_max;
    const double a = active_block_.accel_steps_s2;
    uint32_t ramp = 0;
    if (a > 0.0 && v_max > v_min) {
      ramp = static_cast<uint32_t>(ceil((v_max * v_max - v_min * v_min) / (2.0 * a)));
    }
    if (ramp * 2 > total_major_steps_) {
      ramp = total_major_steps_ / 2;
    }

    accel_steps_ = ramp;
    decel_start_step_ = total_major_steps_ - ramp;
    done_major_steps_ = 0;
    block_active_ = true;
    state_ = MachineState::RUN;
    computeStepInterval(0);
    next_step_us_ = now_us;
    last_activity_us_ = now_us;
    return;
  }

  if (!block_active_ && queue_count_ == 0 && state_ == MachineState::RUN) {
    state_ = MachineState::IDLE;
    last_activity_us_ = now_us;
  }
}

bool MotionEngine::tick(uint64_t now_us) {
  if (state_ == MachineState::ESTOP || state_ == MachineState::PAUSE) {
    return false;
  }

  if (!block_active_) {
    if (queue_count_ > 0) {
      startNextBlock(now_us);
    } else {
      // Auto-release coils after idle_release_ms to keep 28BYJ-48 cool
      if (cfg_.idle_release_ms > 0 && anyEnergized()) {
        const uint64_t elapsed_us = (now_us >= last_activity_us_) ? (now_us - last_activity_us_) : 0;
        if (elapsed_us >= static_cast<uint64_t>(cfg_.idle_release_ms) * 1000ULL) {
          releaseAllNow();
        }
      }
      return false;
    }
  }

  if (!block_active_) return false;

  if (active_block_.type == BlockType::DWELL) {
    if (now_us >= dwell_end_us_) {
      block_active_ = false;
      last_activity_us_ = now_us;
      startNextBlock(now_us);
    }
    return false;
  }

  // BlockType::MOVE — emit coordinated step pulse when scheduled time arrives
  if (now_us < next_step_us_) {
    return false;
  }

  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (abs_delta_[i] == 0) continue;
    dda_err_[i] -= static_cast<int64_t>(abs_delta_[i]);
    if (dda_err_[i] < 0) {
      dda_err_[i] += static_cast<int64_t>(total_major_steps_);
      if (steppers_[i]) {
        steppers_[i]->step(step_dir_[i]);
      }
    }
  }

  done_major_steps_++;
  last_activity_us_ = now_us;

  if (done_major_steps_ >= total_major_steps_) {
    block_active_ = false;
    startNextBlock(now_us);
  } else {
    computeStepInterval(done_major_steps_);
    next_step_us_ = now_us + static_cast<uint64_t>(llround(cur_step_interval_us_));
  }

  return true;
}

const char* MotionEngine::stateName() const {
  switch (state_) {
    case MachineState::IDLE:  return "IDLE";
    case MachineState::RUN:   return "RUN";
    case MachineState::PAUSE: return "PAUSE";
    case MachineState::HOME:  return "HOME";
    case MachineState::ESTOP: return "ESTOP";
  }
  return "UNKNOWN";
}

bool MotionEngine::anyEnergized() const {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (steppers_[i] && steppers_[i]->isEnergized()) return true;
  }
  return false;
}

int64_t MotionEngine::currentSteps(AxisId axis) const {
  if (!steppers_[axis]) return 0;
  return steppers_[axis]->stepCount();
}

double MotionEngine::currentPos(AxisId axis) const {
  const double spu = cfg_.steps_per_unit[axis];
  if (spu <= 0.0) return 0.0;
  return static_cast<double>(currentSteps(axis)) / spu;
}
