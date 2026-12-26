#pragma once

#include <stdint.h>
#include "config.h"
#include "stepper_28byj.h"

enum class MachineState : uint8_t {
  IDLE = 0,
  RUN,
  PAUSE,
  HOME,
  ESTOP
};

enum class BlockType : uint8_t {
  MOVE = 0,
  DWELL,
  RELEASE_COILS,
  HOLD_COILS
};

struct MotionBlock {
  BlockType type = BlockType::MOVE;
  int64_t   target_steps[AXIS_COUNT] = {0, 0, 0};
  double    target_pos[AXIS_COUNT]   = {0.0, 0.0, 0.0};
  double    nominal_step_rate_hz     = 0.0;  // Dominant-axis peak step frequency (steps/s)
  double    accel_steps_s2           = 0.0;  // Dominant-axis acceleration (steps/s^2)
  uint32_t  dwell_ms                 = 0;
};

class MotionEngine {
 public:
  void begin(const MachineConfig& cfg, Stepper28BYJ* steppers[AXIS_COUNT], uint64_t now_us);

  void applyConfig(const MachineConfig& cfg);
  const MachineConfig& config() const { return cfg_; }

  // Queue operations (return false if queue full or machine in ESTOP)
  bool enqueueMove(const double target_pos[AXIS_COUNT], double feed_mm_min, double spindle_rpm, bool rapid);
  bool enqueueDwell(uint32_t ms);
  bool enqueueReleaseCoils();
  bool enqueueHoldCoils();

  // Immediate / non-queued state & coordinate operations
  void setLogicalPosition(const double pos[AXIS_COUNT]);
  void holdAllNow();
  void releaseAllNow();

  void pause();              // Feed-hold (!)
  void resume(uint64_t now_us); // Cycle resume (~)
  void emergencyStop();      // Immediate halt + flush + de-energize (M112)
  bool clearEstop();         // Recover from ESTOP to IDLE (M999)

  // Call as frequently as possible from ESP32 loop() (or timer/test loop).
  // Returns true if a step pulse was emitted on this tick.
  bool tick(uint64_t now_us);

  // Status & telemetry
  MachineState state() const { return state_; }
  const char*  stateName() const;
  bool         isBusy() const { return block_active_ || queue_count_ > 0; }
  uint8_t      queueUsed() const { return queue_count_; }
  uint8_t      queueFree() const { return MOTION_QUEUE_CAPACITY - queue_count_; }
  bool         anyEnergized() const;

  // Current real-time position (engineering units: A=deg, X=mm, Y=mm)
  double  currentPos(AxisId axis) const;
  int64_t currentSteps(AxisId axis) const;

  // Planned end-of-queue logical position (for incremental G91 chaining!)
  double  plannedPos(AxisId axis) const { return planned_pos_[axis]; }

 private:
  bool pushBlock(const MotionBlock& blk);
  bool popBlock(MotionBlock& out);
  void startNextBlock(uint64_t now_us);
  void computeStepInterval(uint32_t step_idx);

  MachineConfig cfg_{};
  Stepper28BYJ* steppers_[AXIS_COUNT] = {nullptr, nullptr, nullptr};
  MachineState  state_ = MachineState::IDLE;

  // Ring buffer queue
  MotionBlock queue_[MOTION_QUEUE_CAPACITY];
  uint8_t     queue_head_  = 0;
  uint8_t     queue_tail_  = 0;
  uint8_t     queue_count_ = 0;

  // Planned end-of-queue position (double precision prevents cumulative drift!)
  double  planned_pos_[AXIS_COUNT]   = {0.0, 0.0, 0.0};
  int64_t planned_steps_[AXIS_COUNT] = {0, 0, 0};

  // Active block execution state (Bresenham DDA + trapezoidal ramp)
  bool        block_active_    = false;
  MotionBlock active_block_{};
  uint64_t    dwell_end_us_    = 0;
  uint64_t    next_step_us_    = 0;
  uint64_t    last_activity_us_ = 0;

  uint32_t    total_major_steps_ = 0;
  uint32_t    done_major_steps_  = 0;
  uint32_t    accel_steps_       = 0;
  uint32_t    decel_start_step_  = 0;
  double      cur_step_interval_us_ = 2000.0;

  int8_t      step_dir_[AXIS_COUNT] = {0, 0, 0};
  uint32_t    abs_delta_[AXIS_COUNT] = {0, 0, 0};
  int64_t     dda_err_[AXIS_COUNT] = {0, 0, 0};
};
