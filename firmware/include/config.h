#pragma once

#include <stdint.h>

// ============================================================================
// WNR1 Firmware Configuration — NodeMCU-32S (ESP-WROOM-32)
// ============================================================================

#ifndef WNR1_FW_VERSION
#define WNR1_FW_VERSION "1.0.0"
#endif

#define WNR1_BOARD_NAME "NODEMCU-32S"
#define WNR1_SERIAL_BAUD 115200

// Number of supported logical axes: 0 = A (spindle), 1 = X (traverse/needle), 2 = Y (optional radial)
enum AxisId : uint8_t {
  AXIS_A = 0,
  AXIS_X = 1,
  AXIS_Y = 2,
  AXIS_COUNT = 3
};

// Set to 1 if a 3rd 28BYJ-48 + ULN2003 is connected for motorized Y-axis.
// Default 0 matches V1 2-stepper prototype (A + X motorized, Y manual slide).
#ifndef WNR1_ENABLE_Y_AXIS
#define WNR1_ENABLE_Y_AXIS 0
#endif

// ============================================================================
// NodeMCU-32S GPIO Pin Mapping (all boot-safe, non-strapping, output-capable)
// ============================================================================

// Axis A — Spindle / Stator Indexer (ULN2003 #1)
constexpr uint8_t PIN_A_IN1 = 16;
constexpr uint8_t PIN_A_IN2 = 17;
constexpr uint8_t PIN_A_IN3 = 18;
constexpr uint8_t PIN_A_IN4 = 19;

// Axis X — Axial Traverse / Needle Plunge (ULN2003 #2)
constexpr uint8_t PIN_X_IN1 = 25;
constexpr uint8_t PIN_X_IN2 = 26;
constexpr uint8_t PIN_X_IN3 = 27;
constexpr uint8_t PIN_X_IN4 = 32;

// Axis Y — Optional Motorized Radial Feed (ULN2003 #3, active when WNR1_ENABLE_Y_AXIS=1)
constexpr uint8_t PIN_Y_IN1 = 33;
constexpr uint8_t PIN_Y_IN2 = 21;
constexpr uint8_t PIN_Y_IN3 = 22;
constexpr uint8_t PIN_Y_IN4 = 23;

// Optional Switches (Active-LOW to GND using internal INPUT_PULLUP)
// Set to -1 to disable hardware polling if switches are not wired yet.
#ifndef WNR1_USE_ENDSTOPS
#define WNR1_USE_ENDSTOPS 0
#endif
constexpr int8_t PIN_X_ENDSTOP = 13;  // Optional X-axis home limit switch
constexpr int8_t PIN_A_INDEX   = 14;  // Optional A-axis spindle index (Hall/opto)
constexpr int8_t PIN_ESTOP     = 4;   // Optional physical E-stop switch (NC/NO)

// Onboard blue status LED on NodeMCU-32S
constexpr int8_t PIN_STATUS_LED = 2;

// ============================================================================
// Mechanical & Stepper Defaults (Runtime-configurable via M92/M93/M203/M204/M205)
// ============================================================================

// Exact 28BYJ-48 63.68395:1 gearbox half-steps per output shaft revolution:
// 64 * (32/9 * 22/11 * 26/9 * 31/10) = 4075.7728395 half-steps/rev
constexpr double DEFAULT_STEPS_PER_REV_HALF = 4075.7728395;
constexpr double DEFAULT_STEPS_PER_REV_FULL = 2037.8864198;

// Provisional M10 DIN 933 leadscrew pitch (1.50 mm/rev).
// Update at runtime via `M93 P1.25` (M8), `M93 P1.5` (M10), or `M93 P1.75` (M12) + `M500`.
constexpr double DEFAULT_LEADSCREW_PITCH_MM = 1.50;

// Safe default speed limits for 5 V unipolar 28BYJ-48 (~12 RPM reliable max)
constexpr double DEFAULT_MAX_A_RPM      = 12.0;   // 72 deg/s
constexpr double DEFAULT_MAX_X_MM_MIN   = 18.0;   // 12 RPM * 1.5 mm/rev = 18 mm/min (0.30 mm/s)
constexpr double DEFAULT_MAX_Y_MM_MIN   = 18.0;

// Gentle accelerations to prevent 28BYJ-48 stalls on reversals
constexpr double DEFAULT_ACCEL_A_DEG_S2 = 180.0;  // 0 -> 72 deg/s in 0.4 s
constexpr double DEFAULT_ACCEL_X_MM_S2  = 4.0;    // 0 -> 0.30 mm/s in 0.075 s
constexpr double DEFAULT_ACCEL_Y_MM_S2  = 4.0;

// Default modal speeds when F or S is omitted in G1
constexpr double DEFAULT_FEED_MM_MIN    = 15.0;
constexpr double DEFAULT_SPINDLE_RPM    = 10.0;

// Motion buffer & serial limits
constexpr uint8_t  MOTION_QUEUE_CAPACITY = 64;
constexpr uint16_t SERIAL_LINE_MAX_LEN   = 160;

// Default auto-idle coil release timeout in ms (0 = keep energized until M84/M18)
constexpr uint32_t DEFAULT_IDLE_RELEASE_MS = 5000;

enum StepMode : uint8_t {
  STEP_MODE_HALF = 0,  // 8-phase half-step (smooth, ~4075.77 steps/rev)
  STEP_MODE_FULL = 1   // 4-phase dual-coil full-step (higher torque, ~2037.89 steps/rev)
};

struct MachineConfig {
  double   steps_per_unit[AXIS_COUNT];  // A: steps/deg, X: steps/mm, Y: steps/mm
  double   max_rate_per_sec[AXIS_COUNT];// A: deg/s,     X: mm/s,     Y: mm/s
  double   accel_per_sec2[AXIS_COUNT];  // A: deg/s^2,   X: mm/s^2,   Y: mm/s^2
  double   leadscrew_pitch_mm;          // Stored for M93 / M503 convenience
  double   motor_steps_per_rev;         // Stored for M93 / M503 convenience
  uint8_t  step_mode;                   // StepMode (0 = half, 1 = full)
  bool     invert_dir[AXIS_COUNT];      // Flip logical direction per axis
  uint32_t idle_release_ms;             // Auto de-energize coils after idle (0 = disabled)

  static MachineConfig defaults() {
    MachineConfig c{};
    c.step_mode = STEP_MODE_HALF;
    c.motor_steps_per_rev = DEFAULT_STEPS_PER_REV_HALF;
    c.leadscrew_pitch_mm = DEFAULT_LEADSCREW_PITCH_MM;
    c.steps_per_unit[AXIS_A] = c.motor_steps_per_rev / 360.0;
    c.steps_per_unit[AXIS_X] = c.motor_steps_per_rev / c.leadscrew_pitch_mm;
    c.steps_per_unit[AXIS_Y] = c.motor_steps_per_rev / c.leadscrew_pitch_mm;
    c.max_rate_per_sec[AXIS_A] = (DEFAULT_MAX_A_RPM * 360.0) / 60.0;
    c.max_rate_per_sec[AXIS_X] = DEFAULT_MAX_X_MM_MIN / 60.0;
    c.max_rate_per_sec[AXIS_Y] = DEFAULT_MAX_Y_MM_MIN / 60.0;
    c.accel_per_sec2[AXIS_A] = DEFAULT_ACCEL_A_DEG_S2;
    c.accel_per_sec2[AXIS_X] = DEFAULT_ACCEL_X_MM_S2;
    c.accel_per_sec2[AXIS_Y] = DEFAULT_ACCEL_Y_MM_S2;
    c.invert_dir[AXIS_A] = false;
    c.invert_dir[AXIS_X] = false;
    c.invert_dir[AXIS_Y] = false;
    c.idle_release_ms = DEFAULT_IDLE_RELEASE_MS;
    return c;
  }
};
