#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "config.h"
#include "motion_engine.h"
#include "protocol.h"
#include "stepper_28byj.h"
#include "storage.h"

namespace {

uint8_t g_pins[64] = {0};
std::vector<std::string> g_out;

void mockPinWrite(uint8_t pin, uint8_t level) {
  if (pin < 64) g_pins[pin] = level;
}

void mockSerialWrite(const char* line) {
  g_out.emplace_back(line);
}

bool mockSave(const MachineConfig& cfg) {
  (void)cfg;
  return true;
}

bool mockLoad(MachineConfig& cfg) {
  cfg = MachineConfig::defaults();
  return true;
}

void runUntilIdle(MotionEngine& eng, ProtocolHandler& proto, uint64_t& now_us) {
  int guard = 0;
  while (eng.isBusy() && guard < 2000000) {
    now_us += 250;  // 250 us virtual clock step
    eng.tick(now_us);
    proto.poll(now_us);
    ++guard;
  }
  assert(!eng.isBusy());
}

void testStepperSequencer() {
  Stepper28BYJ m;
  m.begin(16, 17, 18, 19, true, mockPinWrite);
  assert(!m.isEnergized());
  assert(g_pins[16] == 0 && g_pins[17] == 0 && g_pins[18] == 0 && g_pins[19] == 0);

  // 8 half-steps forward should return to phase 0 and stepCount == 8
  for (int i = 0; i < 8; ++i) m.step(+1);
  assert(m.stepCount() == 8);
  assert(m.phaseIndex() == 0);
  assert(m.isEnergized());

  // 8 half-steps backward returns to 0
  for (int i = 0; i < 8; ++i) m.step(-1);
  assert(m.stepCount() == 0);
  assert(m.phaseIndex() == 0);

  // Release drops all coils LOW
  m.release();
  assert(!m.isEnergized());
  assert(g_pins[16] == 0 && g_pins[17] == 0 && g_pins[18] == 0 && g_pins[19] == 0);

  // Full-step dual-coil mode always energizes exactly 2 coils
  m.setStepMode(STEP_MODE_FULL);
  for (int i = 0; i < 4; ++i) {
    m.step(+1);
    const uint8_t mask = m.activeCoilMask();
    const int bits = ((mask >> 0) & 1) + ((mask >> 1) & 1) + ((mask >> 2) & 1) + ((mask >> 3) & 1);
    assert(bits == 2);
  }
  assert(m.stepCount() == 4);
  printf("[PASS] testStepperSequencer\n");
}

void testBobbinCoordinatedMoveAndZeroDrift() {
  Stepper28BYJ sa, sx, sy;
  sa.begin(16, 17, 18, 19, true, mockPinWrite);
  sx.begin(25, 26, 27, 32, true, mockPinWrite);
  sy.begin(33, 21, 22, 23, false, mockPinWrite);
  Stepper28BYJ* arr[AXIS_COUNT] = {&sa, &sx, &sy};

  MotionEngine eng;
  ProtocolHandler proto;
  uint64_t now_us = 0;
  MachineConfig cfg = MachineConfig::defaults();
  eng.begin(cfg, arr, now_us);
  proto.begin(&eng, mockSerialWrite, mockSave, mockLoad);

  g_out.clear();
  // Coordinated bobbin pass: 10 full turns (3600 deg) while advancing X by 2.50 mm (0.25 mm wire)
  proto.processLine("G90", now_us);
  proto.processLine("G1 A3600 X2.5 S10 F15", now_us);
  proto.processLine("M400", now_us);
  runUntilIdle(eng, proto, now_us);

  const int64_t exp_a = llround(3600.0 * cfg.steps_per_unit[AXIS_A]);
  const int64_t exp_x = llround(2.5 * cfg.steps_per_unit[AXIS_X]);
  assert(eng.currentSteps(AXIS_A) == exp_a);
  assert(eng.currentSteps(AXIS_X) == exp_x);
  assert(fabs(eng.currentPos(AXIS_A) - 3600.0) < 0.05);
  assert(fabs(eng.currentPos(AXIS_X) - 2.5) < 0.002);

  // Fractional step drift test: 100 consecutive G91 incremental 360 deg turns
  proto.processLine("G92 A0 X0", now_us);
  proto.processLine("G91", now_us);
  for (int i = 0; i < 100; ++i) {
    proto.processLine("G1 A360 S12", now_us);
    if (eng.queueFree() < 4) {
      runUntilIdle(eng, proto, now_us);
    }
  }
  runUntilIdle(eng, proto, now_us);
  const int64_t exp_100 = llround(36000.0 * cfg.steps_per_unit[AXIS_A]);
  assert(eng.currentSteps(AXIS_A) == exp_100);
  printf("[PASS] testBobbinCoordinatedMoveAndZeroDrift (100 turns = %lld steps exact)\n",
         static_cast<long long>(exp_100));
}

void testStatorNeedleCycleAndRealtimeControl() {
  Stepper28BYJ sa, sx, sy;
  sa.begin(16, 17, 18, 19, true, mockPinWrite);
  sx.begin(25, 26, 27, 32, true, mockPinWrite);
  sy.begin(33, 21, 22, 23, false, mockPinWrite);
  Stepper28BYJ* arr[AXIS_COUNT] = {&sa, &sx, &sy};

  MotionEngine eng;
  ProtocolHandler proto;
  uint64_t now_us = 0;
  eng.begin(MachineConfig::defaults(), arr, now_us);
  proto.begin(&eng, mockSerialWrite, mockSave, mockLoad);

  // Switch leadscrew pitch to M12 (1.75 mm/rev) via M93
  g_out.clear();
  proto.processLine("M93 P1.75", now_us);
  assert(fabs(eng.config().leadscrew_pitch_mm - 1.75) < 1e-9);
  assert(fabs(eng.config().steps_per_unit[AXIS_X] - (DEFAULT_STEPS_PER_REV_HALF / 1.75)) < 1e-6);

  // One full stator needle-winding turn around a 9-tooth stator (40 deg pitch, 10 mm plunge)
  proto.processLine("G90", now_us);
  proto.processLine("G1 X10 F18", now_us);   // 1. Plunge through Slot L
  proto.processLine("G1 A40 S10", now_us);   // 2. Swing rear end-turn
  proto.processLine("G1 X0 F18", now_us);    // 3. Retract through Slot R
  proto.processLine("G1 A0 S10", now_us);    // 4. Swing front end-turn

  // Test real-time Pause (!) and Resume (~) mid-move
  for (int i = 0; i < 200; ++i) {
    now_us += 250;
    eng.tick(now_us);
  }
  proto.onChar('!', now_us);
  assert(eng.state() == MachineState::PAUSE);
  const int64_t paused_x = eng.currentSteps(AXIS_X);
  for (int i = 0; i < 500; ++i) {
    now_us += 250;
    eng.tick(now_us);
  }
  assert(eng.currentSteps(AXIS_X) == paused_x);  // Did not move while paused!

  proto.onChar('~', now_us);
  assert(eng.state() == MachineState::RUN);
  runUntilIdle(eng, proto, now_us);
  assert(eng.currentSteps(AXIS_A) == 0);
  assert(eng.currentSteps(AXIS_X) == 0);

  // Test E-stop (Ctrl-X) and M999 recovery
  proto.processLine("G1 X5 F15", now_us);
  proto.onChar(0x18, now_us);
  assert(eng.state() == MachineState::ESTOP);
  assert(!eng.anyEnergized());
  g_out.clear();
  proto.processLine("G1 X1", now_us);
  assert(!g_out.empty() && g_out.back().rfind("err ESTOP_ACTIVE", 0) == 0);
  proto.processLine("M999", now_us);
  assert(eng.state() == MachineState::IDLE);

  // Test real-time status query (?)
  g_out.clear();
  proto.onChar('?', now_us);
  assert(!g_out.empty() && g_out.back().rfind("status state=IDLE", 0) == 0);
  printf("[PASS] testStatorNeedleCycleAndRealtimeControl\n");
}

}  // namespace

int main() {
  testStepperSequencer();
  testBobbinCoordinatedMoveAndZeroDrift();
  testStatorNeedleCycleAndRealtimeControl();
  printf("ALL WNR1 FIRMWARE HOST TESTS PASSED!\n");
  return 0;
}
