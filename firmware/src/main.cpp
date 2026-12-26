#include <Arduino.h>

#include "config.h"
#include "motion_engine.h"
#include "protocol.h"
#include "stepper_28byj.h"
#include "storage.h"

namespace {

Stepper28BYJ    g_stepper_a;
Stepper28BYJ    g_stepper_x;
Stepper28BYJ    g_stepper_y;
Stepper28BYJ*   g_steppers[AXIS_COUNT] = {&g_stepper_a, &g_stepper_x, &g_stepper_y};

MotionEngine    g_engine;
ProtocolHandler g_protocol;

void serialWriteLine(const char* line) {
  Serial.println(line);
}

bool readEndstop(AxisId axis) {
#if WNR1_USE_ENDSTOPS
  if (axis == AXIS_X && PIN_X_ENDSTOP >= 0) {
    return digitalRead(PIN_X_ENDSTOP) == LOW;
  }
  if (axis == AXIS_A && PIN_A_INDEX >= 0) {
    return digitalRead(PIN_A_INDEX) == LOW;
  }
#else
  (void)axis;
#endif
  return false;
}

void updateStatusLed(uint32_t now_ms) {
  if (PIN_STATUS_LED < 0) return;
  switch (g_engine.state()) {
    case MachineState::IDLE:
      digitalWrite(PIN_STATUS_LED, LOW);
      break;
    case MachineState::RUN:
    case MachineState::HOME:
      digitalWrite(PIN_STATUS_LED, HIGH);
      break;
    case MachineState::PAUSE:
      digitalWrite(PIN_STATUS_LED, ((now_ms / 500) % 2) ? HIGH : LOW);
      break;
    case MachineState::ESTOP:
      digitalWrite(PIN_STATUS_LED, ((now_ms / 120) % 2) ? HIGH : LOW);
      break;
  }
}

void pollHardwareEstop() {
#if WNR1_USE_ENDSTOPS
  if (PIN_ESTOP >= 0 && digitalRead(PIN_ESTOP) == LOW) {
    if (g_engine.state() != MachineState::ESTOP) {
      g_engine.emergencyStop();
      Serial.println("event ESTOP_HW");
    }
  }
#endif
}

}  // namespace

void setup() {
  Serial.begin(WNR1_SERIAL_BAUD);
  // Wait briefly for USB-UART bridge on NodeMCU-32S (CP2102 / CH340)
  delay(200);

  if (PIN_STATUS_LED >= 0) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
  }

#if WNR1_USE_ENDSTOPS
  if (PIN_X_ENDSTOP >= 0) pinMode(PIN_X_ENDSTOP, INPUT_PULLUP);
  if (PIN_A_INDEX >= 0)   pinMode(PIN_A_INDEX, INPUT_PULLUP);
  if (PIN_ESTOP >= 0)     pinMode(PIN_ESTOP, INPUT_PULLUP);
#endif

  g_stepper_a.begin(PIN_A_IN1, PIN_A_IN2, PIN_A_IN3, PIN_A_IN4, true);
  g_stepper_x.begin(PIN_X_IN1, PIN_X_IN2, PIN_X_IN3, PIN_X_IN4, true);
  g_stepper_y.begin(PIN_Y_IN1, PIN_Y_IN2, PIN_Y_IN3, PIN_Y_IN4, WNR1_ENABLE_Y_AXIS != 0);

  MachineConfig cfg = MachineConfig::defaults();
  wnr1_storage::loadConfig(cfg);

  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
  g_engine.begin(cfg, g_steppers, now_us);
  g_protocol.begin(&g_engine,
                   serialWriteLine,
                   wnr1_storage::saveConfig,
                   wnr1_storage::loadConfig,
                   readEndstop);

  Serial.printf("ready WNR1 fw=%s board=%s\n", WNR1_FW_VERSION, WNR1_BOARD_NAME);
}

void loop() {
  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());

  pollHardwareEstop();

  // Drain incoming serial bytes (non-blocking)
  while (Serial.available() > 0) {
    const int b = Serial.read();
    if (b >= 0) {
      g_protocol.onChar(static_cast<char>(b), now_us);
    }
  }

  // Emit coordinated step pulses when due
  g_engine.tick(now_us);

  // Flush deferred replies (e.g., M400 wait-for-idle)
  g_protocol.poll(now_us);

  // Update NodeMCU-32S onboard LED
  updateStatusLed(static_cast<uint32_t>(now_us / 1000ULL));
}
