#include "protocol.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void ProtocolHandler::begin(MotionEngine* engine,
                            SerialWriteLineFn write_line,
                            ConfigSaveFn save_fn,
                            ConfigLoadFn load_fn,
                            EndstopReadFn endstop_fn) {
  engine_ = engine;
  write_line_ = write_line;
  save_fn_ = save_fn;
  load_fn_ = load_fn;
  endstop_fn_ = endstop_fn;
  line_len_ = 0;
  line_overflow_ = false;
  absolute_mode_ = true;
  modal_feed_mm_min_ = DEFAULT_FEED_MM_MIN;
  modal_spindle_rpm_ = DEFAULT_SPINDLE_RPM;
  waiting_m400_ = false;
}

void ProtocolHandler::emit(const char* line) {
  if (write_line_ && line) {
    write_line_(line);
  }
}

void ProtocolHandler::emitOk() {
  char buf[48];
  snprintf(buf, sizeof(buf), "ok q=%u", static_cast<unsigned>(engine_->queueFree()));
  emit(buf);
}

void ProtocolHandler::emitErr(const char* code, const char* msg) {
  char buf[160];
  snprintf(buf, sizeof(buf), "err %s %s", code, msg);
  emit(buf);
}

void ProtocolHandler::emitStatus() {
  const bool lim_a = endstop_fn_ ? endstop_fn_(AXIS_A) : false;
  const bool lim_x = endstop_fn_ ? endstop_fn_(AXIS_X) : false;
  char lim_str[8] = "-";
  if (lim_a && lim_x) {
    strcpy(lim_str, "AX");
  } else if (lim_a) {
    strcpy(lim_str, "A");
  } else if (lim_x) {
    strcpy(lim_str, "X");
  }

  char buf[192];
  snprintf(buf, sizeof(buf),
           "status state=%s A=%.3f X=%.3f Y=%.3f q=%u/%u mode=%s hold=%u lim=%s",
           engine_->stateName(),
           engine_->currentPos(AXIS_A),
           engine_->currentPos(AXIS_X),
           engine_->currentPos(AXIS_Y),
           static_cast<unsigned>(engine_->queueUsed()),
           static_cast<unsigned>(MOTION_QUEUE_CAPACITY),
           absolute_mode_ ? "ABS" : "REL",
           engine_->anyEnergized() ? 1u : 0u,
           lim_str);
  emit(buf);
}

void ProtocolHandler::emitPos() {
  char buf[192];
  snprintf(buf, sizeof(buf),
           "pos A=%.3f X=%.3f Y=%.3f stepsA=%lld stepsX=%lld stepsY=%lld",
           engine_->currentPos(AXIS_A),
           engine_->currentPos(AXIS_X),
           engine_->currentPos(AXIS_Y),
           static_cast<long long>(engine_->currentSteps(AXIS_A)),
           static_cast<long long>(engine_->currentSteps(AXIS_X)),
           static_cast<long long>(engine_->currentSteps(AXIS_Y)));
  emit(buf);
}

void ProtocolHandler::emitInfo() {
  char buf[160];
  snprintf(buf, sizeof(buf),
           "info name=WNR1 fw=%s board=%s axes=%s queue=%u baud=%u",
           WNR1_FW_VERSION,
           WNR1_BOARD_NAME,
           WNR1_ENABLE_Y_AXIS ? "AXY" : "AX",
           static_cast<unsigned>(MOTION_QUEUE_CAPACITY),
           static_cast<unsigned>(WNR1_SERIAL_BAUD));
  emit(buf);
}

void ProtocolHandler::emitConfig() {
  const MachineConfig& c = engine_->config();
  char buf[192];
  snprintf(buf, sizeof(buf),
           "cfg M92 A=%.6f X=%.6f Y=%.6f",
           c.steps_per_unit[AXIS_A], c.steps_per_unit[AXIS_X], c.steps_per_unit[AXIS_Y]);
  emit(buf);
  snprintf(buf, sizeof(buf),
           "cfg M93 P=%.4f R=%.4f",
           c.leadscrew_pitch_mm, c.motor_steps_per_rev);
  emit(buf);
  snprintf(buf, sizeof(buf),
           "cfg M203 A_rpm=%.2f X_mm_min=%.2f Y_mm_min=%.2f",
           (c.max_rate_per_sec[AXIS_A] * 60.0) / 360.0,
           c.max_rate_per_sec[AXIS_X] * 60.0,
           c.max_rate_per_sec[AXIS_Y] * 60.0);
  emit(buf);
  snprintf(buf, sizeof(buf),
           "cfg M204 A_deg_s2=%.2f X_mm_s2=%.2f Y_mm_s2=%.2f",
           c.accel_per_sec2[AXIS_A], c.accel_per_sec2[AXIS_X], c.accel_per_sec2[AXIS_Y]);
  emit(buf);
  snprintf(buf, sizeof(buf),
           "cfg M205 mode=%u invA=%u invX=%u invY=%u idle_ms=%lu",
           static_cast<unsigned>(c.step_mode),
           c.invert_dir[AXIS_A] ? 1u : 0u,
           c.invert_dir[AXIS_X] ? 1u : 0u,
           c.invert_dir[AXIS_Y] ? 1u : 0u,
           static_cast<unsigned long>(c.idle_release_ms));
  emit(buf);
}

void ProtocolHandler::onChar(char c, uint64_t now_us) {
  // Single-character immediate real-time commands (bypass line buffer & motion queue)
  if (c == '?') {
    emitStatus();
    return;
  }
  if (c == '!') {
    engine_->pause();
    emit("event PAUSED");
    return;
  }
  if (c == '~') {
    engine_->resume(now_us);
    emit("event RESUMED");
    return;
  }
  if (c == 0x18) {  // Ctrl-X immediate E-Stop
    engine_->emergencyStop();
    waiting_m400_ = false;
    emit("event ESTOP");
    return;
  }

  if (c == '\r' || c == '\n') {
    if (line_overflow_) {
      line_len_ = 0;
      line_overflow_ = false;
      emitErr("LINE_TOO_LONG", "command exceeded buffer length");
      return;
    }
    if (line_len_ > 0) {
      line_buf_[line_len_] = '\0';
      processLine(line_buf_, now_us);
      line_len_ = 0;
    }
    return;
  }

  if (line_len_ + 1 < SERIAL_LINE_MAX_LEN) {
    line_buf_[line_len_++] = c;
  } else {
    line_overflow_ = true;
  }
}

void ProtocolHandler::poll(uint64_t now_us) {
  (void)now_us;
  if (waiting_m400_ && !engine_->isBusy()) {
    waiting_m400_ = false;
    emitOk();
  }
}

bool ProtocolHandler::parseParam(const char* args, char letter, double& out_val) {
  const char target = static_cast<char>(toupper(static_cast<unsigned char>(letter)));
  const char* p = args;
  while (*p) {
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) break;

    const char c0 = static_cast<char>(toupper(static_cast<unsigned char>(*p)));
    const char c1 = *(p + 1);
    // Match single-letter token followed by numeric value (optional sign/digit/dot)
    if (c0 == target && (isdigit(static_cast<unsigned char>(c1)) || c1 == '-' || c1 == '+' || c1 == '.')) {
      char* endp = nullptr;
      out_val = strtod(p + 1, &endp);
      if (endp != p + 1) return true;
    }
    // Skip to next whitespace token
    while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
  }
  return false;
}

bool ProtocolHandler::parseParam2(const char* args, char l1, char l2, double& out_val) {
  const char t1 = static_cast<char>(toupper(static_cast<unsigned char>(l1)));
  const char t2 = static_cast<char>(toupper(static_cast<unsigned char>(l2)));
  const char* p = args;
  while (*p) {
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) break;
    if (toupper(static_cast<unsigned char>(p[0])) == t1 &&
        toupper(static_cast<unsigned char>(p[1])) == t2) {
      char* endp = nullptr;
      out_val = strtod(p + 2, &endp);
      if (endp != p + 2) return true;
    }
    while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
  }
  return false;
}

bool ProtocolHandler::hasFlag(const char* args, char letter) {
  const char target = static_cast<char>(toupper(static_cast<unsigned char>(letter)));
  const char* p = args;
  while (*p) {
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) break;
    if (toupper(static_cast<unsigned char>(*p)) == target &&
        (*(p + 1) == '\0' || isspace(static_cast<unsigned char>(*(p + 1))))) {
      return true;
    }
    while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
  }
  return false;
}

void ProtocolHandler::processLine(const char* raw_line, uint64_t now_us) {
  if (!raw_line) return;

  // Copy and strip ';' comments and leading/trailing whitespace
  char clean[SERIAL_LINE_MAX_LEN];
  size_t i = 0;
  while (raw_line[i] && raw_line[i] != ';' && i + 1 < sizeof(clean)) {
    clean[i] = raw_line[i];
    ++i;
  }
  clean[i] = '\0';

  char* p = clean;
  while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
  size_t len = strlen(p);
  while (len > 0 && isspace(static_cast<unsigned char>(p[len - 1]))) {
    p[--len] = '\0';
  }
  if (len == 0) return;

  // Allow real-time characters when passed via processLine() directly
  if (len == 1) {
    if (p[0] == '?') { emitStatus(); return; }
    if (p[0] == '!') { engine_->pause(); emit("event PAUSED"); return; }
    if (p[0] == '~') { engine_->resume(now_us); emit("event RESUMED"); return; }
  }

  const char cmd_letter = static_cast<char>(toupper(static_cast<unsigned char>(p[0])));
  char* endp = nullptr;
  const long code = strtol(p + 1, &endp, 10);
  if (endp == p + 1) {
    emitErr("BAD_CMD", "expected G<code> or M<code>");
    return;
  }

  if (cmd_letter == 'G') {
    handleGCode(static_cast<int>(code), endp, now_us);
  } else if (cmd_letter == 'M') {
    handleMCode(static_cast<int>(code), endp, now_us);
  } else {
    emitErr("BAD_CMD", "unsupported command prefix");
  }
}

void ProtocolHandler::handleGCode(int code, const char* args, uint64_t now_us) {
  (void)now_us;

  if (engine_->state() == MachineState::ESTOP) {
    emitErr("ESTOP_ACTIVE", "send M999 to clear ESTOP");
    return;
  }

  switch (code) {
    case 0:
    case 1: {
      const bool rapid = (code == 0);
      double target[AXIS_COUNT] = {
          engine_->plannedPos(AXIS_A),
          engine_->plannedPos(AXIS_X),
          engine_->plannedPos(AXIS_Y),
      };

      double val = 0.0;
      if (parseParam(args, 'A', val)) {
        target[AXIS_A] = absolute_mode_ ? val : (target[AXIS_A] + val);
      }
      if (parseParam(args, 'X', val)) {
        target[AXIS_X] = absolute_mode_ ? val : (target[AXIS_X] + val);
      }
      if (parseParam(args, 'Y', val)) {
        target[AXIS_Y] = absolute_mode_ ? val : (target[AXIS_Y] + val);
      }
      if (!rapid) {
        if (parseParam(args, 'F', val)) {
          if (val <= 0.0) { emitErr("BAD_PARAM", "F must be > 0"); return; }
          modal_feed_mm_min_ = val;
        }
        if (parseParam(args, 'S', val)) {
          if (val <= 0.0) { emitErr("BAD_PARAM", "S must be > 0"); return; }
          modal_spindle_rpm_ = val;
        }
      }

      if (!engine_->enqueueMove(target, modal_feed_mm_min_, modal_spindle_rpm_, rapid)) {
        emitErr("QUEUE_FULL", "motion queue full; wait and retry");
        return;
      }
      emitOk();
      return;
    }

    case 4: {
      double p_ms = 0.0;
      if (!parseParam(args, 'P', p_ms) || p_ms < 0.0) {
        emitErr("BAD_PARAM", "G4 requires P<ms> >= 0");
        return;
      }
      if (!engine_->enqueueDwell(static_cast<uint32_t>(p_ms))) {
        emitErr("QUEUE_FULL", "motion queue full");
        return;
      }
      emitOk();
      return;
    }

    case 28: {
      // Homing / zeroing: wait until idle, then zero requested axes (or all if none given)
      if (engine_->isBusy()) {
        emitErr("BUSY", "wait for idle (M400) before G28");
        return;
      }
      const bool req_a = hasFlag(args, 'A');
      const bool req_x = hasFlag(args, 'X');
      const bool req_y = hasFlag(args, 'Y');
      const bool all = (!req_a && !req_x && !req_y);

      double pos[AXIS_COUNT] = {
          engine_->currentPos(AXIS_A),
          engine_->currentPos(AXIS_X),
          engine_->currentPos(AXIS_Y),
      };
      if (all || req_a) pos[AXIS_A] = 0.0;
      if (all || req_x) pos[AXIS_X] = 0.0;
      if (all || req_y) pos[AXIS_Y] = 0.0;
      engine_->setLogicalPosition(pos);
      emitOk();
      return;
    }

    case 90:
      absolute_mode_ = true;
      emitOk();
      return;

    case 91:
      absolute_mode_ = false;
      emitOk();
      return;

    case 92: {
      if (engine_->isBusy()) {
        emitErr("BUSY", "send M400 before G92");
        return;
      }
      double pos[AXIS_COUNT] = {
          engine_->currentPos(AXIS_A),
          engine_->currentPos(AXIS_X),
          engine_->currentPos(AXIS_Y),
      };
      double val = 0.0;
      bool any = false;
      if (parseParam(args, 'A', val)) { pos[AXIS_A] = val; any = true; }
      if (parseParam(args, 'X', val)) { pos[AXIS_X] = val; any = true; }
      if (parseParam(args, 'Y', val)) { pos[AXIS_Y] = val; any = true; }
      if (!any) {
        pos[AXIS_A] = 0.0; pos[AXIS_X] = 0.0; pos[AXIS_Y] = 0.0;
      }
      engine_->setLogicalPosition(pos);
      emitOk();
      return;
    }

    default:
      emitErr("BAD_CMD", "unknown G-code");
      return;
  }
}

void ProtocolHandler::handleMCode(int code, const char* args, uint64_t now_us) {
  (void)now_us;

  // Immediate safety & query M-codes allowed even during ESTOP
  switch (code) {
    case 112:
      engine_->emergencyStop();
      waiting_m400_ = false;
      emit("event ESTOP");
      emitOk();
      return;

    case 999:
      engine_->clearEstop();
      emit("event ESTOP_CLEARED");
      emitOk();
      return;

    case 114:
      emitPos();
      emitOk();
      return;

    case 115:
      emitInfo();
      emitOk();
      return;

    case 503:
      emitConfig();
      emitOk();
      return;

    default:
      break;
  }

  if (engine_->state() == MachineState::ESTOP) {
    emitErr("ESTOP_ACTIVE", "send M999 to clear ESTOP");
    return;
  }

  switch (code) {
    case 17:
      if (!engine_->isBusy()) {
        engine_->holdAllNow();
      } else if (!engine_->enqueueHoldCoils()) {
        emitErr("QUEUE_FULL", "motion queue full");
        return;
      }
      emitOk();
      return;

    case 18:
    case 84:
      if (!engine_->isBusy()) {
        engine_->releaseAllNow();
      } else if (!engine_->enqueueReleaseCoils()) {
        emitErr("QUEUE_FULL", "motion queue full");
        return;
      }
      emitOk();
      return;

    case 92: {
      if (engine_->isBusy()) { emitErr("BUSY", "wait for idle before M92"); return; }
      MachineConfig cfg = engine_->config();
      double val = 0.0;
      if (parseParam(args, 'A', val) && val > 0.0) cfg.steps_per_unit[AXIS_A] = val;
      if (parseParam(args, 'X', val) && val > 0.0) cfg.steps_per_unit[AXIS_X] = val;
      if (parseParam(args, 'Y', val) && val > 0.0) cfg.steps_per_unit[AXIS_Y] = val;
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 93: {
      // Convenience: M93 P<leadscrew_pitch_mm> R<motor_steps_per_rev>
      if (engine_->isBusy()) { emitErr("BUSY", "wait for idle before M93"); return; }
      MachineConfig cfg = engine_->config();
      double val = 0.0;
      if (parseParam(args, 'P', val)) {
        if (val <= 0.0) { emitErr("BAD_PARAM", "P pitch must be > 0"); return; }
        cfg.leadscrew_pitch_mm = val;
      }
      if (parseParam(args, 'R', val)) {
        if (val <= 0.0) { emitErr("BAD_PARAM", "R steps/rev must be > 0"); return; }
        cfg.motor_steps_per_rev = val;
      }
      cfg.steps_per_unit[AXIS_A] = cfg.motor_steps_per_rev / 360.0;
      cfg.steps_per_unit[AXIS_X] = cfg.motor_steps_per_rev / cfg.leadscrew_pitch_mm;
      cfg.steps_per_unit[AXIS_Y] = cfg.motor_steps_per_rev / cfg.leadscrew_pitch_mm;
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 203: {
      MachineConfig cfg = engine_->config();
      double val = 0.0;
      if (parseParam(args, 'A', val) && val > 0.0) cfg.max_rate_per_sec[AXIS_A] = (val * 360.0) / 60.0;
      if (parseParam(args, 'X', val) && val > 0.0) cfg.max_rate_per_sec[AXIS_X] = val / 60.0;
      if (parseParam(args, 'Y', val) && val > 0.0) cfg.max_rate_per_sec[AXIS_Y] = val / 60.0;
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 204: {
      MachineConfig cfg = engine_->config();
      double val = 0.0;
      if (parseParam(args, 'A', val) && val > 0.0) cfg.accel_per_sec2[AXIS_A] = val;
      if (parseParam(args, 'X', val) && val > 0.0) cfg.accel_per_sec2[AXIS_X] = val;
      if (parseParam(args, 'Y', val) && val > 0.0) cfg.accel_per_sec2[AXIS_Y] = val;
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 205: {
      if (engine_->isBusy()) { emitErr("BUSY", "wait for idle before M205"); return; }
      MachineConfig cfg = engine_->config();
      double val = 0.0;
      if (parseParam(args, 'M', val)) {
        const uint8_t new_mode = (val >= 0.5) ? STEP_MODE_FULL : STEP_MODE_HALF;
        if (new_mode != cfg.step_mode) {
          cfg.step_mode = new_mode;
          cfg.motor_steps_per_rev = (new_mode == STEP_MODE_FULL)
                                        ? DEFAULT_STEPS_PER_REV_FULL
                                        : DEFAULT_STEPS_PER_REV_HALF;
          cfg.steps_per_unit[AXIS_A] = cfg.motor_steps_per_rev / 360.0;
          cfg.steps_per_unit[AXIS_X] = cfg.motor_steps_per_rev / cfg.leadscrew_pitch_mm;
          cfg.steps_per_unit[AXIS_Y] = cfg.motor_steps_per_rev / cfg.leadscrew_pitch_mm;
        }
      }
      if (parseParam2(args, 'I', 'A', val)) cfg.invert_dir[AXIS_A] = (val >= 0.5);
      if (parseParam2(args, 'I', 'X', val)) cfg.invert_dir[AXIS_X] = (val >= 0.5);
      if (parseParam2(args, 'I', 'Y', val)) cfg.invert_dir[AXIS_Y] = (val >= 0.5);
      if (parseParam(args, 'T', val) && val >= 0.0) {
        cfg.idle_release_ms = static_cast<uint32_t>(val);
      }
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 400:
      if (!engine_->isBusy()) {
        emitOk();
      } else {
        waiting_m400_ = true;
      }
      return;

    case 500:
      if (save_fn_ && save_fn_(engine_->config())) {
        emitOk();
      } else {
        emitErr("STORAGE_FAIL", "could not persist config to NVS");
      }
      return;

    case 501: {
      if (engine_->isBusy()) { emitErr("BUSY", "wait for idle before M501"); return; }
      MachineConfig cfg = MachineConfig::defaults();
      if (load_fn_) load_fn_(cfg);
      engine_->applyConfig(cfg);
      emitOk();
      return;
    }

    case 502:
      if (engine_->isBusy()) { emitErr("BUSY", "wait for idle before M502"); return; }
      engine_->applyConfig(MachineConfig::defaults());
      emitOk();
      return;

    default:
      emitErr("BAD_CMD", "unknown M-code");
      return;
  }
}
