#pragma once

#include <stdint.h>
#include "config.h"
#include "motion_engine.h"

using SerialWriteLineFn = void (*)(const char* line);
using ConfigSaveFn      = bool (*)(const MachineConfig& cfg);
using ConfigLoadFn      = bool (*)(MachineConfig& cfg);
using EndstopReadFn     = bool (*)(AxisId axis);

class ProtocolHandler {
 public:
  void begin(MotionEngine* engine,
             SerialWriteLineFn write_line,
             ConfigSaveFn save_fn,
             ConfigLoadFn load_fn,
             EndstopReadFn endstop_fn = nullptr);

  // Feed one incoming byte from UART. Handles real-time single-char commands (?, !, ~, 0x18)
  // immediately without waiting for newline, and dispatches complete lines on '\n' / '\r'.
  void onChar(char c, uint64_t now_us);

  // Process a full ASCII command line (for direct testing or scripted input).
  void processLine(const char* raw_line, uint64_t now_us);

  // Must be called from loop() to complete deferred replies (such as M400 wait-for-idle).
  void poll(uint64_t now_us);

  bool isAbsoluteMode() const { return absolute_mode_; }
  double modalFeedMmMin() const { return modal_feed_mm_min_; }
  double modalSpindleRpm() const { return modal_spindle_rpm_; }

 private:
  void emit(const char* line);
  void emitOk();
  void emitErr(const char* code, const char* msg);
  void emitStatus();
  void emitPos();
  void emitInfo();
  void emitConfig();

  void handleGCode(int code, const char* args, uint64_t now_us);
  void handleMCode(int code, const char* args, uint64_t now_us);

  static bool parseParam(const char* args, char letter, double& out_val);
  static bool parseParam2(const char* args, char l1, char l2, double& out_val);
  static bool hasFlag(const char* args, char letter);

  MotionEngine*     engine_     = nullptr;
  SerialWriteLineFn write_line_ = nullptr;
  ConfigSaveFn      save_fn_    = nullptr;
  ConfigLoadFn      load_fn_    = nullptr;
  EndstopReadFn     endstop_fn_ = nullptr;

  char     line_buf_[SERIAL_LINE_MAX_LEN] = {0};
  uint16_t line_len_          = 0;
  bool     line_overflow_     = false;

  bool     absolute_mode_     = true;   // G90 (true) vs G91 (false)
  double   modal_feed_mm_min_ = DEFAULT_FEED_MM_MIN;
  double   modal_spindle_rpm_ = DEFAULT_SPINDLE_RPM;
  bool     waiting_m400_      = false;
};
