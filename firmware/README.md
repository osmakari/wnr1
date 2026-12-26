# WNR1 Firmware — NodeMCU-32S (ESP32)

Real-time coordinated multi-axis stepper controller firmware for **WNR1 (Electromagnetic Winder Model 1)**, targeting the **NodeMCU-32S** (`ESP-WROOM-32`) driving **28BYJ-48** steppers via **ULN2003** boards.

- **Host-software integration spec:** See [`PROTOCOL.md`](PROTOCOL.md) for the complete serial protocol, G/M-code reference, flow-control model, and winding program examples.

---

## 1. Architecture Overview

| Module | File(s) | Responsibility |
| :--- | :--- | :--- |
| **Config** | [`include/config.h`](include/config.h) | NodeMCU-32S GPIO pinout, 28BYJ-48 step ratios, provisional leadscrew defaults, `MachineConfig`. |
| **Stepper Driver** | [`include/stepper_28byj.h`](include/stepper_28byj.h), [`src/stepper_28byj.cpp`](src/stepper_28byj.cpp) | ULN2003 8-phase half-step (`~4075.77 steps/rev`) & 4-phase dual-coil full-step (`~2037.89 steps/rev`), direction inversion, zero-heat coil release. |
| **Motion Engine** | [`include/motion_engine.h`](include/motion_engine.h), [`src/motion_engine.cpp`](src/motion_engine.cpp) | 64-block ring buffer, coordinated multi-axis Bresenham DDA interpolation, trapezoidal acceleration, hardware speed clamping, double-precision anti-drift step rounding, auto-idle coil release. |
| **Serial Protocol** | [`include/protocol.h`](include/protocol.h), [`src/protocol.cpp`](src/protocol.cpp) | `115200 8N1` G/M-code parser + immediate single-byte real-time control (`?`, `!`, `~`, `Ctrl-X`). |
| **NVS Storage** | [`include/storage.h`](include/storage.h), [`src/storage.cpp`](src/storage.cpp) | ESP32 `Preferences` flash persistence (`M500` / `M501` / `M502`). |
| **ESP32 Entry** | [`src/main.cpp`](src/main.cpp) | Non-blocking UART + microsecond step scheduler + status LED + optional hardware endstops/E-stop. |
| **Host Unit Tests** | [`test/test_host.cpp`](test/test_host.cpp) | Native C++17 unit tests verifying coil sequences, DDA coordination, 100-turn zero-drift accuracy, pause/resume, and E-stop. |

---

## 2. NodeMCU-32S Wiring Pinout

All stepper pins are chosen from **boot-safe, non-strapping, output-capable GPIOs** (avoiding strapping pins `GPIO 0, 2, 12, 15`, SPI flash `6–11`, UART0 `1, 3`, and input-only `34–39`).

### Motor A — Spindle / Stator Indexer (ULN2003 #1)
| ULN2003 Pin | NodeMCU-32S Pin |
| :--- | :--- |
| `IN1` | `GPIO 16` |
| `IN2` | `GPIO 17` |
| `IN3` | `GPIO 18` |
| `IN4` | `GPIO 19` |

### Motor X — Axial Traverse / Needle Plunge (ULN2003 #2)
| ULN2003 Pin | NodeMCU-32S Pin |
| :--- | :--- |
| `IN1` | `GPIO 25` |
| `IN2` | `GPIO 26` |
| `IN3` | `GPIO 27` |
| `IN4` | `GPIO 32` |

### Optional Motor Y — Reserved for Future 3rd Axis (ULN2003 #3)
Enable by building with `-DWNR1_ENABLE_Y_AXIS=1` in [`platformio.ini`](platformio.ini):
- `IN1..IN4` → `GPIO 33, 21, 22, 23`

### Optional Switches (Active-LOW to `GND`, enable via `-DWNR1_USE_ENDSTOPS=1`)
- `X_HOME_ENDSTOP` → `GPIO 13` (`INPUT_PULLUP`)
- `A_INDEX_SENSOR` → `GPIO 14` (`INPUT_PULLUP`)
- `ESTOP_BUTTON` → `GPIO 4` (`INPUT_PULLUP`)

### Status LED (Onboard Blue LED on `GPIO 2`)
- **OFF:** `IDLE`
- **SOLID ON:** `RUN` / `HOME`
- **SLOW BLINK (1 Hz):** `PAUSE` (`!`)
- **FAST BLINK (~4 Hz):** `ESTOP` (`M112` / `Ctrl-X` — clear with `M999`)

### Power Wiring (IMPORTANT)
- Power the ULN2003 `5–12V` power headers from an **external 5 V (≥ 2 A) supply** (or 12 V if using 12 V 28BYJ-48s) — **do NOT power multiple steppers from the NodeMCU-32S USB 5 V pin**.
- Connect **external supply `GND` → NodeMCU-32S `GND`** (common ground is mandatory!).

---

## 3. Build & Flash

### Option A: PlatformIO (Recommended)
```bash
cd wnr1/firmware
pio run -t upload
pio device monitor   # 115200 baud, LF line endings
```

### Option B: Arduino IDE
1. Install the **ESP32** board package (Espressif) and select **NodeMCU-32S**.
2. Create an Arduino sketch folder containing the files from `include/` and `src/` (renaming `main.cpp` to match the `.ino` folder name).
3. Zero external libraries are required (uses only built-in ESP32 `Arduino.h` and `Preferences.h`).

---

## 4. First-Time Leadscrew Calibration (No Reflash Needed!)

Once you measure your DIN 933 hex bolt pitch, connect at `115200` baud and run:

```gcode
M115            ; Verify connection
M93 P1.25       ; Use P1.25 for M8, P1.50 for M10, or P1.75 for M12
M503            ; Confirm calculated steps/mm and speeds
M500            ; Save permanently to ESP32 flash
```

To test direction and invert an axis if backwards:
```gcode
G91
G1 A90 S10      ; Test 90 deg spindle turn
G1 X2 F15       ; Test +2 mm carriage move away from headstock
; If X moved the wrong way:
M205 IX1
M500
```

---

## 5. Running the Native Host Unit Tests (No ESP32 Required)

Verify the stepper sequencer, Bresenham DDA interpolator, anti-drift math, pause/resume, and protocol parser directly on your computer:

```bash
cd wnr1/firmware
c++ -std=c++17 -Wall -Wextra -Iinclude \
  src/stepper_28byj.cpp src/motion_engine.cpp src/protocol.cpp src/storage.cpp \
  test/test_host.cpp -o /tmp/wnr1_test && /tmp/wnr1_test
```
