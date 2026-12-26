# WNR1 Serial Control Protocol Specification (`fw 1.0.0`)

This document specifies the exact serial interface between host winding software and the **WNR1 ESP32 (NodeMCU-32S)** controller firmware.

---

## 1. Transport & Framing

| Parameter | Value |
| :--- | :--- |
| **Interface** | USB-UART (`UART0`, CP2102 / CH340 on NodeMCU-32S) |
| **Baud Rate** | `115200` (`8N1`, no hardware flow control) |
| **Line Ending** | `\n` (`LF`) — `\r\n` (`CRLF`) is also accepted |
| **Max Line Length** | `159` characters (excluding newline) |
| **Case Sensitivity** | Case-insensitive commands & parameters (`g1 a360` == `G1 A360`) |
| **Comments** | Everything from `;` to end-of-line is ignored |
| **Boot Banner** | Sent once on reset: `ready WNR1 fw=1.0.0 board=NODEMCU-32S` |

> **Tip for host software:** Opening the serial port on a NodeMCU-32S may toggle DTR/RTS and reset the ESP32. Wait for the `ready WNR1 ...` line (or send `M115` after ~1.5 s) before streaming a program.

---

## 2. Units & Coordinate System

| Axis | Physical Role | Engineering Unit | Direction Convention |
| :--- | :--- | :--- | :--- |
| **`A`** | Spindle / Stator Indexer | **Degrees (`deg`)** | `+A` = forward winding rotation (`360.0` = 1 full turn) |
| **`X`** | Axial Traverse / Needle Plunge | **Millimetres (`mm`)** | `+X` = carriage moves away from headstock (`HeadstockBlock` → `RightEndBlock`) |
| **`Y`** | Optional Motorized Radial Feed | **Millimetres (`mm`)** | `+Y` = moves toward spindle centerline *(disabled by default in V1 2-stepper build; ignored until `WNR1_ENABLE_Y_AXIS=1`)* |

- **Fractional step accuracy:** The firmware tracks logical positions in `double` engineering units and rounds each target against absolute steps (`llround(pos * steps_per_unit)`). Even though a 28BYJ-48 has a non-integer gear ratio (`4075.7728` half-steps/rev), chaining thousands of `G91` incremental turns accumulates **zero drift**.
- **Axis inversion:** If a motor spins backwards for your wiring/assembly, invert it in software via `M205 IA1` / `M205 IX1` and persist with `M500` — no rewiring needed.

---

## 3. Response Grammar & Flow Control

Every standard line command produces zero or more data lines followed by a terminal status line:

- **Success:** `ok q=<free_slots>`
  - `<free_slots>` is the remaining free capacity in the `64`-entry motion ring buffer (`0..64`).
- **Error:** `err <CODE> <human-readable message>`
  - Common codes: `QUEUE_FULL`, `ESTOP_ACTIVE`, `BUSY`, `BAD_CMD`, `BAD_PARAM`, `LINE_TOO_LONG`, `STORAGE_FAIL`.
- **Unsolicited / Real-Time Events:**
  - `ready WNR1 fw=1.0.0 board=NODEMCU-32S`
  - `event PAUSED` / `event RESUMED` / `event ESTOP` / `event ESTOP_HW` / `event ESTOP_CLEARED`

### Recommended Host Streaming Algorithm

Because the ESP32 buffers up to **64 motion blocks**, your host software has two simple options:

1. **Simple Stop-and-Wait (easiest):** Send 1 line → wait for `ok q=<n>` → if `n == 0`, poll `?` every `50–100 ms` until `q=<used>/64` drops below `60` → send next line.
2. **High-Water Streaming (smoothest):** Keep up to `48` commands in flight by tracking `q=<free_slots>` from each `ok` reply. At the end of a job, send `M400` and wait for its `ok` — the firmware will hold that `ok` until every queued step has physically finished.

---

## 4. Real-Time Immediate Commands (Single Byte, No Newline Required)

These execute **immediately** even while a move is running or the queue is full. Do **not** embed them inside normal command lines.

| Byte | Action | Reply |
| :--- | :--- | :--- |
| `?` | Query live status & position | `status state=<STATE> A=<deg> X=<mm> Y=<mm> q=<used>/64 mode=<ABS\|REL> hold=<0\|1> lim=<-\|A\|X\|AX>` |
| `!` | **Feed Hold (Pause)** — freezes stepping mid-move without losing position | `event PAUSED` |
| `~` | **Cycle Resume** — resumes from pause | `event RESUMED` |
| `0x18` (`Ctrl-X`) | **Emergency Stop** — halts motion, flushes queue, de-energizes all coils | `event ESTOP` |

Valid `<STATE>` values: `IDLE`, `RUN`, `PAUSE`, `HOME`, `ESTOP`.

---

## 5. G-Code Motion & Coordinate Commands

### `G0 [A<deg>] [X<mm>] [Y<mm>]` — Rapid Coordinated Move
Moves specified axes simultaneously at the fastest safe hardware rate (`M203` limits). Omitted axes stay at their planned position.

### `G1 [A<deg>] [X<mm>] [Y<mm>] [F<mm/min>] [S<rpm>]` — Coordinated Linear Interpolated Move
Moves all specified axes simultaneously via **Bresenham DDA linear interpolation** so all axes start and finish at the exact same instant (critical for maintaining exact wire lay pitch during bobbin winding!).

- `F<mm/min>` — Target linear feedrate for `X`/`Y` (modal; remembered for subsequent `G1` commands).
- `S<rpm>` — Target rotational speed for `A` in **RPM** (modal; remembered for subsequent `G1` commands).
- **Automatic hardware clamping:** The move duration is computed as:
  $$T = \max\left(\frac{\sqrt{\Delta X^2 + \Delta Y^2}}{F / 60},\; \frac{|\Delta A|}{S \cdot 6},\; \max_{i} \frac{|\Delta p_i|}{v_{\max,i}}\right)$$
  So neither stepper can ever exceed its configured `M203` max speed, even if your host requests a higher `F` or `S`.

### `G4 P<ms>` — Queued Dwell
Pauses execution in sequence for `<ms>` milliseconds (e.g., `G4 P150` to let wire tension settle at a stator end-turn).

### `G90` / `G91` — Positioning Mode
- `G90`: **Absolute** coordinates (default).
- `G91`: **Relative (incremental)** offsets from the end of the previous queued move.

### `G92 [A<deg>] [X<mm>] [Y<mm>]` — Set Logical Position
Sets the current position without moving (requires machine to be idle — send `M400` first). Sending `G92` with no arguments zeros all axes (`A=0, X=0, Y=0`).

### `G28 [A] [X] [Y]` — Home / Zero Axes
Requires machine idle (`M400`). In V1 without hardware endstops, zeros the requested axes (or all axes if none specified).

---

## 6. M-Code Control, Calibration & Persistence Commands

| Command | Parameters | Description |
| :--- | :--- | :--- |
| `M17` | — | Energize / hold all active stepper coils (queued if busy, immediate if idle). |
| `M18` / `M84` | — | De-energize all stepper coils (queued if busy, immediate if idle). |
| `M92` | `A<steps/deg> X<steps/mm> Y<steps/mm>` | Directly set steps-per-unit per axis (requires idle). |
| `M93` | `P<pitch_mm> R<steps/rev>` | **Convenience calibration:** set leadscrew pitch (`1.25` for M8, `1.5` for M10, `1.75` for M12) and/or steps/rev (`4075.7728` half-step), automatically updating `M92` values (requires idle). |
| `M112` | — | Immediate **Emergency Stop** (halts, flushes queue, releases coils, replies `event ESTOP` + `ok`). |
| `M114` | — | Report exact real-time position & raw integer step counts (`pos A=... X=... Y=... stepsA=... stepsX=... stepsY=...`). |
| `M115` | — | Report firmware version, board, enabled axes, queue size, and baud rate. |
| `M203` | `A<max_rpm> X<max_mm_min> Y<max_mm_min>` | Set hardware maximum safe speeds. |
| `M204` | `A<deg_s2> X<mm_s2> Y<mm_s2>` | Set trapezoidal acceleration per axis. |
| `M205` | `M<0\|1> IA<0\|1> IX<0\|1> IY<0\|1> T<idle_ms>` | Set step mode (`M0`=half-step, `M1`=full-step dual-coil), direction inversion (`IA`/`IX`/`IY`), and auto-idle coil release timeout `T` in ms (`T0` disables auto-release). |
| `M400` | — | **Wait for idle:** defers `ok` until every queued block completes. |
| `M500` | — | Save current configuration to ESP32 NVS flash (persists across power cycles). |
| `M501` | — | Reload saved configuration from NVS (requires idle). |
| `M502` | — | Restore factory defaults in RAM (requires idle; follow with `M500` to save). |
| `M503` | — | Dump all current config lines (`cfg M92 ...`, `cfg M93 ...`, `cfg M203 ...`, `cfg M204 ...`, `cfg M205 ...`). |
| `M999` | — | Clear `ESTOP` state and return to `IDLE`. |

---

## 7. Complete Winding Program Examples

### Example A: Electromagnet Bobbin (3 layers, 20 turns/layer, 0.40 mm wire, 8.0 mm bobbin width)

```gcode
; One-time setup (e.g. M10x1.5 leadscrew, half-step mode)
M115
M93 P1.5
M17              ; Energize coils so bobbin holds tension
G90              ; Absolute mode
G92 A0 X0        ; Zero spindle & wire guide at left flange

; Layer 1: 20 turns (7200 deg) moving X: 0.0 -> 8.0 mm at 10 RPM
G1 A7200 X8.0 S10 F18
; Layer 2: 20 turns (7200 -> 14400 deg) moving X: 8.0 -> 0.0 mm
G1 A14400 X0.0 S10 F18
; Layer 3: 20 turns (14400 -> 21600 deg) moving X: 0.0 -> 8.0 mm
G1 A21600 X8.0 S10 F18

M400             ; Wait until final turn completes
M84              ; Release stepper coils
```

### Example B: 9-Slot Motor Stator Needle Winding (40° tooth pitch, 20 mm plunge, 3 turns on Tooth 1 → Index to Tooth 2)

```gcode
M17              ; Hold stator firmly
G90
G92 A0 X0        ; X=0 is needle parked in front of Slot 1, A=0 aligned to Slot 1

; --- Tooth 1, Turn 1 ---
G1 X20.0 F18     ; 1. Plunge needle through Slot 1 to rear of stator
G4 P100          ; Let wire settle
G1 A40.0 S10     ; 2. Rotate stator +40 deg across rear end-turn
G1 X0.0 F18      ; 3. Retract needle through Slot 2 to front of stator
G4 P100
G1 A0.0 S10      ; 4. Rotate stator back to 0 deg across front end-turn

; --- Tooth 1, Turn 2 ---
G1 X20.0 F18
G1 A40.0 S10
G1 X0.0 F18
G1 A0.0 S10

; --- Tooth 1, Turn 3 ---
G1 X20.0 F18
G1 A40.0 S10
G1 X0.0 F18
G1 A0.0 S10

; --- Index to Tooth 2 (+40 deg) ---
G1 A40.0 S10
G92 A0           ; (After M400) or keep absolute angles: A40 <-> A80 for Tooth 2!
M400
```

> **Tip for relative tooth loops:** Using `G91` (relative mode), every single turn on *any* tooth is simply:
> `G1 X20 F18` → `G1 A40 S10` → `G1 X-20 F18` → `G1 A-40 S10`, followed by `G1 A40 S10` to index to the next tooth (or `G1 A-40` for a reverse-wound tooth in an `AaBbCc` / `LRK` winding scheme)!
