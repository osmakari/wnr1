# WNR1 — Mechanical Architecture & Design Notes

## 1. Winding Requirements: Bobbins vs. Motors

Designing one machine that can wind both **electromagnet bobbins** and **electric motors** shapes the required axes and workholding.

### Mode A: Electromagnet Bobbins (Solenoids, Relays, Transformers)
- **Motion needed:** Continuous rotation of the bobbin (**A-axis**) synchronized with smooth linear traversal of the wire guide (**X-axis**) parallel to the bobbin core.
- **Optional 3rd axis (Y-axis):** Gradually retracts the wire guide radially as coil layers build up, keeping the wire feed angle consistent near the flanges.

### Mode B: Electric Motors (BLDC Outrunners, Inrunners, Brushed Armatures)
Winding stator teeth requires **needle winding** (threading a thin hollow wire-dispensing needle around each tooth through adjacent slots):
1. **X-axis (Axial Needle Stroke):** Plunges the needle axially through a stator slot, past the stack length.
2. **A-axis (Stator Rotary Index & Oscillation):** Rotates the stator slightly across the tooth face (end-turn) so the needle lines up with the adjacent slot, then reverses on the back side — and indexes to the next tooth when a coil is complete.
3. **Y-axis (Radial / Cross-Feed):** Adjusts radial position to wind multiple layers on a tooth, clear end-turns, and accommodate different stator diameters (both **outrunners** with outward slots and **inrunners** with inward slots).

### Recommended Baseline Axis Layout (3-Axis: A + X + Y)

| Axis | Type | Motion | Bobbin Mode | Motor Stator Mode |
| :--- | :--- | :--- | :--- | :--- |
| **A** | Rotary | Continuous / indexed rotation | Spins bobbin | Oscillates across tooth + indexes tooth-to-tooth |
| **X** | Linear (Ø16 pipe + M8 screw) | Parallel to spindle axis | Traverses wire across bobbin width | Plunges needle axially through stator slots |
| **Y** | Linear (or pivoting arm) | Radial (perpendicular to spindle) | Tracks coil OD / flange clearance | Adjusts radial depth per layer & stator OD |

*(An optional 4th axis **Z** for vertical needle height/tilt can be added later if needed for skewed slots or specialized geometries, or replaced by a manual height adjustment on the needle holder.)*

---

## 2. Analysis of Confirmed Hardware

### A. Sliding Axis: Ø16 × 1.5 mm Pipe (`2 m` total available)
- **Abundant length:** With `2000 mm` of pipe on hand, we can easily cut **dual parallel rails** for the X-axis (e.g., `2 × 200–250 mm`) and Y-axis (e.g., `2 × 150–200 mm`), and still have plenty left over for frame reinforcement or a future Z-axis / tailstock!
- **Strength:** A 16 mm OD, 1.5 mm wall pipe is very stiff for the low loads of magnet-wire winding (typically `< 5 N` wire tension).
- **Anti-rotation constraint:** Using **dual parallel Ø16 pipes** per linear axis eliminates carriage rotation cleanly and keeps side loads completely off the leadscrew.
- **Sliding interface:** 3D-printed PLA or PETG split-clamp bushings (with a thin PTFE/silicone grease film) provide smooth, low-backlash sliding directly on smooth pipe with zero extra hardware.

### B. Leadscrew Drive: Large Metric Hex Bolt & Nut (`> 100 mm`, DIN 933 Full-Thread)
- **Full-thread advantage:** Confirmed **DIN 933 (threaded the whole way through)**, which maximizes usable linear travel along the entire `> 100 mm` length.
- **Parametric CAD strategy:** Since the exact diameter (`M8`, `M10`, `M12`, etc.) and total length (`> 100 mm`) are not yet measured, we define all leadscrew interfaces in SolidCraft via named parameters:
  - `screw_dia` (provisional: `10.0 mm` / M10)
  - `screw_pitch` (provisional: `1.5 mm`)
  - `screw_length` (provisional: `120.0 mm`)
  - `hex_flats` (provisional: `17.0 mm` for DIN 933 M10)
  - `nut_height` (provisional: `8.0 mm`)
  - That lets us build the complete CAD assembly right away and update the nut pocket, hex coupler, and rail span in one edit once measured.
- **Pitch & speed benefit of a larger bolt:** A larger bolt *helps* with the slow 28BYJ-48 RPM:
  - `M8`: `1.25 mm/rev` (`18.75 mm/min` at 15 RPM)
  - `M10`: `1.50 mm/rev` (`22.50 mm/min` at 15 RPM)
  - `M12`: `1.75 mm/rev` (`26.25 mm/min` at 15 RPM)
  - Even on `M12 × 1.75`, full-step resolution is `1.75 / 2038 ≈ 0.86 µm/step` — vastly finer than any magnet wire diameter.
- **Coupling trick:** Regardless of whether it is M8, M10, or M12, a 3D-printed socket coupler can grip the hex head directly on one side and the 28BYJ-48's `5 mm` double-D shaft on the other — zero slip and no set screws required.

### C. Actuators: 5× 28BYJ-48 Steppers (+ ULN2003 Boards)
- **Motor budget:** 3 motors cover the complete V1 architecture (**A** spindle/indexer, **X** axial traverse/needle, **Y** radial feed), leaving **2 spares** for an optional 4th axis (Z needle height/tilt or active wire tensioner) or backup.
- **Resolution on metric leadscrew (`M8–M12`):**
  - Full-step (`~2038 steps/rev`): `0.61–0.86 µm/step`.
  - Half-step (`~4076 steps/rev`): `0.31–0.43 µm/step`.
  - Gearbox backlash (`~1–2°`) translates to `< 0.01 mm` linear error — negligible for wire laying.
- **Speed trade-off:**
  - Unmodified 5 V 28BYJ-48 max reliable speed is roughly `12–15 RPM` (up to `~20–25 RPM` at 12 V or with bipolar mod).
  - For **bobbin traverse**, `18–26 mm/min` easily keeps up with a `15 RPM` spindle for wire diameters up to the thread pitch (`1.25–1.75 mm`).
  - For **motor needle winding**, the slow plunge speed is fine for proving the prototype; a printed rack-and-pinion or belt stage can replace the leadscrew on X later if faster cycle times are needed.

---

## 3. V1 Prototype Specification (Minimal-Stepper 2-Axis + Manual Y Slide)

To keep the V1 prototype simple and use the **minimum number of steppers**, V1 uses **only 2× 28BYJ-48 steppers** (`A` + `X`), **1× DIN 933 hex bolt + nut**, and **3× Ø16 × 1.5 mm pipe sections** (`~144 mm` each, `< 0.5 m` of your 2 m stock).

### Why 2 Steppers Can Wind Both Bobbins & Motor Stators
- **Bobbin mode:** `A` spins continuously while `X` traverses wire layer-by-layer; manual `Y` locks the radial nozzle standoff.
- **Motor stator mode (needle winding):** `X` plunges the hollow dispensing needle through Slot 1, `A` rotates 1 tooth pitch across the back end-turn, `X` retracts through Slot 2, and `A` rotates back across the front end-turn. Wire tension seats each turn into the slot, while manual `Y` sets radial depth (and `XCarriage` can accept a 3rd stepper later if automated radial stepping is ever wanted).

### Target Workpiece Envelope
Sized for bobbins and motors **moderately larger than a 28BYJ-48** (`Ø28 × 19 mm`):
- **Max workpiece OD:** `~65 mm` (`spindle_z = 70 mm` clears the backbone pipe by `7.5 mm`, and `spindle_y = 85 mm` clears `XCarriage` by `13.5 mm`)
- **Max winding width / stack length:** `~64+ mm` at provisional `screw_len = 130 mm` (scales automatically with `screw_len`)
- **Spindle bearing:** 3D-printed plain journal (`Ø14.0 mm` shaft in `Ø14.4 mm` bore in `HeadstockBlock`, with generous wall thickness to upgrade to a `608` bearing later if desired)

### Implemented CAD Layout ([`design/wnr1.sc`](../design/wnr1.sc))
- **3-Pipe Spaceframe:** `Pipe_Front` (`Y = -27`), `Pipe_Rear` (`Y = +27`), and `Pipe_Backbone` (`Y = +85`, directly under the spindle — doubles as a future sliding tailstock rail) at `Z = 22 mm`, clamped by `HeadstockBlock` and `RightEndBlock`.
- **A-Axis (`Motor_A` → `SpindleHub` → `WorkpieceArbor`):** Horizontal spindle along `+X` at `(Y = 85, Z = 70)` with universal M3 faceplate for interchangeable bobbin mandrels and stator holders.
- **X-Axis (`Motor_X` → `HexCoupler` → DIN 933 Bolt → `XCarriage`):** Dual-pipe sliding carriage with drop-in captive hex nut pocket and `18 mm` top Y-guideway.
- **Manual Y-Axis (`YSlideArm` → `DispensingNeedle`):** Slotted radial slide riding on `XCarriage` (locked with an M4 thumbscrew), positioning the wire dispensing needle at spindle height `Z = 70 mm`.
- **Key Editable Parameters:** `screw_dia`, `screw_len`, `hex_flats`, `hex_head_h`, `nut_height`, `pipe_od`, `pipe_wall`, `carriage_x`, `y_arm_y`.


