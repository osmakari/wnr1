# WNR1 — Parts & Hardware Inventory

## 1. Confirmed On-Hand Mechanical & Electromechanical Parts

| Part | Specification | Key Dimensions / Notes | Planned Role |
| :--- | :--- | :--- | :--- |
| **Sliding Axis Pipe** | Round pipe, **Ø16 × 1.5 mm** | OD: `16.0 mm`, Wall: `1.5 mm`, ID: `13.0 mm`. **Total length: `2000 mm` (2 m)** — plenty for dual parallel rails across multiple axes. Material TBD. | Linear guide rails for sliding carriages (dual-rail layout feasible on X & Y). |
| **Drive Screw** | Large metric hex-head bolt, **fully threaded (DIN 933)** (Motonet *kilokiinnike* bulk shelf) | **Nominal size & exact length TBD** — confirmed fully threaded and `> 100 mm` long (likely `M8`, `M10`, or `M12`, no screwdriver slot). *CAD dimensions kept parametric until measured.* | Leadscrew to drive linear axis (full thread gives maximum usable stroke). |
| **Drive Nut** | Matching metric hex nut (DIN 934 / ISO 4032) | Matches drive screw (likely `M8`, `M10`, or `M12`). *CAD pocket kept parametric.* | Captive leadscrew nut embedded in 3D-printed carriage. |
| **Stepper Motors** | **5× 28BYJ-48** geared stepper + **5× ULN2003** driver boards | Body: `Ø28 × 19 mm`; mounting ears `35 mm` C-to-C (`Ø4.2 mm` holes); shaft: `Ø5 mm` double-D (`3 mm` across flats), **offset `8 mm` from body center**. Typical ratio `~63.68:1` (`~2038` full / `~4076` half steps/rev). Can run unipolar (ULN2003) or bipolar-modded. | Axis actuators (`A` spindle/indexer, `X` axial traverse/needle, `Y` radial feed — plus 2 spare for optional `Z`/tensioner). |

### Quick Measurement Reference for Metric Hex Bolts (DIN 933 / 931 & DIN 934)

Use a ruler or caliper on the hex flats or outer thread diameter to confirm the exact bolt size:

| Nominal Size | Thread OD | Pitch | Hex Flats (DIN / ISO) | Nut Height (DIN 934) |
| :--- | :--- | :--- | :--- | :--- |
| **M8** | `~8 mm` | `1.25 mm` | `13 mm` | `6.5 mm` |
| **M10** | `~10 mm` | `1.50 mm` | `17 mm` (`16 mm` ISO) | `8.0 mm` |
| **M12** | `~12 mm` | `1.75 mm` | `19 mm` (`18 mm` ISO) | `10.0 mm` |
| **M16** | `~16 mm` | `2.00 mm` | `24 mm` | `13.0 mm` |

### Reference CAD Dimensions for 28BYJ-48

- Body outer diameter: `28.0 mm`
- Body depth: `19.0 mm` (excluding connector boss & shaft)
- Mounting flange width: `42.0 mm`, hole spacing: `35.0 mm`, hole diameter: `4.2 mm`
- Shaft diameter: `5.0 mm`, flats: `3.0 mm` across flats, flat length: `~6.0 mm`, total shaft protrusion (with collar): `~10.0 mm`
- **Shaft center offset:** `8.0 mm` radially from motor body center (toward the blue plastic wire housing side)

---

## 2. Planned 3D-Printed Parts

Most structural, mounting, and coupling components will be 3D printed (PLA or PETG):

- **Main base / frame & rail end-supports:** Clamp the Ø16 mm pipe(s) rigidly and mount motor brackets.
- **Sliding carriage(s):** Integrated printed plain bushings (split-clamp or flexure-preloaded sleeve for Ø16 mm OD) + captive hexagonal pocket for the M8 nut.
- **Hex-to-28BYJ-48 shaft coupler:** Captures the M8 `13 mm` hex head directly on one side (zero-slip socket drive) and the `Ø5 mm` double-D motor shaft on the other.
- **Leadscrew axial thrust/retaining block:** Constrains the M8 screw axially while letting it spin freely (printed collar or recessed thrust face).
- **Spindle / headstock assembly:** Workholding hub with interchangeable adapters:
  - Bobbin mandrel / centering cones
  - Motor stator arbor / clamp (outrunner & inrunner adapters)
- **Wire guide / needle holder:** Holds the dispensing needle (e.g., blunt syringe needle / brass tube / ceramic eyelet) on the moving carriage.
- **Spool holder & wire tensioner:** Holds the supply magnet-wire spool and applies repeatable tension (felt pad clamp or spring-loaded pinch arm).

---

## 3. Supporting / TBD Components

Items to confirm before finalizing CAD and electronics:

- **Stepper drivers:** **5× ULN2003** boards on hand for prototype (bipolar mod also possible). Once the prototype is proven, plan is to design a **custom controller PCB** for the entire machine.
- **Controller (MCU):** Breadboard/dev-board MCU for prototype; integrated onto the custom PCB in V2.
- **Limit switches / endstops:** Microswitches or Hall sensors for homing X/Y/Z axes (and optional index sensor on spindle).
- **Wire dispensing needle:** Blunt stainless needle or brass tubing sized to magnet wire gauge (AWG / mm).
- **Fasteners:** M3 / M4 bolts & nuts for assembling printed parts and mounting 28BYJ-48 motors (2× M4 per motor).
- **Optional bearings:** 608 (Ø8 mm ID) or printed bushings for spindle and M8 screw axial support.
