# WNR1 — Electromagnetic Winder Model 1

Multi-axis, primarily 3D-printed coil winding machine designed to wind both **electromagnet bobbins** and **electric motor stators/rotors** (e.g., BLDC outrunners, inrunners, and multi-pole armatures).

## Directory Structure

```text
wnr1/
├── README.md        # Project overview and roadmap
├── design/          # SolidCraft CAD project files, assemblies, and exported STLs
├── docs/            # Mechanical design notes, parts inventory (BOM), wiring, and specs
│   ├── parts.md     # On-hand hardware, 3D-printed parts, and supporting components
│   └── mechanics.md # Multi-axis kinematics, drivetrain analysis, and design trade-offs
└── firmware/        # Stepper control firmware and winding pattern generators
```

## Project Goals

1. **Multi-purpose winding:** Support both continuous-rotation bobbin winding and multi-axis needle winding for motor teeth/slots.
2. **Accessible hardware:** Build around available off-the-shelf hardware (2 m of Ø16 × 1.5 mm pipe, large metric hex bolt & nut `> 100 mm`, 28BYJ-48 stepper motors) with most structural and functional parts 3D printed.
3. **Modular construction:** Interchangeable workholding (bobbin arbor / stator chuck) and modular linear stages so axes can be upgraded or reconfigured.

## Current Phase

- [x] Initialize repository structure (`design/`, `docs/`, `firmware/`)
- [x] Document initial hardware inventory ([`docs/parts.md`](docs/parts.md))
- [x] Draft mechanical architecture and multi-axis concept ([`docs/mechanics.md`](docs/mechanics.md))
- [x] Build parametric 3D CAD assembly & collision-free motion studies in [`design/wnr1.sc`](design/wnr1.sc)
- [x] Implement & test NodeMCU-32S firmware ([`firmware/`](firmware/README.md)) and serial protocol ([`firmware/PROTOCOL.md`](firmware/PROTOCOL.md))
- [ ] Measure exact DIN 933 hex bolt & apply final printability polish before 3D printing
- [ ] Integrate host winding software with the WNR1 serial protocol
