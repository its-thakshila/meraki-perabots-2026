# PeraBot gripper – design files

Single MG90S servo with a tendon. The claw folds upright for Sections 1–2, then swings down to grip, lift and place a 50 mm piece in Section 3. The full design document (requirements, calculations, BOM, assembly, firmware) is the Claude Docs page *PeraBot Gripper – Design Document*.

| Folder | Contents |
| --- | --- |
| `step/` | One STEP file per printed part (P1–P8), plus `assembly_down.step` and `assembly_stow.step` with the deck and piece for reference |
| `stl/` | Printable STL for every part (PETG, 0.2 mm layers, 4 walls, 40 % gyroid) |
| `drawings/` | D01–D07 dimensioned drawings, vector PDF plus PNG preview |
| `calc/` | `calc_results.json` (masses, tensions, servo angles, envelope), `grip_vs_mass.csv` |
| `gripper_model.py` | Parametric CadQuery model; every dimension is a named constant at the top |
| `make_outputs.py` | Regenerates all of the above from the model |

## Regenerate after changing a parameter

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -r requirements.txt
.venv/Scripts/python make_outputs.py
```

## Parts

| ID | Part | Qty |
| --- | --- | --- |
| P1 | Carriage (drum, arms, jaw plate, paddle ears, paddle stop block, IR module shelf) | 1 |
| P2 / P3 | Jaw left / right (mirror pair) | 1 + 1 |
| P4 | Hinge bracket (mirror pair) | 2 |
| P5 | Servo cradle | 1 |
| P6 | Back-stop paddle (hangs against the stop block) | 1 |
| P7 | Spool (on the MG90S round horn) | 1 |
| P8 | Return-band hook post | 1 |
