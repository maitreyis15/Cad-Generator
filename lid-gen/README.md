# lid-gen

A parametric generator for **bottles with flip-top (hinged-lid) caps**. It produces a training set of articulated objects for Franka manipulation in Isaac Sim. This is the sibling of `pushbutton-gen`, and it uses the same approach: CadQuery builds the geometry, and `usd-core` writes Isaac-ready **.usda** files directly, with no separate converter.

![all variations](docs/all_variations.png)

## Setup (VS Code)

```bash
python -m venv .venv
.venv\Scripts\activate            # Windows   (Mac/Linux: source .venv/bin/activate)
pip install -r requirements.txt   # Python 3.10-3.12 recommended for CadQuery
```

## Run

```bash
python scripts/generate.py                                  # all variations -> output/
python scripts/generate.py --only v03_shampoo_oval_dome     # just one
python scripts/compare_reference.py reference/flip_top_cap_28_410.step   # check the cap baseline
```

You can also run these from VS Code: **Terminal → Run Task…** has *Generate all variations*, *Generate one variation*, *Compare cap to reference STEP* and *Install requirements*. Ctrl+Shift+B runs *Generate all*.

All 10 variations take about a minute; most of that is meshing for the USDA files.

## Output per variation

```
output/<name>/
  <name>.usda            # Isaac Sim asset: geometry + physics + hinge joint (plain text, readable)
  <name>.step            # all bodies in one file (multibody part, opens cleanly in SolidWorks)
  bottle.step  cap_base.step  lid.step     # each body on its own, closed pose, mm
  object.json            # every parameter, hinge origin/axis/limits, masses, closed bbox
  preview.png            # closed / open 100° / open at limit
output/summary.json      # one row per variation
output/all_variations.png
```

Choose what gets written with the `output:` block in `configs/variations.yaml`.

## Variation axes (from the project slide)

| Slide | Config block | Options |
|---|---|---|
| **Base shape** | `bottle:` → `shape` | `round`, `rect`, `ellipse`, `shampoo` (irregular, with `asym`, `waist`, `taper`) |
| **Lid shape** | `cap:` → `outline`, `top` | `circle`, `oval`, `rounded_rect` × `flat`, `dome` |
| **Size (< 85 mm)** | both | bottle `width/depth/body_h/shoulder_h/neck_d`, cap `width/depth/base_h/lid_h` |
| Hinge | `cap:` | `open_limit_deg`, `hinge_w`, `hinge_gap` |
| Opening features | `cap:` | `thumb_notch_r` (finger recess in the cap base), `lift_tab` (lip on the lid) |

Bottle and cap shapes are independent. Validation rejects any variation where:
- the bottle body or cap footprint is ≥ 85 mm,
- the neck doesn't fit inside the cap skirt,
- the lid wouldn't clear the nozzle,
- or the body is too narrow for the neck.

Delete a variation's `bottle:` block to generate the cap by itself.

## Code layout

```
configs/variations.yaml    # output + physics settings and the 10 variations
lidgen/params.py           # CapParams, BottleParams, Variation (+ validation)
lidgen/geometry.py         # CadQuery cap base / lid; build_variation() puts the cap on the bottle
lidgen/bottle.py           # bottle body: outline -> shoulder -> neck (spline lofts)
lidgen/usd_export.py       # .usda writer: meshes, rigid bodies, colliders, revolute hinge
lidgen/export.py           # STEP files, object.json, calls the USD writer
lidgen/render.py           # matplotlib previews (headless)
scripts/generate.py        # entry point
scripts/compare_reference.py
reference/                 # put the reference STEP here (not committed, see reference/README.md)
.vscode/                   # run tasks, settings, recommended extensions
```

## Assumptions and simplifications

- **The living hinge is a rigid revolute joint.** The real cap's snap open/closed (butterfly hinge) isn't simulated. Use `hinge_stiffness` for a simple spring-back.
- **Bottles are solid.** Mass uses an *effective* density (`bottle.density_g_cm3`, default 0.15 g/cm³ ≈ a partly-filled bottle, ~30–55 g). The caps use polypropylene (0.90 g/cm³).
- No threads: the neck is a plain cylinder inside the cap skirt. The cap is welded to the bottle and can't be unscrewed.
- `lid_hinge` has `collisionEnabled = false`, so the lid doesn't collide with the cap base or bottle it's attached to. This prevents jitter where they touch, and the joint limits stop it from swinging through.
- Every lid hinges at one edge. The slide's "symmetric" (centre-hinged) lid isn't implemented yet.
- `rect` bottles use a superellipse stand-in for a rounded rectangle, which keeps the loft into the round neck twist-free.
