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

### What's inside the .usda

```
/<name>                      defaultPrim, ArticulationRootAPI
    base                     rigid body = bottle + cap base (welded together)
        bottle               mesh + collider, effective bottle density
        cap_base             mesh + collider, PP density
    lid                      rigid body
        geom                 mesh + collider, PP density
    lid_hinge                RevoluteJoint, axis Y, limits [0, open_limit] in degrees
    world_fixed              (only with base_mode: fixed) pins the base to the world
    Looks/                   display colours + friction material
```

- **Units and axes:** metres, Z up. The bottle bottom is at z = 0 in the closed pose.
- **The hinge:** on the +x side. Joint angle 0 means closed, and a positive angle opens the lid up and over toward +x.
- **Mass:** each collider carries a density, so PhysX computes mass, centre of mass and inertia itself.
- **Custom attributes** on the root prim help when scripting tasks: `lg:joint_path`, `lg:open_limit_deg`, `lg:open_threshold_deg`, `lg:hinge_origin_m` and `lg:params_json`.

**Troubleshooting:** the .usda is plain text, so open it in VS Code and search for `lid_hinge`, `physics:upperLimit`, `approximation` or `density`. You can edit a value and reload the file in Isaac without regenerating.

### Physics settings (`physics:` block in the config)

| Key | Default | Meaning |
|---|---|---|
| `base_mode` | `dynamic` | `dynamic` lets the bottle be picked up or knocked over; `fixed` pins it to the world, which makes a good first test |
| `articulation` | `true` | ArticulationRoot, so Isaac treats the asset as one articulation with a `lid_hinge` DOF |
| `hinge_damping` | `0.0005` | Angular drive damping, so the lid doesn't flop around |
| `hinge_stiffness` | `0` | Above 0, pulls the lid back toward closed |
| `collision.*` | hull / decomposition | Mesh approximation per body. Shampoo and waisted bottles automatically switch to `convexDecomposition` |
| `friction_*` | 0.8 / 0.6 | Plastic-on-gripper friction |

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

## Cap baseline calibration

`CapParams` defaults rebuild a GrabCAD 28/410 flip-top cap. The reference is modelled as one solid with the lid open 180°, so we open ours to 180° to compare:

| | x range | y range | z range | volume |
|---|---|---|---|---|
| reference | −15.18 … 47.25 | ±15.25 | 0 … 20.80 | 3882 mm³ |
| ours | −15.25 … 47.50 | ±15.25 | 0 … 20.80 | ~4310 mm³ |

The volume is about 11% high because we don't model the internal neck thread.

## Assumptions and simplifications

- **The living hinge is a rigid revolute joint.** The real cap's snap open/closed (butterfly hinge) isn't simulated. Use `hinge_stiffness` for a simple spring-back.
- **Bottles are solid.** Mass uses an *effective* density (`bottle.density_g_cm3`, default 0.15 g/cm³ ≈ a partly-filled bottle, ~30–55 g). The caps use polypropylene (0.90 g/cm³).
- No threads: the neck is a plain cylinder inside the cap skirt. The cap is welded to the bottle and can't be unscrewed.
- `lid_hinge` has `collisionEnabled = false`, so the lid doesn't collide with the cap base or bottle it's attached to. This prevents jitter where they touch, and the joint limits stop it from swinging through.
- Every lid hinges at one edge. The slide's "symmetric" (centre-hinged) lid isn't implemented yet.
- `rect` bottles use a superellipse stand-in for a rounded rectangle, which keeps the loft into the round neck twist-free.

## Next steps

- [ ] Load `v00_round_ref_cap.usda` in Isaac Sim with `base_mode: fixed` and confirm the Franka can open it
- [ ] Random sampler (`--n 100 --seed 0`) over parameter ranges instead of a hand-written list
- [ ] More lid types (`center_hinge`, `pin_hinge_flap`, `screw`)
- [ ] Test set: real bottles/caps (measured, or GrabCAD models split into bottle + cap + lid)
