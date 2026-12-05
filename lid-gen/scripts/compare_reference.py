"""Compare the calibrated baseline (v00) against the reference STEP.

The reference 28/410 cap is modelled as one solid in the as-molded (lid open 180°) pose,
so we open our baseline lid to 180° and compare bounding boxes, volume, and a side-by-side render.

    python scripts/compare_reference.py reference/flip_top_cap_28_410.step
"""
from __future__ import annotations

import sys
from pathlib import Path

import cadquery as cq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lidgen.params import CapParams  # noqa: E402
from lidgen.geometry import build, open_lid  # noqa: E402
from lidgen.render import preview  # noqa: E402


def bbox(s):
    b = s.BoundingBox()
    return [round(v, 2) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)]


def main(ref_path: str, out="output/compare_reference.png"):
    ref = cq.importers.importStep(ref_path).val()
    p = CapParams(name="v00_ref_28_410")
    base, lid = build(p)
    ours = base.val().fuse(open_lid(lid, p, 180).val())
    print(f"{'':10s}{'xmin':>8s}{'xmax':>8s}{'ymin':>8s}{'ymax':>8s}{'zmin':>8s}{'zmax':>8s}{'vol mm3':>10s}")
    for n, s in (("reference", ref), ("ours", ours)):
        print(f"{n:10s}" + "".join(f"{v:8.2f}" for v in bbox(s)) + f"{s.Volume():10.0f}")
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    preview([("reference (GrabCAD 28/410)", [(ref, "#2980b9")], (30, -60)),
             ("ours v00 @180°", [(ours, "#c0392b")], (30, -60))], out, title="baseline calibration")
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "reference/flip_top_cap_28_410.step")
