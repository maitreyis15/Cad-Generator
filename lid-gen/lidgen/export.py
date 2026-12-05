"""Write a variation to disk: STEP per body, an assembly STEP, the Isaac Sim USDA and object.json."""
from __future__ import annotations

import json
import math
from pathlib import Path

import cadquery as cq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

from .params import Variation


def _mass_g(shape: cq.Shape, density_g_cm3: float) -> float:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    return props.Mass() / 1000.0 * density_g_cm3  # mm^3 -> cm^3 -> g


def _bbox(s: cq.Shape):
    # OCC's BoundingBox is loose on B-spline faces, so measure the tessellation instead
    v, _ = s.tessellate(0.05)
    xs, ys, zs = zip(*((p.x, p.y, p.z) for p in v))
    return [round(x, 2) for x in (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))]


def save_assembly(parts: dict, path: Path, mode: str = "multibody", name: str = "asm") -> None:
    """multibody = one part with several bodies (opens cleanly in SolidWorks, like pushbutton-gen);
    assembly  = a STEP assembly with separate components you can mate."""
    if mode == "multibody":
        try:
            from OCP.Interface import Interface_Static
            from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
            Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
            Interface_Static.SetCVal_s("write.step.unit", "MM")
            # one part, not an assembly: cq's default writer nests each body as a sub-product,
            # which SolidWorks shows as an empty / wireframe-only file
            Interface_Static.SetIVal_s("write.step.assembly", 0)
            w = STEPControl_Writer()
            w.Transfer(cq.Compound.makeCompound([wp.val() for wp in parts.values()]).wrapped, STEPControl_AsIs)
            w.Write(str(path))
            return
        except Exception as e:  # very different OCP version: fall back to an assembly
            print(f"    (multibody STEP not available: {e}; writing an assembly instead)")
    asm = cq.Assembly(name=name)
    for n, wp in parts.items():
        asm.add(wp, name=n)
    asm.export(str(path))


def export_variation(v: Variation, parts: dict, hinge_origin, out_dir: Path, cfg: dict) -> dict:
    out_cfg = cfg.get("output", {})
    phys = cfg.get("physics", {})
    out_dir.mkdir(parents=True, exist_ok=True)

    if out_cfg.get("step_parts", True):
        for n, wp in parts.items():
            cq.exporters.export(wp, str(out_dir / f"{n}.step"))
    if out_cfg.get("step_assembly", True):
        save_assembly(parts, out_dir / f"{v.name}.step", out_cfg.get("assembly_mode", "multibody"), v.name)
    if out_cfg.get("usd", True):
        from .usd_export import write_variation_usd
        write_variation_usd(str(out_dir / f"{v.name}.usda"), v, parts, hinge_origin,
                            phys if phys.get("enabled", True) else None)

    dens = {"bottle": v.bottle.density_g_cm3 if v.bottle else 0, "cap_base": v.cap.density_g_cm3,
            "lid": v.cap.density_g_cm3}
    allp = None
    for wp in parts.values():
        allp = wp.val() if allp is None else allp.fuse(wp.val())
    meta = {
        "name": v.name,
        "notes": v.notes,
        "cap": v.cap.to_dict(),
        "bottle": None if not v.bottle else dict(v.bottle.__dict__),
        "cap_z0_mm": round(v.cap_z0, 3),
        "joint": {
            "name": "lid_hinge", "type": "revolute", "axis": [0, 1, 0],
            "origin_m": [round(c / 1000, 6) for c in hinge_origin],
            "limits_deg": [0.0, v.cap.open_limit_deg],
            "limits_rad": [0.0, round(math.radians(v.cap.open_limit_deg), 6)],
            "closed_at": 0.0,
            "positive_direction": "opens lid up and toward +x",
        },
        "mass_g": {n: round(_mass_g(wp.val(), dens[n]), 2) for n, wp in parts.items()},
        "bbox_closed_mm": _bbox(allp),
    }
    (out_dir / "object.json").write_text(json.dumps(meta, indent=2))
    return meta