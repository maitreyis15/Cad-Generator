"""Write a variation to disk: STEP per body, an assembly STEP, the Isaac Sim USDA and object.json."""
from __future__ import annotations

import json
import math
from pathlib import Path

import cadquery as cq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

from .params import Variation


def _mass_g(shape: cq.Shape, density_g_cm3: float) -> float: #mass from exact CAD volume
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    return props.Mass() / 1000.0 * density_g_cm3  # mm^3 -> cm^3 -> g


def _bbox(s: cq.Shape):
    # OCC's BoundingBox is loose on B-spline faces, so measure the tessellation instead
    v, _ = s.tessellate(0.05) #turns solid into triangles
    xs, ys, zs = zip(*((p.x, p.y, p.z) for p in v)) #splits points into x, y, z coordinates
    return [round(x, 2) for x in (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))] #xmin, x_max, y_min, y_max, z_min, z_max in mm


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
            Interface_Static.SetIVal_s("write.step.assembly", 0) #all bodies go into one part with three solid bodies
            w = STEPControl_Writer()
            w.Transfer(cq.Compound.makeCompound([wp.val() for wp in parts.values()]).wrapped, STEPControl_AsIs) #three solids into one coontainer shape
            w.Write(str(path))
            return
        except Exception as e:  # very different OCP version: fall back to an assembly
            print(f"    (multibody STEP not available: {e}; writing an assembly instead)")
    asm = cq.Assembly(name=name)
    for n, wp in parts.items():
        asm.add(wp, name=n)
    asm.export(str(path))


def export_variation(v: Variation, parts: dict, hinge_origin, out_dir: Path, cfg: dict) -> dict:
    #read the config block for output options, create the output directory, and export the parts and assembly in STEP format, as well as USD and JSON metadata.
    out_cfg = cfg.get("output", {})
    phys = cfg.get("physics", {})
    out_dir.mkdir(parents=True, exist_ok=True)

    if out_cfg.get("step_parts", True):
        for n, wp in parts.items():
            cq.exporters.export(wp, str(out_dir / f"{n}.step")) #export each part as a separate STEP file
    if out_cfg.get("step_assembly", True):
        save_assembly(parts, out_dir / f"{v.name}.step", out_cfg.get("assembly_mode", "multibody"), v.name) #naming convention of the assembly STEP file, used in export.py and usd_export.py
    if out_cfg.get("usd", True):
        from .usd_export import write_variation_usd
        write_variation_usd(str(out_dir / f"{v.name}.usda"), v, parts, hinge_origin, #
                            phys if phys.get("enabled", True) else None) #passes file path, the variation, the parts, the hinge origin, and the physics config to the USD export function

    dens = {"bottle": v.bottle.density_g_cm3 if v.bottle else 0, "cap_base": v.cap.density_g_cm3,
            "lid": v.cap.density_g_cm3} #density of each part
    allp = None
    for wp in parts.values():
        allp = wp.val() if allp is None else allp.fuse(wp.val()) #merges all parts into one shape (only used for measuring)
    #builds object.json metadata with the name, notes, cap and bottle parameters, hinge joint info, mass of each part, and bounding box of the whole object
    meta = {
        "name": v.name,
        "notes": v.notes,
        "cap": v.cap.to_dict(),
        "bottle": None if not v.bottle else dict(v.bottle.__dict__),
        "cap_z0_mm": round(v.cap_z0, 3), #how high the cap sits above the table (0 if no bottle)
        "joint": { #hinge description
            "name": "lid_hinge", "type": "revolute", "axis": [0, 1, 0],
            "origin_m": [round(c / 1000, 6) for c in hinge_origin],
            "limits_deg": [0.0, v.cap.open_limit_deg],
            "limits_rad": [0.0, round(math.radians(v.cap.open_limit_deg), 6)],
            "closed_at": 0.0,
            "positive_direction": "opens lid up and toward +x",
        },
        "mass_g": {n: round(_mass_g(wp.val(), dens[n]), 2) for n, wp in parts.items()}, #grams for each body
        "bbox_closed_mm": _bbox(allp), #overall size when closed
    }
    (out_dir / "object.json").write_text(json.dumps(meta, indent=2)) #save and return
    return meta