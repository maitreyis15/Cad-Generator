"""Generate bottle + flip-top cap objects.

    python scripts/generate.py                        # random set from the sampling: block (default)
    python scripts/generate.py --count 200 --seed 7   # override how many / which random set
    python scripts/generate.py --mode list            # the hand-written variations: list instead
    python scripts/generate.py --mode list --only v00_round_ref_cap
    python scripts/generate.py --no-preview           # faster: skip the preview images

Per object: <name>.usda (Isaac Sim), <name>.step (all bodies), bottle/cap_base/lid.step,
object.json and preview.png. What gets written is set by the `output:` block in the config.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1])) #finds the lidgen package
from lidgen.params import Variation  #from params.py
from lidgen.geometry import build_variation, open_lid_at  #both from geometry.py
from lidgen.export import export_variation  #from export.py
from lidgen.render import preview, contact_sheet  #from render.py
from lidgen.sampling import sample_variations #from sampling.py

COLORS = {"bottle": "#5d8aa8", "cap_base": "#7f8c8d", "lid": "#c0392b"}
MAX_SHEET = 24  # max variations turned into a png


def render(v: Variation, parts: dict, hinge, out_png: Path):
    def scene(angle):
        return [(open_lid_at(wp, hinge, angle).val() if n == "lid" else wp.val(), COLORS[n])
                for n, wp in parts.items()]
    lim = v.cap.open_limit_deg
    preview(
        [("closed", scene(0), (20, -60)),
         ("open 100°", scene(min(100.0, lim)), (15, -100)),
         (f"open {lim:.0f}° (limit)", scene(lim), (30, -60))],
        out_png,
        title=f"{v.name}  |  bottle: {v.bottle.shape if v.bottle else '-'}  |  cap: {v.cap.outline}, {v.cap.top}",
    )


def make_one(v: Variation, cfg: dict, out: Path, do_preview: bool) -> dict:
    parts, hinge = build_variation(v) #cadQuery builds this
    meta = export_variation(v, parts, hinge, out / v.name, cfg) #how the files are written
    if do_preview:
        render(v, parts, hinge, out / v.name / "preview.png") #picture do " --no-preview" to save time
    bb = meta["bbox_closed_mm"]
    return {"name": v.name,
            "bottle": v.bottle.shape if v.bottle else None,
            "cap": f"{v.cap.outline}/{v.cap.top}",
            "size_xyz_mm": [round(bb[1] - bb[0], 1), round(bb[3] - bb[2], 1), round(bb[5] - bb[4], 1)],
            "mass_g": round(sum(meta["mass_g"].values()), 1),
            "open_limit_deg": v.cap.open_limit_deg}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/variations.yaml")
    ap.add_argument("--out", default="output")
    ap.add_argument("--mode", choices=["sample", "list"], default="sample",
                    help="sample = random from sampling: (default), list = the variations: list")
    ap.add_argument("--count", type=int, default=None, help="sample mode: how many (default from config)")
    ap.add_argument("--seed", type=int, default=None, help="sample mode: random seed (default from config)")
    ap.add_argument("--only", default=None, help="list mode: build just this name")
    ap.add_argument("--no-preview", action="store_true")
    args = ap.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text()) #reads the config file
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True) #generates output folder if it doesn't exist
    summary, t0 = [], time.time() #summary line - one row per object

    if args.mode == "list":
        for spec in cfg.get("variations", []):
            if args.only and spec["name"] != args.only:
                continue
            row = make_one(Variation.from_spec(spec), cfg, out, not args.no_preview)
            summary.append(row)
            print("ok ", row)
    else:
        gen = sample_variations(cfg, args.count, args.seed) #creates generator for random variations
        v = next(gen, None) #generater first object
        while v is not None:
            try: #attempts the build with CadQuery
                row = make_one(v, cfg, out, not args.no_preview)
            except Exception as e:  # rare CAD failure (e.g. a fillet) -> skip and draw a replacement
                print(f"skip {v.name}: {type(e).__name__}: {e}")
                v = _send(gen, False)
                continue
            summary.append(row)
            print(f"ok  [{len(summary)}] {row['name']}  {row['size_xyz_mm']} mm  {row['mass_g']} g")  #progres line that is shown for each build
            v = _send(gen, True)

    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    if not args.no_preview and not args.only and summary:
        pngs = [out / r["name"] / "preview.png" for r in summary[:MAX_SHEET]]
        contact_sheet(pngs, out / "all_variations.png")
    print(f"done: {len(summary)} objects in {time.time() - t0:.0f} s -> {out.resolve()}")


def _send(gen, ok):
    try:
        return gen.send(ok)
    except StopIteration:
        return None


if __name__ == "__main__":
    main()