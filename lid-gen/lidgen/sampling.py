"""Turn the `sampling:` ranges in the config into concrete, buildable variations
(same idea as pushbutton-gen's sampling.py).


    bottle width -> depth -> neck (fraction of the narrowest body width)
    neck -> cap opening (+ clearance) -> cap width/depth
    cap size -> hinge width, nozzle, orifice

"""
from __future__ import annotations

import numpy as np

from .params import Variation


def _u(rng, r): # uniform random in a range or a single value; returns float
    """r = numbe -> itself; r = [lo, hi] -> uniform(lo, hi); r = (lo, hi) -> uniform(lo, hi)"""
    if isinstance(r, (int, float)):
        return float(r)
    lo, hi = r
    return float(rng.uniform(lo, hi)) #every value equally likely


def _pick(rng, options): #handles choices for dict or list
    """options = single value -> itself; options = dict -> weighted choice"""
    if isinstance(options, str):
        return options
    if isinstance(options, dict):
        keys = list(options)
        w = np.array([options[k] for k in keys], float)
        return keys[rng.choice(len(keys), p=w / w.sum())]
    return options[rng.integers(len(options))]


def _r(x, nd=2): #rounds to two decimals
    return round(float(x), nd)


def sample_bottle(rng, s: dict) -> dict:
    shape = _pick(rng, s["shape"]) #picks bottle type 
    w = _u(rng, s["width"]) #picks width (along x, hindge side)
    b = {"shape": shape, "width": _r(w), "body_h": _r(_u(rng, s["body_h"])),
         "shoulder_h": _r(_u(rng, s["shoulder_h"])), "taper": _r(_u(rng, s.get("taper", 0)), 3)} #heights and taper
    d = w if shape == "round" else w * _u(rng, s["depth_ratio"]) #never deeper than it is wide
    if shape != "round": #shapes that are not round have a depth
        b["depth"] = _r(d)
    if shape == "rect": #rectangular bottles have a corner radius
        b["corner_r"] = _r(min(w, d) * _u(rng, s["corner_r_rel"]))
    if shape == "shampoo": #shampoo bottles have an asymmetry and a waist
        b["asym"] = _r(_u(rng, s["shampoo_asym"]), 3)
        b["waist"] = _r(_u(rng, s["shampoo_waist"]), 3)
    narrowest = min(w, d) * (1 - b["taper"]) * (1 - b.get("waist", 0)) #the narrowest part of the bottle
    neck = narrowest * _u(rng, s["neck_d_rel"]) #neck diameter is a fraction of the narrowest part
    b["neck_d"] = _r(float(np.clip(neck, *s.get("neck_d_mm", [16, 45])))) #np.clip ensures the neck diameter is within a certain range so that it is realistic 
    return b


def sample_cap(rng, s: dict, neck_d: float, wall: float = 1.2) -> dict:
    outline = _pick(rng, s["outline"]) #picks the outline of the cap (circle, oval, rect, rounded_rect)
    top = _pick(rng, s["top"]) #picks the top of the cap (flat, dome, etc.)
    opening = neck_d + _u(rng, s["neck_clearance"])     # inside of the skirt
    minor = opening + 2 * wall                          # smaller footprint dimension
    c = {"outline": outline, "top": top}  #creates cap dictionary
    if outline == "circle": #circular caps have a constant width
        c["width"] = _r(minor)
    else:
        aspect = _u(rng, s["oval_aspect"] if outline == "oval" else s["rect_aspect"]) #aspect ratio for oval or rectangular caps
        c["width"], c["depth"] = _r(minor * aspect), _r(minor) #defines width and depth of the cap
        if outline == "rounded_rect": #rounder rectangular caps have a corner radius
            c["corner_r"] = _r(minor * _u(rng, s["corner_r_rel"])) #defines corner radius
    c["base_h"] = _r(_u(rng, s["base_h"])) #base height picked freely
    c["lid_h"] = _r(_u(rng, s["lid_h"])) #lid height picked freely
    if top == "dome": #dome rise is only estimated for domed tops because it has to be above zero and less than the lid height
        c["dome_rise"] = _r(_u(rng, s["dome_rise"]))

    # nozzle scales with the cap; its height must leave room under the lid
    nb = float(np.clip(minor * _u(rng, s["nozzle_d_rel"]), 5.0, 14.0)) #nozzle base, 25-35% ofthe cap width
    c["nozzle_d_bottom"] = _r(nb) #bottom diameter of the nozzle
    c["nozzle_d_top"] = _r(nb * 0.78) #top is 78% of the base and hole
    c["orifice_d"] = _r(nb * 0.42) #orifice diameter is 42% of the base diameter
    c["nozzle_h"] = _r(min(_u(rng, s["nozzle_h"]), c["lid_h"] - 1.2 - 0.5))

    c["hinge_w"] = _r(minor * _u(rng, s["hinge_w_rel"])) #30-50% of the short side
    c["open_limit_deg"] = _r(_u(rng, s["open_limit_deg"]), 1)
    c["thumb_notch_r"] = _r(_u(rng, s["thumb_notch_r"])) if rng.random() < s.get("thumb_notch_prob", 1) else 0.0 #sets 80% chance of there not being a thumb notch, 0.0 means that it is skipped in geometry.py
    c["lift_tab"] = _r(_u(rng, s["lift_tab"])) if rng.random() < s.get("lift_tab_prob", 0) else 0.0 #sets 0% chance of there not being a lift tab, 0.0 means that it is skipped in geometry.py
    return c


def sample_variations(cfg: dict, count: int | None = None, seed: int | None = None):
    """Yield `count` valid Variation objects. Each yield is one fresh draw; the caller may ask
    for a replacement (e.g. if CAD fails) by calling next() again — sampling just continues."""
    s = cfg["sampling"]
    count = int(count if count is not None else s.get("count", 20)) #lets --count overrride
    seed = int(seed if seed is not None else s.get("seed", 0)) #lets --seed override
    rng = np.random.default_rng(seed) #defines random generator, this is why the same seed plus same config will generate the same objects
    prefix = s.get("prefix", "lid")
    max_tries = int(s.get("max_tries", 200)) * max(count, 1) #clear error after 200 attempts at generating a valid object per object that is requested

    made = tries = 0 #counts finished objects and total attempts
    while made < count:
        tries += 1 #counts rejected one
        if tries > max_tries: #errors after 200 attempts per requested object
            raise RuntimeError(f"only {made}/{count} valid samples after {tries} draws; "
                               f"check the ranges in the sampling: block")
        bottle = sample_bottle(rng, s["bottle"]) #generates ranges for the bottle
        cap = sample_cap(rng, s["cap"], bottle["neck_d"]) #generates ranges for the cap based on the neck diameter of the bottle
        # realism: the cap shouldn't hang far past the bottle body
        if cap["width"] > bottle["width"] + 2 or cap.get("depth", cap["width"]) > bottle.get("depth", bottle["width"]) + 2:
            continue
        name = f"{prefix}_{made:03d}_{bottle['shape']}_{cap['outline']}_{cap['top']}" #naming convention of the files, used in export.py and usd_export.py
        try: #hand off to params.py
            v = Variation.from_spec({"name": name, "bottle": bottle, "cap": cap,
                                     "notes": f"sampled seed={seed} draw={tries}"}) #creates a Variation object from the sampled parameters, everything needed to create one bottle
            v.validate() #checks every rule (under 85mm tall, etc.) and raises ValueError if any rule is violated
        except ValueError:
            continue
        ok = yield v #if it passes validation
        if ok is not False:   # caller sends False when the CAD build failed -> redraw this slot
            made += 1