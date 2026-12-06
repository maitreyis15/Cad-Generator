"""Bottle body generator: body outline -> shoulder -> circular neck, built as one loft.

Every cross-section is a closed spline through the same number of points, parametrised by
the same angle, so the loft from (say) a rectangle into the round neck never twists.
"""
from __future__ import annotations

import math
import numpy as np
import cadquery as cq

from .params import BottleParams

N_PTS = 48


def _superellipse(a: float, b: float, n: float, th: np.ndarray) -> np.ndarray: #generates a shape between an ellsipse and a rectangle
    c, s = np.cos(th), np.sin(th)
    x = a * np.sign(c) * np.abs(c) ** (2 / n)
    y = b * np.sign(s) * np.abs(s) ** (2 / n)
    return np.stack([x, y], 1)


def outline_points(b: BottleParams, th: np.ndarray) -> np.ndarray: #body cross section for each shape
    """Body cross-section at full size (before taper/waist)."""
    w = b.width
    d = w if b.shape == "round" else b.depth #round ignores depth, other shapes use it
    if b.shape in ("round", "ellipse"): 
        return np.stack([w / 2 * np.cos(th), d / 2 * np.sin(th)], 1) #equal width and depth for round, ellipse uses width and depth
    if b.shape == "rect":
        # superellipse stand-in for a rounded rectangle: sharper exponent = smaller corner radius
        n = float(np.clip(4 + 14 * (1 - 2 * b.corner_r / min(w, d)), 3.0, 14.0)) #includes cornder radius here
        return _superellipse(w / 2, d / 2, n, th)
    # shampoo: soft "pebble" outline, one face fuller than the other
    pts = _superellipse(w / 2, d / 2, 2.6, th)
    pts[:, 1] *= 1 + b.asym * (-np.sin(th)).clip(0)  # -y side bulges out
    return pts


def _wire(pts2d: np.ndarray, z: float) -> cq.Wire:
    #turns points into closed curve lines
    vecs = [cq.Vector(float(x), float(y), z) for x, y in pts2d]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(vecs, periodic=True)])


def build_bottle(b: BottleParams, neck_top: float) -> cq.Workplane:
    # avoid hitting exact 0/90° so the superellipse spline has no duplicate-ish points
    th = np.linspace(0, 2 * np.pi, N_PTS, endpoint=False) + np.pi / N_PTS #48 evenly spaced points
    body = outline_points(b, th)
    neck = np.stack([b.neck_d / 2 * np.cos(th), b.neck_d / 2 * np.sin(th)], 1)
    # shoulder ends on a slightly wider circle than the neck so the neck cylinder unions cleanly
    sh_top = neck * (1 + 3.0 / b.neck_d) #1.55 mm bigger than the neck diameter, so that the shoulder and neck union cleanly

    # Body and shoulder are lofted separately: one loft through unevenly spaced sections
    # lets the B-spline surface overshoot between them by several mm.
    body_w = []
    for u in np.linspace(0, 1, 9):     #9 body profiles                   # body: taper + waist
        s = (1 - b.taper * u) * (1 - b.waist * math.sin(math.pi * u) ** 2) #combines taper and waist
        body_w.append(_wire(body * s, u * b.body_h)) #creates a wire for each body profile
    top = body * (1 - b.taper) #top of the body after taper
    sh_w = [_wire(top, b.body_h)] #creates a wire for the top of the body
    for t in np.linspace(0, 1, 7)[1:]:                    # shoulder: ease body -> neck
        e = t * t * (3 - 2 * t) #smoothstep easing function for the shoulder
        sh_w.append(_wire((1 - e) * top + e * sh_top, b.body_h + t * b.shoulder_h))

    if b.taper == 0 and b.waist == 0:                     # prism body: extrude, no loft wiggle
        body_solid = cq.Solid.extrudeLinear(cq.Face.makeFromWires(body_w[0]), cq.Vector(0, 0, b.body_h)) #will generate a straight body
    else:
        body_solid = cq.Solid.makeLoft(body_w, ruled=False) #shaped body: loft through all 9 profiles
    zs = b.body_h + b.shoulder_h #shoulder lofted separetely, so the top of the shoulder is at zs
    out = cq.Workplane().add(body_solid).union(cq.Workplane().add(cq.Solid.makeLoft(sh_w, ruled=False))) #add shoulder to the body
    out = out.union(cq.Workplane("XY", origin=(0, 0, zs - 0.5)).circle(b.neck_d / 2).extrude(neck_top - zs + 0.5)) #neck and support ring (0.5 mm overlap to ensure union)
    if b.support_ring:
        out = out.union(cq.Workplane("XY", origin=(0, 0, zs)).circle(b.neck_d / 2 + 1.8).extrude(1.0)) #support ring at the base of the neck
    return out
