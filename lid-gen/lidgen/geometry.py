"""CadQuery geometry for a two-body flip-top cap (base + lid), built in the closed pose."""
from __future__ import annotations

import math
import cadquery as cq

from .params import CapParams


# ---------------------------------------------------------------- outlines
def _outline(p: CapParams, h: float, z0: float, inset: float = 0.0) -> cq.Workplane:
    """Prism of the cap outline (optionally inset by `inset`) from z0 to z0+h."""
    w, d = p.width - 2 * inset, p.d - 2 * inset
    wp = cq.Workplane("XY", origin=(0, 0, z0))
    if p.outline == "circle":
        return wp.circle(w / 2).extrude(h)
    if p.outline == "oval":
        return wp.ellipse(w / 2, d / 2).extrude(h)
    r = max(p.corner_r - inset, 0.3)
    return wp.rect(w, d).extrude(h).edges("|Z").fillet(r)


def _dome(p: CapParams, z_top: float) -> cq.Workplane:
    """Ellipsoidal dome sitting on z_top, clipped to the outline footprint."""
    k = 1.45 if p.outline == "rounded_rect" else 1.05  # ellipse must cover the outline
    c = p.dome_rise / (1 - math.sqrt(1 - 1 / k**2))
    zc = z_top + p.dome_rise - c
    sph = cq.Solid.makeSphere(1.0, angleDegrees1=-90, angleDegrees2=90)
    ell = sph.transformGeometry(
        cq.Matrix([[p.width / 2 * k, 0, 0, 0], [0, p.d / 2 * k, 0, 0], [0, 0, c, zc]])
    )
    clip = _outline(p, p.dome_rise + 0.01, z_top - 0.005).val()
    return cq.Workplane().add(ell.intersect(clip))


# ---------------------------------------------------------------- bodies
def build_base(p: CapParams) -> cq.Workplane:
    body = _outline(p, p.base_h, 0)
    cavity = _outline(p, p.base_h - p.deck_t, 0, inset=p.wall)
    body = body.cut(cavity)

    # nozzle on the deck + orifice through deck and nozzle
    nozzle = cq.Workplane().add(
        cq.Solid.makeCone(p.nozzle_d_bottom / 2, p.nozzle_d_top / 2, p.nozzle_h,
                          pnt=cq.Vector(0, 0, p.base_h))
    )
    body = body.union(nozzle)
    hole = cq.Workplane("XY", origin=(0, 0, p.base_h - p.deck_t - 0.1)).circle(p.orifice_d / 2) \
        .extrude(p.deck_t + p.nozzle_h + 0.2)
    body = body.cut(hole)

    # thumb notch at the front (-x) top edge so a finger/gripper can get under the lid
    if p.thumb_notch_r > 0:
        notch = cq.Workplane("XY", origin=(-p.width / 2, 0, p.base_h - p.thumb_notch_h)) \
            .circle(p.thumb_notch_r).extrude(p.thumb_notch_h + 0.1)
        body = body.cut(notch)

    # hinge web, lower half (belongs to base)
    hx0 = p.width / 2 - p.wall
    web = cq.Workplane("XY").box(p.hinge_gap / 2 + p.wall, p.hinge_w, 2.0, centered=(False, True, False)) \
        .translate((hx0, 0, p.base_h - 2.0))
    return body.union(web)


def build_lid(p: CapParams) -> cq.Workplane:
    z0 = p.base_h
    shell = _outline(p, p.lid_h, z0)
    inner = _outline(p, p.lid_h - p.lid_top_t, z0 - 0.01, inset=p.wall)
    lid = shell.cut(inner)
    z_top = z0 + p.lid_h
    if p.top == "dome":
        lid = lid.union(_dome(p, z_top))

    # plug pin that seals the orifice (0.2 mm radial clearance for collision)
    inner_top = z_top - p.lid_top_t
    pin_bottom = p.base_h + p.nozzle_h - 1.5
    pin = cq.Workplane("XY", origin=(0, 0, pin_bottom)).circle(p.orifice_d / 2 - 0.2) \
        .extrude(inner_top - pin_bottom + 0.05)
    lid = lid.union(pin)

    # lift tab on the front edge
    if p.lift_tab > 0:
        tab = cq.Workplane("XY").box(p.lift_tab + p.wall, min(10.0, p.d * 0.35), 1.0,
                                     centered=(False, True, False)) \
            .translate((-p.width / 2 - p.lift_tab, 0, z0))
        lid = lid.union(tab)

    # hinge web, upper half (belongs to lid)
    web = cq.Workplane("XY").box(p.hinge_gap / 2 + p.wall, p.hinge_w, 1.2, centered=(False, True, False)) \
        .translate((p.width / 2 - p.wall, 0, z0))
    return lid.union(web)


def open_lid(lid: cq.Workplane, p: CapParams, angle_deg: float) -> cq.Workplane:
    """Rotate the lid about the hinge axis (+y) — positive opens toward +x."""
    o = cq.Vector(*p.hinge_axis_origin)
    return lid.rotate(o, o + cq.Vector(0, 1, 0), angle_deg)


def build(p: CapParams):
    p.validate()
    return build_base(p), build_lid(p)


def build_variation(v):
    """Return {'bottle'?, 'cap_base', 'lid'} in world coordinates (closed pose), plus the hinge origin."""
    from .bottle import build_bottle

    v.validate()
    cap_base, lid = build_base(v.cap), build_lid(v.cap)
    z0 = v.cap_z0
    parts = {"cap_base": cap_base.translate((0, 0, z0)), "lid": lid.translate((0, 0, z0))}
    if v.bottle:
        parts["bottle"] = build_bottle(v.bottle, v.neck_top)
    ox, oy, oz = v.cap.hinge_axis_origin
    return parts, (ox, oy, oz + z0)


def open_lid_at(lid: cq.Workplane, hinge_origin, angle_deg: float) -> cq.Workplane:
    o = cq.Vector(*hinge_origin)
    return lid.rotate(o, o + cq.Vector(0, 1, 0), angle_deg)
