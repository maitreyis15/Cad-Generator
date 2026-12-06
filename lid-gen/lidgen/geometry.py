"""CadQuery geometry for a two-body flip-top cap (base + lid), built in the closed pose."""
from __future__ import annotations

import math
import cadquery as cq

from .params import CapParams


# ---------------------------------------------------------------- outlines
def _outline(p: CapParams, h: float, z0: float, inset: float = 0.0) -> cq.Workplane:
    """Prism of the cap outline (optionally inset by `inset`) from z0 to z0+h."""
    w, d = p.width - 2 * inset, p.d - 2 * inset #calculate width and depth with inset
    wp = cq.Workplane("XY", origin=(0, 0, z0)) #creates workplane in CadQuery
    if p.outline == "circle":
        return wp.circle(w / 2).extrude(h) #circle outline
    if p.outline == "oval":
        return wp.ellipse(w / 2, d / 2).extrude(h) #oval outline
    r = max(p.corner_r - inset, 0.3) #corner radius cannot be smaller than 0.3 mm
    return wp.rect(w, d).extrude(h).edges("|Z").fillet(r) #rectangular outline with filleted corners


def _dome(p: CapParams, z_top: float) -> cq.Workplane:
    #smooth bulge that rises dome_rise at the centre and meets flat lid top
    """Ellipsoidal dome sitting on z_top, clipped to the outline footprint."""
    k = 1.45 if p.outline == "rounded_rect" else 1.05  # ellipse must cover the outline
    #c and zc covers vertizal size and center height
    c = p.dome_rise / (1 - math.sqrt(1 - 1 / k**2))
    zc = z_top + p.dome_rise - c
    sph = cq.Solid.makeSphere(1.0, angleDegrees1=-90, angleDegrees2=90) #sphere of radius 1
    ell = sph.transformGeometry(
        cq.Matrix([[p.width / 2 * k, 0, 0, 0], [0, p.d / 2 * k, 0, 0], [0, 0, c, zc]])
    ) #matrix stretches it
    clip = _outline(p, p.dome_rise + 0.01, z_top - 0.005).val()  #trimmed to lid's footprint
    return cq.Workplane().add(ell.intersect(clip))


# ---------------------------------------------------------------- bodies
def build_base(p: CapParams) -> cq.Workplane:
    body = _outline(p, p.base_h, 0) #creates the base of the cap 
    cavity = _outline(p, p.base_h - p.deck_t, 0, inset=p.wall) #creates the cavity for the deck
    body = body.cut(cavity)  

    # nozzle on the deck + orifice through deck and nozzle
    nozzle = cq.Workplane().add(
        cq.Solid.makeCone(p.nozzle_d_bottom / 2, p.nozzle_d_top / 2, p.nozzle_h, #makes a tapered cylinder on z=base_h
                          pnt=cq.Vector(0, 0, p.base_h))
    )
    body = body.union(nozzle)
    hole = cq.Workplane("XY", origin=(0, 0, p.base_h - p.deck_t - 0.1)).circle(p.orifice_d / 2)\
    .extrude(p.deck_t + p.nozzle_h + 0.2) #hole with 0.1 mm extra depth to ensure it cuts through the deck
    body = body.cut(hole) #cuts the hole through the deck and nozzle

    # thumb notch at the front (-x) top edge so a finger/gripper can get under the lid
    if p.thumb_notch_r > 0: #sets geometry for the thumb notch if it is enabled (thumb_notch_r > 0)
        notch = cq.Workplane("XY", origin=(-p.width / 2, 0, p.base_h - p.thumb_notch_h)) \
            .circle(p.thumb_notch_r).extrude(p.thumb_notch_h + 0.1)
        body = body.cut(notch) #cuts the thumb notch from the body (extruded cut)

    # hinge web, lower half (belongs to base)
    hx0 = p.width / 2 - p.wall #small block on the hinge side of the base to connect to the lid, width is half the width of the cap minus the wall thickness
    web = cq.Workplane("XY").box(p.hinge_gap / 2 + p.wall, p.hinge_w, 2.0, centered=(False, True, False)) \
        .translate((hx0, 0, p.base_h - 2.0)) #joint sits right at web's outer edge
    return body.union(web)


def build_lid(p: CapParams) -> cq.Workplane:
    z0 = p.base_h #bottom the lid sits on the top of the base
    shell = _outline(p, p.lid_h, z0) #build the shell of the lid (extruded outline)
    inner = _outline(p, p.lid_h - p.lid_top_t, z0 - 0.01, inset=p.wall) #build the inner cavity of the lid (extruded outline with inset)
    lid = shell.cut(inner)
    z_top = z0 + p.lid_h #top of the lid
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

    v.validate() #last rules check
    cap_base, lid = build_base(v.cap), build_lid(v.cap) #bulid the base and lid of the cap in Cad Query
    z0 = v.cap_z0
    parts = {"cap_base": cap_base.translate((0, 0, z0)), "lid": lid.translate((0, 0, z0))} #translate parts to world coordinates
    if v.bottle:
        parts["bottle"] = build_bottle(v.bottle, v.neck_top)
    ox, oy, oz = v.cap.hinge_axis_origin #hinge origin in the cap's local frame
    return parts, (ox, oy, oz + z0) #returns dictionary of CadQuery objects in world coordinates


def open_lid_at(lid: cq.Workplane, hinge_origin, angle_deg: float) -> cq.Workplane: #rotate the lid about the hinge axis (+y) — positive opens toward +x, hinge origin is in world coordinates
    o = cq.Vector(*hinge_origin) #hinge origin in world coordinates 
    return lid.rotate(o, o + cq.Vector(0, 1, 0), angle_deg)
