"""Parameter definition + validation for a flip-top (hinged lid) cap.

All lengths in millimetres, angles in degrees. Frame convention (closed pose):
  - base sits on z=0, centred on the z axis
  - hinge is on the +x side, axis along +y
  - positive joint angle opens the lid up and over toward +x
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
import math #not needed

OUTLINES = ("circle", "oval", "rounded_rect") #must match bottle param in samplying.py
TOPS = ("flat", "dome")
MAX_GRASP_MM = 85.0  # Franka hand opening limit used across the project


@dataclass
class CapParams:
    name: str
    outline: str = "circle"        # circle | oval | rounded_rect
    width: float = 30.5            # footprint along x (hinge -> front)
    depth: float = 30.5            # footprint along y (ignored for circle)
    corner_r: float = 5.0          # rounded_rect only

    base_h: float = 17.5           # base height (deck top)
    wall: float = 1.2              # skirt wall thickness (base + lid)
    deck_t: float = 1.5            # base top deck thickness

    nozzle_d_bottom: float = 9.5
    nozzle_d_top: float = 7.4
    nozzle_h: float = 3.3
    orifice_d: float = 4.0

    lid_h: float = 5.0             # lid height excluding dome
    lid_top_t: float = 1.2
    top: str = "flat"              # flat | dome
    dome_rise: float = 0.0         # extra height at centre when top == dome

    hinge_w: float = 12.7          # width of hinge web along y
    hinge_gap: float = 1.75        # how far the hinge sits outside the outline
    open_limit_deg: float = 180.0  # upper joint limit

    thumb_notch_r: float = 4.5     # 0 disables; finger recess in base front
    thumb_notch_h: float = 2.5
    lift_tab: float = 0.0          # 0 disables; lip on lid front

    density_g_cm3: float = 0.90    # polypropylene
    notes: str = ""

    # ---- derived -------------------------------------------------------
    @property
    def d(self) -> float:
        return self.width if self.outline == "circle" else self.depth #depth is only used for non-circular caps

    @property
    def hinge_axis_origin(self):
        return (self.width / 2 + self.hinge_gap / 2, 0.0, self.base_h) #coordinates of the hinge axis origin in the cap's local frame

    @property
    def total_h(self) -> float:
        return self.base_h + self.lid_h + (self.dome_rise if self.top == "dome" else 0) #total height of the cap

    def footprint_max(self) -> float:
        return max(self.width + self.hinge_gap + self.lift_tab, self.d) #the widest that the cap will get

    def validate(self) -> None:
        errs = []
        if self.outline not in OUTLINES:
            errs.append(f"outline must be one of {OUTLINES}") #geometry.py will fail if the outline is not one of the expected values
        if self.top not in TOPS:
            errs.append(f"top must be one of {TOPS}") #geometry.py will fail if the top is not one of the expected values
        if self.top == "dome" and self.dome_rise <= 0:
            errs.append("dome top needs dome_rise > 0") #geometry.py will fail if the dome rise is 0
        if self.outline == "rounded_rect" and not (0 < self.corner_r < min(self.width, self.d) / 2):
            errs.append("corner_r must be in (0, min(width, depth)/2)") #geometry.py will fail if the corner radius is bigger than half the shape (CadQuery failure)
        if self.footprint_max() >= MAX_GRASP_MM:
            errs.append(f"largest footprint {self.footprint_max():.1f} mm >= {MAX_GRASP_MM} mm grasp limit") #object that robot cannot grip
        if self.nozzle_d_bottom + 2 * self.wall > min(self.width, self.d):
            errs.append("nozzle too wide for outline") #nozzle cannot be wider than the cap
        if self.orifice_d >= self.nozzle_d_top - 0.8:
            errs.append("orifice must be smaller than nozzle top (>=0.4 mm wall)") #hole cuts nozzle away
        inner_top = self.base_h + self.lid_h - self.lid_top_t
        if inner_top < self.base_h + self.nozzle_h + 0.3: #lid and nozzle will overlap
            errs.append("lid too short: inner top must clear nozzle by 0.3 mm")
        if self.hinge_w > min(self.width, self.d) * 0.6: #hinge cannot be wider than 60% of the cap
            errs.append("hinge_w too wide for outline")
        if not (30 <= self.open_limit_deg <= 200): #hinge cannot open more than 200 degrees or less than 30 degrees
            errs.append("open_limit_deg out of range [30, 200]")
        if errs:
            raise ValueError(f"[{self.name}] " + "; ".join(errs))

    def to_dict(self) -> dict:
        d = asdict(self)
        d["hinge_axis_origin_mm"] = list(self.hinge_axis_origin)
        d["footprint_max_mm"] = round(self.footprint_max(), 2)
        d["total_h_mm"] = round(self.total_h, 2)
        return d

    @property
    def neck_opening(self) -> float:
        """Largest neck diameter that fits inside the cap skirt."""
        return min(self.width, self.d) - 2 * self.wall


BODY_SHAPES = ("round", "rect", "ellipse", "shampoo")


@dataclass
class BottleParams:
    """Bottle body = the 'base shape' axis on the slide. The cap's lower half sits on its neck.

    Cross-sections are lofted from the body outline into a circular neck, so every shape
    gets a smooth shoulder. z=0 is the bottle bottom.
    """
    shape: str = "round"           # round | rect | ellipse | shampoo
    width: float = 60.0            # along x (same axis as the hinge)
    depth: float = 60.0            # along y (ignored for round)
    corner_r: float = 8.0          # rect only
    body_h: float = 110.0          # straight(ish) body height
    shoulder_h: float = 20.0       # body -> neck transition
    neck_d: float = 27.5           # outer neck diameter (28/410 finish ≈ 27.4-28 mm)
    neck_exposed: float = 2.0      # neck visible between shoulder and cap
    taper: float = 0.0             # top width = (1 - taper) * bottom width
    waist: float = 0.0             # pinch at mid-height as a fraction (0.1 = 10% narrower)
    asym: float = 0.0              # shampoo: how much fatter the -y side is than +y
    support_ring: bool = True      # small flange at the base of the neck
    density_g_cm3: float = 0.15    # *effective* density: solid body standing in for a partly-filled bottle

    def validate(self, cap: CapParams, name: str) -> None:
        errs = []
        if self.shape not in BODY_SHAPES: #geometry.py will fail if the shape is not one of the expected values
            errs.append(f"bottle shape must be one of {BODY_SHAPES}")
        d = self.width if self.shape == "round" else self.depth
        if max(self.width, d) >= MAX_GRASP_MM: #robot will not be able to grip 
            errs.append(f"bottle body {max(self.width, d):.1f} mm >= {MAX_GRASP_MM} mm grasp limit")
        if self.neck_d > cap.neck_opening - 0.3: #neck would be too big for the cap, needs 0.3 mm clearance
            errs.append(f"neck_d {self.neck_d} too big for cap opening {cap.neck_opening:.2f} (need 0.3 mm clearance)")
        narrowest = min(self.width, d) * (1 - self.taper) * (1 - self.waist)
        if narrowest < self.neck_d + 4: #narrowest part of the bottle has to be at least 4mm wider than the neck diamter
            errs.append("body too narrow for the neck (needs >= neck_d + 4 mm)")
        if self.shape == "rect" and not (0 < self.corner_r < min(self.width, d) / 2): #corner radius cannot be half the width of the shape
            errs.append("corner_r must be in (0, min(width, depth)/2)")
        if not (0 <= self.taper < 0.5 and 0 <= self.waist < 0.4 and 0 <= self.asym < 0.4): #taper, waist, and asymmetry cannot be too extreme
            errs.append("taper/waist/asym out of range")
        if errs:
            raise ValueError(f"[{name} bottle] " + "; ".join(errs))


@dataclass
class Variation:
    name: str
    cap: CapParams
    bottle: BottleParams | None = None   # None = cap only (sits on the table)
    notes: str = ""

    @classmethod
    def from_spec(cls, spec: dict) -> "Variation":
        spec = dict(spec) #copy so original dict is not modified
        name = spec.pop("name") #removve name
        notes = spec.pop("notes", "") #remove notes (optional)
        cap = CapParams(name=name, **spec.pop("cap", {})) #build the cap parameters from the spec, using the name and any other keys under "cap"
        b = spec.pop("bottle", None)
        if spec: #unknown keys remaining
            raise ValueError(f"[{name}] unknown keys {list(spec)}; put them under cap: or bottle:")
        return cls(name=name, cap=cap, bottle=BottleParams(**b) if b is not None else None, notes=notes)

    def validate(self) -> None:
        self.cap.validate() #cap rules get validated first
        if self.bottle: #bottle rules get validated second, if a bottle is present
            self.bottle.validate(self.cap, self.name)

    @property
    def bottle_d(self) -> float:
        b = self.bottle
        return b.width if b.shape == "round" else b.depth

    @property
    def cap_z0(self) -> float: 
        """z where the cap's bottom edge sits (0 when there is no bottle)."""
        if not self.bottle:
            return 0.0
        b, c = self.bottle, self.cap
        return b.body_h + b.shoulder_h + b.neck_exposed

    @property #where neck should stop
    def neck_top(self) -> float:
        # neck reaches up to the underside of the cap deck
        return self.cap_z0 + self.cap.base_h - self.cap.deck_t
