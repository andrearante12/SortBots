"""Solid model of the D435 tilt bracket. Two printed parts, one M3 hinge.

Frame, both parts: z = 0 is the rover plate's top face, +Y is forward (where
the lens looks), x = 0 is the centre line. The parts are modelled in the
assembled position at 0 deg tilt, so base() and cradle() can be booleaned
against each other directly - that is what tilt_clearance() does.

    hardware/.venv/bin/python hardware/camera_mount/build.py
"""
from __future__ import annotations

import math

import cadquery as cq

from params import DEFAULT, Params


# ---------------------------------------------------------------- helpers

def _yz(profile_pts: list[tuple[float, float]], thick: float) -> cq.Workplane:
    """Extrude a closed (y, z) polygon symmetrically about x = 0."""
    return (cq.Workplane("YZ").polyline(profile_pts).close()
            .extrude(thick / 2.0, both=True))


def _disc_yz(cy: float, cz: float, r: float, thick: float) -> cq.Workplane:
    return (cq.Workplane("YZ").center(cy, cz).circle(r)
            .extrude(thick / 2.0, both=True))


def clamp_point(p: Params, tilt_deg: float) -> tuple[float, float]:
    """(y, z) of the clamp bolt's axis at a given tilt. +tilt = lens down.

    The bolt is fixed in the cradle tab, directly above the pivot at 0 deg, so
    tilting the cradle swings it forward (lens down) or back (lens up).
    """
    h = p.hinge
    a = math.radians(tilt_deg)
    return (h.arc_r * math.sin(a), h.pivot_z + h.arc_r * math.cos(a))


def lens_height(p: Params) -> float:
    """Optical axis above the rover plate, at 0 deg tilt."""
    return (p.hinge.pivot_z + p.cradle.pivot_to_plate + p.cradle.plate_t
            + p.cam.lens_above_base)


# ---------------------------------------------------------------- parts

def base(p: Params = DEFAULT) -> cq.Workplane:
    """Bolts to the rover plate with 2x M3; carries the hinge ears."""
    b, h = p.base, p.hinge

    foot = (cq.Workplane("XY").box(b.foot_w, b.foot_d, b.foot_t, centered=(True, True, False))
            .edges("|Z").fillet(b.foot_fillet))

    # One ear = a round boss about the pivot, tied to the foot by a web. The
    # boss wall is even all round the arc slot; the web only has to reach the
    # foot, so it stops at the pivot height.
    ear_x = h.tab_t / 2.0 + h.slot_gap / 2.0 + h.ear_t / 2.0
    web = _yz([(b.ear_back, 0.0), (b.ear_front, 0.0),
               (b.ear_front, h.pivot_z), (b.ear_back, h.pivot_z)], h.ear_t)
    ear = web.union(_disc_yz(0.0, h.pivot_z, b.ear_boss_r, h.ear_t))

    body = foot.union(ear.translate((ear_x, 0, 0))).union(ear.translate((-ear_x, 0, 0)))

    # Rover bolts. Cut as explicit cylinders, not .faces(">Z").hole(): the
    # ears make the top face non-planar and the face selector then throws.
    for sx in (p.rover.hole_spacing / 2.0, -p.rover.hole_spacing / 2.0):
        body = body.cut(cq.Workplane("XY").center(sx, 0.0)
                        .circle(p.rover.hole_d / 2.0)
                        .extrude(b.foot_t + 1.0, both=True))

    # Pivot, straight through both ears.
    body = body.cut(cq.Workplane("YZ").center(0.0, h.pivot_z)
                    .circle(h.bolt_d / 2.0).extrude(b.foot_w, both=True))

    # Clamp arc slot: the swept path of the clamp bolt over the tilt range.
    body = body.cut(_arc_slot(p))

    # Captive nut for the pivot bolt, in the right ear's outer face, so the
    # hinge takes one hex key instead of a key and a spanner.
    nut = (cq.Workplane("YZ").center(0.0, h.pivot_z)
           .polygon(6, h.nut_af / math.cos(math.pi / 6.0))
           .extrude(h.nut_pocket_depth)
           .translate((ear_x + h.ear_t / 2.0 - h.nut_pocket_depth, 0, 0)))
    return body.cut(nut)


def _arc_slot(p: Params) -> cq.Workplane:
    """The clamp bolt's travel, as a solid to subtract from both ears."""
    h = p.hinge
    steps = 48
    span = h.tilt_down + h.tilt_up
    out = None
    for i in range(steps + 1):
        tilt = -h.tilt_up + span * i / steps
        y, z = clamp_point(p, tilt)
        seg = (cq.Workplane("YZ").center(y, z).circle(h.arc_w / 2.0)
               .extrude(p.base.foot_w, both=True))
        out = seg if out is None else out.union(seg)
    return out


def cradle(p: Params = DEFAULT) -> cq.Workplane:
    """The camera screws to this; it tilts on the hinge."""
    c, h = p.cradle, p.hinge
    plate_z0 = h.pivot_z + c.pivot_to_plate

    plate = (cq.Workplane("XY").workplane(offset=plate_z0)
             .box(c.plate_w, c.plate_d, c.plate_t, centered=(True, True, False))
             .edges("|Z").fillet(c.plate_fillet))

    # Tab: a fin down to the pivot, with a round end so it clears the foot at
    # every angle.
    tab = _yz([(-c.tab_half_d, h.pivot_z), (c.tab_half_d, h.pivot_z),
               (c.tab_half_d, plate_z0), (-c.tab_half_d, plate_z0)], h.tab_t)
    tab = tab.union(_disc_yz(0.0, h.pivot_z, c.tab_round_r, h.tab_t))
    body = plate.union(tab)

    body = body.cut(cq.Workplane("YZ").center(0.0, h.pivot_z)
                    .circle(h.bolt_d / 2.0).extrude(h.tab_t, both=True))
    body = body.cut(cq.Workplane("YZ").center(0.0, h.pivot_z + h.arc_r)
                    .circle(h.bolt_d / 2.0).extrude(h.tab_t, both=True))

    # Camera screws: slots running in x, so a camera whose holes are not
    # exactly cam.screw_spacing apart still bolts up (see params.D435).
    cam = p.cam
    for sx in (cam.screw_spacing / 2.0, -cam.screw_spacing / 2.0):
        slot = (cq.Workplane("XY").workplane(offset=plate_z0)
                .moveTo(sx, 0).slot2D(2 * cam.slot_play + cam.screw_d, cam.screw_d, 0)
                .extrude(c.plate_t))
        body = body.cut(slot)

    # Centre hole: clears the camera's 1/4-20 tripod thread, which can carry a
    # third screw or just let the thread breathe.
    body = body.cut(cq.Workplane("XY").workplane(offset=plate_z0)
                    .circle(cam.tripod_clear_d / 2.0).extrude(c.plate_t))
    return body


# ---------------------------------------------------------------- checks

def tilted_cradle(p: Params, tilt_deg: float) -> cq.Workplane:
    """The cradle rotated about the pivot. +tilt = lens down."""
    return cradle(p).rotate((-1, 0, p.hinge.pivot_z), (1, 0, p.hinge.pivot_z), -tilt_deg)


def tilt_clearance(p: Params = DEFAULT, step: float = 5.0) -> list[tuple[float, float]]:
    """[(tilt, overlap_mm3)] of cradle-into-base interference over the travel.

    A printed hinge that binds at one end of its range is a reprint, so the
    sweep is checked here and in tests/camera_mount_test.py rather than by eye
    in FreeCAD. Only the ear boss and the foot can be hit: the tab runs inside
    the slot, which is 0.4 mm wider than the tab at every angle.
    """
    b = base(p).val()
    out = []
    n = int(round((p.hinge.tilt_down + p.hinge.tilt_up) / step))
    for i in range(n + 1):
        tilt = -p.hinge.tilt_up + step * i
        vol = tilted_cradle(p, tilt).val().intersect(b).Volume()
        out.append((tilt, vol))
    return out


def ground_clearance(p: Params = DEFAULT, step: float = 5.0) -> list[tuple[float, float]]:
    """[(tilt, lowest z of the cradle)]. Must stay above the rover plate."""
    out = []
    n = int(round((p.hinge.tilt_down + p.hinge.tilt_up) / step))
    for i in range(n + 1):
        tilt = -p.hinge.tilt_up + step * i
        out.append((tilt, tilted_cradle(p, tilt).val().BoundingBox().zmin))
    return out


def camera_placeholder(p: Params = DEFAULT) -> cq.Workplane:
    """The D435 body plus its two screw heads, at 0 deg tilt.

    Not printed - it exists so the tilt sweep can prove the camera itself and
    the M3 heads under the plate clear the base, which is the pair of hits the
    solid parts alone would not show. Body placed symmetric about the screws:
    see params.D435 for what is assumed rather than measured.
    """
    c, cam = p.cradle, p.cam
    plate_top = p.hinge.pivot_z + c.pivot_to_plate + c.plate_t
    body = (cq.Workplane("XY").workplane(offset=plate_top)
            .box(cam.body_w, cam.body_d, cam.body_h, centered=(True, True, False)))
    head_d, head_h = 5.8, 3.2          # M3 socket cap, with clearance
    for sx in (cam.screw_spacing / 2.0, -cam.screw_spacing / 2.0):
        body = body.union(cq.Workplane("XY")
                          .workplane(offset=plate_top - c.plate_t - head_h)
                          .center(sx, 0).circle(head_d / 2.0).extrude(head_h))
    return body


def camera_clearance(p: Params = DEFAULT, step: float = 5.0) -> list[tuple[float, float]]:
    """[(tilt, overlap_mm3)] of the camera + screw heads into the base."""
    b = base(p).val()
    pivot = p.hinge.pivot_z
    out = []
    n = int(round((p.hinge.tilt_down + p.hinge.tilt_up) / step))
    for i in range(n + 1):
        tilt = -p.hinge.tilt_up + step * i
        cam = camera_placeholder(p).rotate((-1, 0, pivot), (1, 0, pivot), -tilt)
        out.append((tilt, cam.val().intersect(b).Volume()))
    return out
