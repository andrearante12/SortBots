"""Arm-end bracket: servo-horn flange -> raised arm with an M4 tip mount.

Reinforced redesign of a part that kept snapping at its two perpendicular
connections (flange->riser and riser->arm, both sharp 90 deg corners right
where the bending moment peaks). This version has no right angle on the
load path: the arm's moment travels down a ~53 deg diagonal brace, and the
one remaining junction carries an 8 mm fillet.

    python3 hardware/arm_end/arm_end.py     # regenerates arm_end.stl/.step
                                            # (needs cadquery, see
                                            #  hardware/requirements-cad.txt)

Interfaces, measured from the original mesh and kept IDENTICAL so the pick
and place IK numbers do not move (verified against the original to <0.01 mm):
  - flange: d20 x 5 disc at the origin, horn face z=0
  - 4x M3 clearance (d3.2) at (+-7,0) and (0,+-7); all four reachable from
    above (the original buried the (0,7) screw under its riser)
  - center screw head recess: 6 mm slot, bottom 3 mm, open to the +X rim
  - tip hole d4.2 at (0,66), vertical, through z 25..30
  - tip underside z=25, top z=30, reach y=80, width 20

Strength (beam theory from mesh cross-sections, unit vertical tip load):
original worst 0.65 MPa/N at its corner (plus the corner's own 2-3x stress
concentration - the actual snap point); this part worst 0.50 MPa/N at the
ribbed flange bridge, no corner. Arm is 8 mm thick only through the middle
span and tapers back to the original 5 mm before the tip hole, so anything
mounted under the tip sits exactly where it did on the original.
"""
from pathlib import Path

import cadquery as cq
from OCP.BRepCheck import BRepCheck_Analyzer

R_FLANGE = 10.0
T_FLANGE = 5.0
BOLT_R = 7.0
BOLT_D = 3.2
HALF_W = 10.0
Z_TOP = 30.0
Z_ARM_BOT = 22.0        # 8 mm mid-span
Z_TIP_BOT = 25.0        # original 5 mm at the tip - kinematic plane
FRONT_Y = 10.5          # clear of the (0,7) screw head (head edge ~y=10.1)
FOOT_Y = 20.0           # diagonal lands here on the base plane
BRACE_Y = 36.5          # diagonal meets arm underside (~53 deg)
TAPER0_Y = 50.0         # arm starts thinning back toward tip thickness
TAPER1_Y = 58.0         # back to 5 mm from here to the tip
ARM_Y1 = 80.0
TIP_HOLE_Y = 66.0
TIP_HOLE_D = 4.2
SLOT_W = 6.0
SLOT_DEPTH = 3.0
SLOT_END_R = 3.0
# tongue past the bolt holes; starts inside the disc rim (chord at y=7.8)
TONGUE_Y0 = 7.8
TONGUE_HALF0 = 6.2
TONGUE_Y1 = 14.0
TONGUE_HALF1 = 8.5
# bridge ribs: in the dead strip between screw heads ((0,7) needs |x|<3.25)
RIB_X0, RIB_X1 = 3.9, 6.2


def build() -> cq.Workplane:
    profile = (cq.Workplane("YZ")
               .moveTo(FRONT_Y, 0)
               .lineTo(FRONT_Y, Z_TOP)
               .lineTo(ARM_Y1, Z_TOP)
               .lineTo(ARM_Y1, Z_TIP_BOT)
               .lineTo(TAPER1_Y, Z_TIP_BOT)
               .lineTo(TAPER0_Y, Z_ARM_BOT)
               .lineTo(BRACE_Y, Z_ARM_BOT)
               .lineTo(FOOT_Y, 0)
               .close()
               .extrude(HALF_W, both=True))

    # the tower narrows to the tongue's width where it lands, else its
    # corners jut past the disc rim and visually cut the circle
    footprint = (cq.Workplane("XY")
                 .moveTo(-7.0, FRONT_Y).lineTo(7.0, FRONT_Y)
                 .lineTo(HALF_W, 22.0).lineTo(HALF_W, ARM_Y1 + 1)
                 .lineTo(-HALF_W, ARM_Y1 + 1).lineTo(-HALF_W, 22.0)
                 .close().extrude(Z_TOP + 1))
    profile = profile.intersect(footprint)

    flange = cq.Workplane("XY").circle(R_FLANGE).extrude(T_FLANGE)
    tongue = (cq.Workplane("XY")
              .moveTo(-TONGUE_HALF0, TONGUE_Y0).lineTo(TONGUE_HALF0, TONGUE_Y0)
              .lineTo(TONGUE_HALF1, TONGUE_Y1).lineTo(-TONGUE_HALF1, TONGUE_Y1)
              .close().extrude(T_FLANGE))
    body = profile.union(flange).union(tongue)

    # bridge ribs: without them the 5 mm tongue is the weakest station
    # (1.15 MPa/N); with them 0.50 MPa/N
    rib_profile = [(4.5, T_FLANGE), (FRONT_Y, 14.0), (13.0, 14.0), (13.0, T_FLANGE)]
    for x0 in (RIB_X0, -RIB_X1):
        rib = (cq.Workplane("YZ", origin=(x0, 0, 0))
               .polyline(rib_profile).close().extrude(RIB_X1 - RIB_X0))
        body = body.union(rib)

    for xy in [(-BOLT_R, 0), (BOLT_R, 0), (0, -BOLT_R), (0, BOLT_R)]:
        body = body.cut(cq.Workplane("XY").workplane(offset=-1)
                         .center(*xy).circle(BOLT_D / 2).extrude(T_FLANGE + 2))

    slot = (cq.Workplane("XY").workplane(offset=-1)
            .center((R_FLANGE + 1) / 2, 0).rect(R_FLANGE + 1, SLOT_W)
            .extrude(SLOT_DEPTH + 1))
    pocket = (cq.Workplane("XY").workplane(offset=-1)
              .circle(SLOT_END_R).extrude(SLOT_DEPTH + 1))
    body = body.cut(slot).cut(pocket)

    body = body.cut(cq.Workplane("XY").workplane(offset=Z_TIP_BOT - 1)
                     .center(0, TIP_HOLE_Y).circle(TIP_HOLE_D / 2)
                     .extrude(Z_TOP - Z_TIP_BOT + 2))

    solid = body.val()
    solid = _fillet(solid, _cross_edges(solid, BRACE_Y, Z_ARM_BOT), [8.0, 6.0, 4.0])
    solid = _fillet(solid, _cross_edges(solid, TAPER0_Y, Z_ARM_BOT), [4.0, 2.0])
    solid = _fillet(solid, _cross_edges(solid, TAPER1_Y, Z_TIP_BOT), [4.0, 2.0])
    solid = _fillet(solid, _front_edges(solid), [2.0, 1.0])
    assert BRepCheck_Analyzer(solid.wrapped).IsValid()
    return cq.Workplane(obj=solid)


def _cross_edges(solid, y, z):
    """The one straight edge along X at (y, z) - a profile corner."""
    out = []
    for e in solid.Edges():
        if e.geomType() != "LINE" or e.Length() < 10:
            continue
        b = e.BoundingBox()
        if (abs(b.ymin - y) < 0.1 and b.ymax - b.ymin < 0.01 and
                abs(b.zmin - z) < 0.1 and b.zmax - b.zmin < 0.01):
            out.append(e)
    return out


def _front_edges(solid):
    out = []
    for e in solid.Edges():
        if e.geomType() != "LINE" or e.Length() < 20:
            continue
        b = e.BoundingBox()
        if (abs(b.ymin - FRONT_Y) < 0.1 and b.ymax - b.ymin < 0.01 and
                b.zmax - b.zmin > 20 and abs(abs(b.xmin) - 7.0) < 0.1):
            out.append(e)
    return out


def _fillet(solid, edges, radii):
    # OCC fillets fail opaquely when a radius does not fit; fall back rather
    # than ship a sharp corner nobody notices until it snaps
    for r in radii:
        try:
            s2 = solid.fillet(r, edges)
            if BRepCheck_Analyzer(s2.wrapped).IsValid():
                return s2
        except Exception:
            pass
    raise RuntimeError(f"no fillet radius in {radii} fit; geometry changed?")


if __name__ == "__main__":
    out_dir = Path(__file__).resolve().parent
    body = build()
    print(f"volume {body.val().Volume():.0f} mm3")
    cq.exporters.export(body, str(out_dir / "arm_end.stl"),
                        tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(body, str(out_dir / "arm_end.step"))
    print(f"wrote arm_end.stl, arm_end.step -> {out_dir}")
