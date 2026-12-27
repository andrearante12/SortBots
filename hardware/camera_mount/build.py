"""Regenerate every camera-mount output from params.py.

    hardware/.venv/bin/python hardware/camera_mount/build.py   (or: make cam-cad)

stl/d435_base.stl, stl/d435_cradle.stl   - the two printable parts (committed)
build/d435_{base,cradle}.step            - CAD exchange
build/d435_assembly.step                 - both parts + the camera placeholder,
                                           at --tilt (default 20 deg down)

The checks are not decoration. Every number that decides whether the hinge
binds or the camera fouls the base is swept here, and the script exits 1 if any
of them fails, so a bad edit to params.py cannot quietly produce a reprint.
"""
import argparse
import sys
from pathlib import Path

import cadquery as cq

import model
from params import DEFAULT as p

HERE = Path(__file__).resolve().parent
OUT = HERE / "build"
STL = HERE / "stl"

# Overlap below this is OCC boolean noise on touching faces, not interference.
EPS_MM3 = 1e-3
# The cradle must not graze the rover plate at any angle.
MIN_PLATE_GAP_MM = 0.5


def _mass_g(shape: cq.Workplane) -> float:
    vol = sum(s.Volume() for s in shape.val().Solids())
    return vol / 1000.0 * p.pr.density_g_cm3 * p.pr.infill_factor


def checks() -> int:
    bad = 0
    hinge = model.tilt_clearance(p)
    worst = max(v for _, v in hinge)
    if worst > EPS_MM3:
        print(f"FAIL cradle hits the base: {worst:.1f} mm3 at "
              f"{max(hinge, key=lambda t: t[1])[0]:+.0f} deg", file=sys.stderr)
        bad = 1
    else:
        print(f"hinge sweep {-p.hinge.tilt_up:+.0f}..{p.hinge.tilt_down:+.0f} deg: no contact")

    cam = model.camera_clearance(p)
    worst = max(v for _, v in cam)
    if worst > EPS_MM3:
        print(f"FAIL camera or screw head hits the base: {worst:.1f} mm3 at "
              f"{max(cam, key=lambda t: t[1])[0]:+.0f} deg", file=sys.stderr)
        bad = 1
    else:
        print("camera body + M3 heads over the same sweep: no contact")

    gap = min(z for _, z in model.ground_clearance(p))
    if gap < MIN_PLATE_GAP_MM:
        print(f"FAIL cradle comes within {gap:.2f} mm of the rover plate", file=sys.stderr)
        bad = 1
    else:
        print(f"lowest point of the cradle over the sweep: {gap:.2f} mm above the plate")

    # The ear boss sets the ear height; the plate has to sit above it.
    ear_top = p.hinge.pivot_z + p.base.ear_boss_r
    plate_under = p.hinge.pivot_z + p.cradle.pivot_to_plate
    print(f"ear top {ear_top:.1f} mm, cradle plate underside {plate_under:.1f} mm "
          f"-> {plate_under - ear_top:.1f} mm gap at 0 deg")
    if plate_under - ear_top < 1.0:
        print("FAIL cradle plate sits on the ears", file=sys.stderr)
        bad = 1

    # The tab's round end is rotation-invariant, so one number covers the sweep.
    if p.cradle.tab_round_r >= p.hinge.pivot_z - p.base.foot_t:
        print("FAIL tab's round end grinds on the foot", file=sys.stderr)
        bad = 1

    print(f"lens axis {model.lens_height(p):.1f} mm above the rover plate at 0 deg")
    return bad


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilt", type=float, default=20.0,
                    help="tilt for build/d435_assembly.step, deg, + = lens down")
    ap.add_argument("--no-check", action="store_true")
    args = ap.parse_args()

    OUT.mkdir(exist_ok=True)
    STL.mkdir(exist_ok=True)

    base, cradle = model.base(p), model.cradle(p)
    for name, shape in (("d435_base", base), ("d435_cradle", cradle)):
        cq.exporters.export(shape, str(STL / f"{name}.stl"))
        cq.exporters.export(shape, str(OUT / f"{name}.step"))
        bb = shape.val().BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, "
              f"{_mass_g(shape):.0f} g printed")

    asm = cq.Assembly()
    asm.add(base, name="base", color=cq.Color("gray"))
    asm.add(model.tilted_cradle(p, args.tilt), name="cradle", color=cq.Color("steelblue"))
    pivot = p.hinge.pivot_z
    asm.add(model.camera_placeholder(p).rotate((-1, 0, pivot), (1, 0, pivot), -args.tilt),
            name="d435", color=cq.Color(0.8, 0.2, 0.2, 0.35))
    asm.export(str(OUT / "d435_assembly.step"))
    print(f"d435_assembly.step at {args.tilt:+.0f} deg tilt")

    return 0 if args.no_check else checks()


if __name__ == "__main__":
    sys.exit(main())
