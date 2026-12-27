#!/usr/bin/env python3
"""Geometry checks for hardware/camera_mount (the D435 tilt bracket).

Needs CadQuery, which lives only in hardware/.venv — the system python3 that
CI and `make test` use doesn't have it, so this whole module skips there.

    hardware/.venv/bin/python -m pytest tests/camera_mount_test.py
    (or: make cam-test)

These assert the things that only show up after a 2-hour print: the hinge
binding at one end of its travel, the camera or a screw head fouling the base,
and the rover hole pattern drifting off the two holes already drilled in the
plate.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

cq = pytest.importorskip("cadquery")

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "hardware" / "camera_mount"))

import model  # noqa: E402
from params import DEFAULT, Params  # noqa: E402

# Overlap below this is OCC boolean noise on touching faces, not interference.
EPS_MM3 = 1e-3


@pytest.fixture(scope="module")
def base():
    return model.base(DEFAULT)


@pytest.fixture(scope="module")
def cradle():
    return model.cradle(DEFAULT)


def test_parts_are_one_solid_each(base, cradle):
    # A stray second solid means a feature floated off and the slicer would
    # happily print it in mid-air.
    assert len(base.val().Solids()) == 1
    assert len(cradle.val().Solids()) == 1


def test_base_bolts_to_the_existing_rover_holes(base):
    """The plate's two holes are already drilled; the foot must match them.

    MEASURED off the printed IMX219 base.stl: 3.5 mm holes at x = +-21.585.
    """
    p = DEFAULT
    holes = []
    for f in base.val().Faces():
        if f.geomType() != "CYLINDER":
            continue
        c = f.Center()
        # Vertical holes through the foot only.
        if abs(c.z - p.base.foot_t / 2.0) < 1.5 and abs(c.y) < 1.0 and abs(c.x) > 10:
            holes.append(round(c.x, 3))
    holes = sorted(set(holes))
    assert len(holes) == 2, holes
    assert holes[1] - holes[0] == pytest.approx(p.rover.hole_spacing, abs=0.01)
    assert holes[0] == pytest.approx(-holes[1], abs=0.01)


def test_hinge_does_not_bind_over_its_travel():
    for tilt, vol in model.tilt_clearance(DEFAULT, step=2.5):
        assert vol < EPS_MM3, f"cradle hits the base at {tilt:+.1f} deg: {vol:.2f} mm3"


def test_camera_and_screw_heads_clear_the_base():
    for tilt, vol in model.camera_clearance(DEFAULT, step=2.5):
        assert vol < EPS_MM3, f"camera fouls the base at {tilt:+.1f} deg: {vol:.2f} mm3"


def test_cradle_never_touches_the_rover_plate():
    for tilt, zmin in model.ground_clearance(DEFAULT, step=2.5):
        assert zmin > 0.5, f"cradle is {zmin:.2f} mm off the plate at {tilt:+.1f} deg"


def test_tab_round_end_clears_the_foot():
    """The tab's round end is rotation-invariant, so one number covers the
    whole sweep — and getting it wrong grinds the hinge at every angle."""
    p = DEFAULT
    assert p.cradle.tab_round_r < p.hinge.pivot_z - p.base.foot_t


def test_ear_boss_sits_under_the_cradle_plate():
    p = DEFAULT
    ear_top = p.hinge.pivot_z + p.base.ear_boss_r
    plate_under = p.hinge.pivot_z + p.cradle.pivot_to_plate
    assert plate_under - ear_top >= 1.0


def test_camera_slots_absorb_a_wrong_hole_spacing(cradle):
    """The D435's 45 mm hole spacing is from the datasheet, not from calipers,
    so the slots must still bolt up a few mm either way."""
    p = DEFAULT
    plate_z = p.hinge.pivot_z + p.cradle.pivot_to_plate + p.cradle.plate_t / 2.0
    xs = [f.Center().x for f in cradle.val().Faces()
          if f.geomType() == "CYLINDER" and abs(f.Center().z - plate_z) < 0.6
          and abs(f.Center().x) > 10]
    assert xs, "no slot walls found at the camera screws"
    reach = max(abs(x) for x in xs)
    span = 2 * reach
    assert span >= p.cam.screw_spacing + 2 * p.cam.slot_play - 0.01
    assert span >= 48.0, f"slots only reach {span:.1f} mm of spacing"


def test_positive_tilt_points_the_lens_down():
    p = DEFAULT
    pz = p.hinge.pivot_z
    front = (cq.Workplane("XY").workplane(offset=pz + p.cradle.pivot_to_plate)
             .center(0, 14).box(1, 1, 1)
             .rotate((-1, 0, pz), (1, 0, pz), -20.0).val().Center().z)
    rear = (cq.Workplane("XY").workplane(offset=pz + p.cradle.pivot_to_plate)
            .center(0, -14).box(1, 1, 1)
            .rotate((-1, 0, pz), (1, 0, pz), -20.0).val().Center().z)
    assert front < rear
    # And the clamp bolt tracks it forward, which is what the arc slot assumes.
    assert model.clamp_point(p, 30)[0] > model.clamp_point(p, 0)[0]


def test_every_hole_is_drawn_oversize_for_print_shrink():
    """2026-12-12: the IMX219 plate's camera holes were drawn at the nominal
    1.8 mm, printed ~1.5 and took no screw. Nothing here may repeat that."""
    p = DEFAULT
    assert p.rover.hole_d >= 3.3
    assert p.cam.screw_d >= 3.3
    assert p.hinge.arc_w >= p.hinge.bolt_d


def test_a_taller_hinge_still_passes_its_own_checks():
    """params.py is meant to be edited; prove the checks follow a change."""
    p = Params()
    taller = Params(p.rover, p.cam,
                    type(p.hinge)(**{**p.hinge.__dict__, "pivot_z": 16.0}),
                    p.base, p.cradle, p.pr)
    assert max(v for _, v in model.tilt_clearance(taller, step=10.0)) < EPS_MM3
