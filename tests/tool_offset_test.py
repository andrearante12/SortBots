"""The off-axis end effector (2026-12-08): so101_kin's tool offset and head_cam.fit_tool."""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import head_cam as H  # noqa: E402
import so101_kin  # noqa: E402
from so101_kin import SO101Kin  # noqa: E402

CAM = H.HeadCam([-0.08, 0.02, 0.30, 0.02, -0.01, 0.03, 0.025, 0.01,
                 0.03, 0.0, 0.05, -1.6, 0.0, -1.7, 0.041])
POSES_DEG = [[0, 20, 60, 70, 0], [15, 10, 70, 80, 40], [-20, 30, 50, 60, -60],
             [10, 25, 55, 75, 90], [-5, 15, 65, 65, -30], [25, 5, 75, 85, 120]]


def test_no_tool_is_the_old_on_axis_point():
    kin, q = SO101Kin(offsets=None, tool=None), np.radians([10, 20, 60, 70, 35])
    want = (kin.flange(q) @ np.array([0.0, 0.0, -0.0381, 1.0]))[:3]
    assert np.allclose(kin.tool_point(q, 0.0381), want)


def test_roll_swings_the_off_axis_face_round_the_axis():
    kin = SO101Kin(offsets=None, tool=(0.066, math.radians(30)))
    q = np.radians([0, 20, 60, 70, 0])
    pts = [kin.tool_point(np.array([*q[:4], math.radians(r)]), 0.041) for r in (0, 90, 180)]
    axis_pt = SO101Kin(offsets=None, tool=None).tool_point(q, 0.041)
    for p in pts:   # every roll keeps it 66 mm from the axis point at that length
        assert abs(np.linalg.norm(p - axis_pt) - 0.066) < 1e-9
    assert abs(np.linalg.norm(pts[0] - pts[2]) - 0.132) < 1e-9   # half a turn: across the axis


def test_load_tool_reads_the_file_and_defaults_to_the_axis(tmp_path):
    f = tmp_path / "sortbots_tool.json"
    assert so101_kin.load_tool(f) == (0.0, 0.0)
    f.write_text(json.dumps({"radius_m": 0.066, "angle_deg": -90.0, "length_m": 0.041}))
    r, a = so101_kin.load_tool(f)
    assert r == 0.066 and abs(a + math.pi / 2) < 1e-12


def _samples(kin_true, length, noise_m=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for i, d in enumerate(POSES_DEG):
        p = kin_true.tool_point(np.radians(d), length) + rng.normal(0, noise_m, 3)
        head = (2.0 * i, -30.0)
        p_cam = np.linalg.solve(CAM.matrix(*head), np.append(p, 1.0))[:3]
        out.append({"arm_deg": d, "head_deg": list(head), "p_cam": list(p_cam), "kind": "touch"})
    return out


def test_fit_tool_recovers_angle_and_length():
    for ang_deg in (-135.0, 0.0, 90.0, 170.0):
        true = SO101Kin(offsets=None, tool=(0.066, math.radians(ang_deg)))
        s = _samples(true, 0.043, noise_m=0.001)
        a, L, r, err = H.fit_tool(s, SO101Kin(offsets=None, tool=None), CAM, 0.066)
        d = (math.degrees(a) - ang_deg + 180) % 360 - 180
        assert abs(d) < 2.0, (ang_deg, math.degrees(a))
        assert abs(L - 0.043) < 0.002 and r == 0.066 and err.max() < 5.0


def test_ik_down_puts_the_off_axis_face_on_target():
    # head_cam_test's hand-taught flat pose and target, with the magnet 66 mm off the axis: the
    # solve still lays it flat (flange axis vertical) with the FACE, not the axis, on the target.
    lo = np.radians([-105, -105, -95, -105, -170.0]); hi = -lo
    seed = np.radians([-0.4, 24.1, 31.2, 52.8, 2.2])
    p = np.array([0.20, 0.05, 0.02])
    for ang in (0.0, 90.0, -150.0):
        kin = SO101Kin(offsets=np.radians([0, -7, -1.5, -13, 0]), tool=(0.066, math.radians(ang)))
        res = H.ik_down(kin, p, [seed], lo, hi, magnet_m=0.041)
        assert res is not None, ang
        q, pos_err, tilt = res
        assert np.linalg.norm(kin.tool_point(q, 0.041) - p) < 0.002 and tilt < 2.0


def test_fit_tool_with_the_length_held_fits_only_the_angle():
    true = SO101Kin(offsets=None, tool=(0.066, math.radians(175.0)))
    s = _samples(true, 0.041, noise_m=0.001)
    a, L, r, err = H.fit_tool(s, SO101Kin(offsets=None, tool=None), CAM, 0.066, length_m=0.041, fit_length=False)
    assert abs((math.degrees(a) - 175.0 + 180) % 360 - 180) < 2.0 and L == 0.041 and err.max() < 5.0
