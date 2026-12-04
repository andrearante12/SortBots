"""nodes/mono_depth.py's numpy half (floor scale, smoothing, range clipping, preprocessing) and
scripts/calibrate_camera.py's (board, view diversity, the camera_info YAML csi_camera loads).
Synthetic data: no ROS, no camera, no engine."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "scripts"))
cv2 = pytest.importorskip("cv2")
import calibrate_camera as cal  # noqa: E402
import csi_camera  # noqa: E402
import mono_depth as md  # noqa: E402

W, H = 448, 336
K = md.scale_intrinsics(md.nominal_intrinsics(), W / 640, H / 480)


def floor_depth(height: float, pitch_deg: float, wall_z: float | None = None) -> np.ndarray:
    """True optical-axis depth of a flat floor `height` below a camera pitched down, and
    optionally a wall `wall_z` ahead blocking whatever is further."""
    v, u = np.mgrid[0:H, 0:W]
    rx, ry = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
    d = md.down_vector(math.radians(pitch_deg))
    t = rx * d[0] + ry * d[1] + d[2]                  # height per unit depth along each ray
    z = np.where(t > 1e-6, height / np.maximum(t, 1e-6), 50.0)
    if wall_z is not None:
        z = np.minimum(z, wall_z)
    return z.astype(np.float32)


@pytest.mark.parametrize("true_scale", [0.5, 1.0, 1.8])
def test_floor_scale_recovers_the_networks_scale_error(true_scale):
    pred = floor_depth(0.15, 15.0) / true_scale          # the network is off by 1/true_scale
    est, spread = md.floor_scale(pred, K, 0.15, math.radians(15.0))
    assert est == pytest.approx(true_scale, rel=0.02) and spread < 0.05


def test_floor_scale_refuses_a_band_that_is_not_floor():
    # The band sees floor 0.3-0.4 m out (15 cm up, 15 deg down): a box at 0.2 m fills it.
    pred = floor_depth(0.15, 15.0, wall_z=0.2)
    est, spread = md.floor_scale(pred, K, 0.15, math.radians(15.0), max_spread=0.1)
    assert est is None and spread > 0.1


def test_scale_tracker_smooths_rejects_and_holds():
    t = md.ScaleTracker(alpha=0.5, limits=(0.3, 3.0))
    assert t.update(None) == 1.0                         # nothing seen yet
    assert t.update(2.0) == 2.0                          # the first estimate is taken as is
    assert t.update(1.0) == pytest.approx(1.5)           # then smoothed
    assert t.update(9.0) == pytest.approx(1.5)           # outside the limits: ignored
    assert t.update(None) == pytest.approx(1.5)          # floor not seen: last good one


def test_finish_depth_scales_resizes_and_clips():
    raw = np.full((H, W), 2.0, np.float32)
    raw[:10] = 10.0                                      # far: beyond max range
    out = md.finish_depth(raw, 1.25, 640, 480, 0.3, 3.0)
    assert out.shape == (480, 640) and out.dtype == np.float32
    assert out[240, 320] == pytest.approx(2.5)
    assert (out[:5] == 0).all()                          # 12.5 m -> no depth


def test_preprocess_shape_and_normalisation():
    rgb = np.full((480, 640, 3), 255, np.uint8)
    x = md.preprocess(rgb, W, H)
    assert x.shape == (1, 3, H, W) and x.dtype == np.float32
    assert x[0, 0, 0, 0] == pytest.approx((1 - 0.485) / 0.229, rel=1e-4)


def test_repo_config_is_consistent():
    c = md.load_config()
    assert c["input_w"] % 14 == 0 and c["input_h"] % 14 == 0
    assert 0 < c["min_range_m"] < c["max_range_m"] <= 5
    assert c["scale_mode"] in ("floor", "fixed", "none")


def test_calibration_yaml_round_trips_into_csi_camera(tmp_path):
    Kc = np.array([[600.0, 0, 321.0], [0, 601.0, 239.0], [0, 0, 1]])
    D = np.array([[-0.3, 0.1, 0.001, -0.002, 0.0]])
    f = tmp_path / "c.yaml"
    f.write_text(cal.camera_info_yaml(Kc, D, 640, 480, 0.31, 25))
    got = csi_camera.calibration(f)
    assert got["k"] == pytest.approx(Kc.ravel().tolist()) and got["d"][0] == pytest.approx(-0.3)
    assert got["p"][:3] == pytest.approx([600.0, 0.0, 321.0])
    Kmd, ok = md.load_intrinsics(f)
    assert ok and Kmd[0, 0] == pytest.approx(600.0)
    f.write_text(cal.camera_info_yaml(Kc, D, 1280, 720, 0.3, 25))
    assert csi_camera.calibration(f) is None             # another resolution: not used


def test_board_points_and_new_views():
    pts = cal.board_points(9, 6, 0.025)
    assert pts.shape == (54, 3) and pts[-1].tolist() == pytest.approx([0.2, 0.125, 0.0])
    a = cal.view_signature(np.array([[100, 100], [200, 180]], np.float32), 640, 480)
    b = cal.view_signature(np.array([[102, 101], [201, 181]], np.float32), 640, 480)
    c = cal.view_signature(np.array([[400, 300], [600, 460]], np.float32), 640, 480)
    assert not cal.is_new_view(b, [a]) and cal.is_new_view(c, [a])
