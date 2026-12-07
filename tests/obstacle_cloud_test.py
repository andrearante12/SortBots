"""nodes/obstacle_cloud.py: depth -> base_link obstacle points, no ROS."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "nodes"))
import obstacle_cloud as O  # noqa: E402

K = (600.0, 600.0, 424.0, 240.0)
# Level camera 0.4 m up: optical z forward -> base x, optical x right -> base -y.
R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
MOUNT = np.eye(4)
MOUNT[:3, :3], MOUNT[:3, 3] = R, [0.1, 0.0, 0.4]


def test_wall_ahead_lands_at_its_distance_in_base_link():
    d = np.full((480, 848), 2.0, dtype=np.float32)
    pts = O.obstacle_points(d, K, MOUNT)
    assert len(pts) > 1000
    assert np.allclose(pts[:, 0], 2.1, atol=1e-4)          # 2 m + 0.1 m mount offset
    assert pts[:, 2].min() >= 0.05 and pts[:, 2].max() <= 1.5


def test_floor_and_out_of_range_are_dropped():
    h, w = 480, 848
    d = np.full((h, w), np.nan, dtype=np.float32)
    # bottom rows see the floor: depth where the ray hits z = 0 (height 0.4)
    for v in range(300, h):
        d[v, :] = 0.4 * K[1] / (v - K[3])
    d[:50, :] = 9.0                                         # beyond max range
    assert len(O.obstacle_points(d, K, MOUNT)) == 0


def test_tilted_mount_matches_quat_matrix():
    pitch = 0.3  # camera tilted down
    q = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    T = O.quat_matrix(*q, (0, 0, 0)) @ MOUNT
    d = np.full((480, 848), 1.0, dtype=np.float32)
    p = O.obstacle_points(d, K, T, min_height_m=-10, max_height_m=10)
    # pitched down: the optical axis point (center pixel, 1 m) drops below mount height
    c = O.obstacle_points(d[236:244, 420:428], (600, 600, 4, 4), T,
                          stride=1, min_height_m=-10, max_height_m=10)
    assert c[:, 2].mean() < 0.4 - 0.25 and len(p) > 0


def test_16uc1_millimetres_decode():
    raw = np.array([[1000, 0], [2500, 65535]], dtype=np.uint16)
    m = O.depth_to_metres(raw.tobytes(), "16UC1", 2, 2)
    assert m[0, 0] == 1.0 and m[1, 0] == 2.5


def _reference_points(depth_m, K, T_base_opt, *, stride=4, min_range_m=0.25, max_range_m=4.0,
                      min_height_m=0.05, max_height_m=1.5):
    """obstacle_points as it was before 2026-12-07: full-frame metres, the pixel grid rebuilt
    per frame. Kept here word for word as the cloud the faster path must reproduce."""
    fx, fy, cx, cy = K
    z = depth_m[::stride, ::stride]
    v, u = np.mgrid[0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride]
    ok = np.isfinite(z) & (z >= min_range_m) & (z <= max_range_m)
    z, u, v = z[ok], u[ok].astype(np.float32), v[ok].astype(np.float32)
    pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
    pts = pts @ T_base_opt[:3, :3].T.astype(np.float32) + T_base_opt[:3, 3].astype(np.float32)
    band = (pts[:, 2] >= min_height_m) & (pts[:, 2] <= max_height_m)
    return pts[band].astype(np.float32)


def _reference_metres(data, encoding, h, w):
    if encoding in ("16UC1", "mono16"):
        return np.frombuffer(data, dtype=np.uint16).reshape(h, w).astype(np.float32) * 0.001
    return np.frombuffer(data, dtype=np.float32).reshape(h, w)


def _frames(rng, h, w):
    mm = rng.integers(0, 6000, size=(h, w)).astype(np.uint16)
    mm[rng.random((h, w)) < 0.1] = 0                       # the D435's holes
    mm[rng.random((h, w)) < 0.01] = 65535
    yield mm.tobytes(), "16UC1"
    m = rng.uniform(0.0, 6.0, size=(h, w)).astype(np.float32)
    m[rng.random((h, w)) < 0.1] = np.nan                   # the sim's
    m[rng.random((h, w)) < 0.01] = np.inf
    yield m.tobytes(), "32FC1"


def test_the_strided_path_gives_the_old_cloud_bit_for_bit():
    """The node's path (metres for the strided pixels only, cached rays) against the old
    one: same points, same order, same bytes. Intrinsics both as rclpy hands them over
    (numpy float64 out of CameraInfo.k) and as plain floats, since the two promote
    differently; a tilted, offset mount; shapes the stride doesn't divide."""
    rng = np.random.default_rng(7)
    pitch = 0.42
    tilt = O.quat_matrix(0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2), (0.02, -0.01, 0.77)) @ MOUNT
    k_real = (615.3391723632812, 615.4063110351562, 426.1107177734375, 241.59628295898438)
    n = 0
    for h, w in ((480, 848), (37, 53)):
        for K in (k_real, tuple(np.float64(v) for v in k_real), K_SMALL):
            for T in (MOUNT, tilt):
                for stride in (1, 3, 4):
                    for band in ({}, {"min_height_m": 0.12}, {"min_range_m": 0.3, "max_range_m": 2.0}):
                        for data, enc in _frames(rng, h, w):
                            want = _reference_points(_reference_metres(data, enc, h, w), K, T,
                                                     stride=stride, **band)
                            z = O.depth_to_metres(data, enc, h, w, stride)
                            got = O.strided_points(z, (h, w), K, T, stride=stride, **band)
                            assert got.dtype == np.float32 and got.tobytes() == want.tobytes()
                            # and the full-image entry point, which the tests above use
                            full = O.obstacle_points(O.depth_to_metres(data, enc, h, w), K, T,
                                                     stride=stride, **band)
                            assert full.tobytes() == want.tobytes()
                            n += len(want)
    assert n > 100_000                                      # it compared real clouds, not empties


K_SMALL = (40.0, 41.0, 26.5, 18.0)


def test_rays_follow_the_camera_when_it_changes():
    d = np.full((48, 64), 1.0, dtype=np.float32)
    a = O.obstacle_points(d, (60.0, 60.0, 32.0, 24.0), MOUNT, stride=2, min_height_m=-10, max_height_m=10)
    b = O.obstacle_points(d, (60.0, 60.0, 20.0, 24.0), MOUNT, stride=2, min_height_m=-10, max_height_m=10)
    assert not np.allclose(a, b)                            # a new principal point: new rays
    again = O.obstacle_points(d, (60.0, 60.0, 32.0, 24.0), MOUNT, stride=2, min_height_m=-10, max_height_m=10)
    assert again.tobytes() == a.tobytes()
    small = O.obstacle_points(d[:24], (60.0, 60.0, 32.0, 24.0), MOUNT, stride=2,
                              min_height_m=-10, max_height_m=10)
    assert len(small) == len(a) // 2                        # and a new image size


def test_depth_to_metres_strides_like_slicing_the_full_frame():
    raw = np.arange(7 * 9, dtype=np.uint16).reshape(7, 9) * 100
    full = O.depth_to_metres(raw.tobytes(), "16UC1", 7, 9)
    assert np.array_equal(O.depth_to_metres(raw.tobytes(), "16UC1", 7, 9, 4), full[::4, ::4])
    f = raw.astype(np.float32)
    assert np.array_equal(O.depth_to_metres(f.tobytes(), "32FC1", 7, 9, 3), f[::3, ::3])
    assert O.depth_to_metres(b"", "rgb8", 0, 0, 4) is None
