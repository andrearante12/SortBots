"""nodes/gpu_odometry.py's bookkeeping and scripts/cuvslam_server.py's protocol, with a fake
tracker. No ROS, no GPU, no cuvslam."""
import math
import sys
import threading
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "scripts"))
import cuvslam_server as srv  # noqa: E402
import gpu_odometry as go  # noqa: E402


def rz(deg, t=(0, 0, 0)):
    a = math.radians(deg)
    return go.mat(t, (0, 0, math.sin(a / 2), math.cos(a / 2)))


def ry(deg, t=(0, 0, 0)):
    a = math.radians(deg)
    return go.mat(t, (0, math.sin(a / 2), 0, math.cos(a / 2)))


# base_link <- camera optical: the head 1.17 m up, optical z forward (base x), x right, y down
OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)


def head(pan_deg=0.0, tilt_deg=15.0):
    return rz(pan_deg, (-0.12, 0, 1.17)) @ ry(tilt_deg) @ OPT


def camera_in_world(T_O_B, T_B_C, world=np.eye(4)):
    """What a tracker started with the camera at `world` (in odom) reports: world <- camera."""
    return go.inv(world) @ T_O_B @ T_B_C


def test_quaternion_round_trip_at_every_angle():
    for deg in (0, 45, 179.9, -120, 180):
        for T in (rz(deg, (1, 2, 3)), ry(deg) @ rz(deg / 2)):
            q = go.quat(T)
            assert np.allclose(go.mat(T[:3, 3], q), T, atol=1e-9)


def test_still_base_with_a_sweeping_head_stays_put():
    st = go.VoState()
    start = head(0)
    for pan in (0, 20, 45, -30, 0):
        T = st.track(camera_in_world(np.eye(4), head(pan), world=start), head(pan))
        assert np.allclose(T, np.eye(4), atol=1e-9), pan


def test_base_motion_is_the_camera_motion_minus_the_head():
    st = go.VoState()
    start = head(10)
    st.track(camera_in_world(np.eye(4), head(10), start), head(10))
    moved = rz(30, (1.0, 0.5, 0))
    T = st.track(camera_in_world(moved, head(-25), start), head(-25))
    assert np.allclose(T, moved, atol=1e-9)


def test_a_restarted_tracker_continues_from_the_last_pose():
    st = go.VoState()
    st.track(camera_in_world(np.eye(4), head(), head()), head())
    p1 = rz(15, (0.4, 0, 0))
    st.track(camera_in_world(p1, head(), head()), head())
    st.restart()
    # the new tracker's world is wherever the camera was when it started again: there
    T = st.track(np.eye(4), head())
    assert np.allclose(T, p1, atol=1e-9)
    p2 = p1 @ rz(0, (0.3, 0, 0))
    T = st.track(camera_in_world(p2, head(), p1 @ head()), head())
    assert np.allclose(T, p2, atol=1e-9)


def test_wheel_guess_carries_the_base_while_paused_and_anchors_the_restart():
    st = go.VoState(use_planar=True)
    wheels = np.eye(4)
    st.track(camera_in_world(np.eye(4), head(), head()), head(), wheels)
    # vo drifted 5 cm from the wheels: the correction above them says so
    vo = rz(0, (1.05, 0, 0))
    wheels = rz(0, (1.0, 0, 0))
    T = st.track(camera_in_world(vo, head(), head()), head(), wheels)
    assert np.allclose(st.correction @ wheels, T, atol=1e-9)
    # paused: the wheels drive 0.5 m on, the held correction rides on them
    wheels2 = wheels @ rz(90, (0.5, 0, 0))
    est = st.estimate(wheels2)
    assert np.allclose(est, st.correction @ wheels2)
    assert np.allclose(est[:2, 3], [1.55, 0], atol=1e-9)
    # resumed: a fresh tracker anchors exactly there
    st.restart()
    T = st.track(np.eye(4), head(), wheels2)
    assert np.allclose(T, est, atol=1e-9)


def test_planar_drops_height_and_tilt():
    T = go.mat((1, 2, -0.11), (0.02, -0.03, math.sin(0.3), math.cos(0.3)))
    P = go.planar(T)
    assert P[2, 3] == 0 and np.allclose(P[2, :3], [0, 0, 1])
    assert math.isclose(go.yaw(P), go.yaw(T)) and np.allclose(P[:2, 3], [1, 2])


def test_reset_puts_the_base_at_the_origin_over_moved_wheels():
    st = go.VoState()
    wheels = rz(40, (2, 1, 0))
    st.track(camera_in_world(np.eye(4), head(), head()), head(), wheels)
    st.reset(wheels)
    assert np.allclose(st.estimate(wheels), np.eye(4), atol=1e-9)
    T = st.track(np.eye(4), head(), wheels)
    assert np.allclose(T, np.eye(4), atol=1e-9)


def test_body_twist():
    vx, vy, wz = go.body_twist(rz(90), rz(90, (0, 0.2, 0)) @ rz(10), 0.5)
    assert np.allclose([vx, vy, wz], [0.4, 0, math.radians(20)], atol=1e-9)


def test_ros_distortion_reorders_to_brown():
    assert srv.brown_from_ros("plumb_bob", [0, 0, 0, 0, 0]) == ("pinhole", [])
    assert srv.brown_from_ros("plumb_bob", [1, 2, 3, 4, 5]) == ("brown", [1, 2, 5, 3, 4])
    with pytest.raises(ValueError):
        srv.brown_from_ros("equidistant", [1, 2, 3, 4])


def test_shm_path_must_be_ours():
    for bad in ("/etc/passwd", "/dev/shm/other", "/dev/shm/sortbots_vo_x/../../etc/passwd"):
        with pytest.raises(ValueError):
            srv.shm_arrays({"path": bad, "rgb": [0, "|u1", [1]], "depth": [1, "<u2", [1]]})


class FakeTracker:
    """world <- camera = a translation that encodes what arrived: x the rgb mean, y the
    depth mean, z the stamp in seconds; None (lost) when the depth is all zero."""

    def __init__(self, cam):
        self.cam = cam

    def track(self, t_ns, rgb, depth):
        assert rgb.shape == (self.cam["height"], self.cam["width"], 3) and depth.dtype == np.uint16
        if not depth.any():
            return None
        return [float(rgb.mean()), float(depth.mean()), t_ns * 1e-9, 0, 0, 0, 1]


@pytest.fixture
def server():
    s = srv.serve("127.0.0.1", 0, factory=FakeTracker, report_s=0)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    yield s.server_address[1]
    s.shutdown()
    s.server_close()


@pytest.mark.parametrize("use_shm", [True, False])
def test_client_server_round_trip(server, use_shm):
    if use_shm and not Path(go.SHM_DIR).is_dir():
        pytest.skip("no /dev/shm")
    c = go.VoClient("test_robot", port=server, use_shm=use_shm)
    try:
        c.open({"width": 8, "height": 6, "fx": 5, "fy": 5, "cx": 4, "cy": 3})
        rgb = np.full((6, 8, 3), 7, np.uint8)
        depth = np.full((6, 8), 1500, np.uint16)
        T, ms = c.track(2_500_000_000, rgb, depth)
        assert np.allclose(T[:3, 3], [7, 1500, 2.5]) and ms is not None
        T, _ = c.track(2_600_000_000, rgb, np.zeros_like(depth))
        assert T is None
        c.reset()
        T, _ = c.track(2_700_000_000, rgb + 1, depth)
        assert np.allclose(T[:3, 3], [8, 1500, 2.7])
    finally:
        c.close()
    if use_shm:
        assert not Path(c.shm.path).exists()


def test_server_errors_come_back_as_words(server):
    c = go.VoClient("test_robot", port=server, use_shm=False)
    try:
        with pytest.raises(RuntimeError, match="track before open"):
            c.track(1, np.zeros((6, 8, 3), np.uint8), np.ones((6, 8), np.uint16))
    finally:
        c.close()
