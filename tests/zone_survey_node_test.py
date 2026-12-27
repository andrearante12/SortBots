"""nodes/zone_survey.py's node wiring, on stand-in ROS modules: main() builds the real node,
the test plays arm_driver (head_state), the camera (rendered depth) and TF, and checks what
comes out (head_cmd, the result, the latched status and cloud, nav mode at the end).
Runs under the system python3 with nothing sourced, as tests/task_manager_test.py does."""
from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "tests"))

from zone_grid_test import FLOOR, H, K, W, cam_pose  # noqa: E402
from _raycast import _render  # noqa: E402


def quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def tf_msg(R, t):
    x, y, z, w = quat(R)
    return types.SimpleNamespace(transform=types.SimpleNamespace(
        translation=types.SimpleNamespace(x=t[0], y=t[1], z=t[2]),
        rotation=types.SimpleNamespace(x=x, y=y, z=z, w=w)))


class World:
    """What the stand-ins read: the head where it was last sent, the robot at a map pose."""
    nav = (0.0, math.radians(32.0))    # arm_driver's nav pose for the head
    head = nav
    robot = (1.0, 2.0, 0.0)
    unregistered = 0
    cmds = modes = 0                   # head_cmd / robot_mode_cmd messages arm_driver has acted on


def install(monkeypatch):
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, m)
        return m

    class Msg:
        def __init__(self, data=""):
            self.data = data
            self.header = types.SimpleNamespace(stamp=None, frame_id="")

    class Node:
        def __init__(self, name):
            self.subs, self.pubs, self.timers, self.clients = {}, {}, [], {}

        def get_logger(self):
            return types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None,
                                         error=lambda *a, **k: None)

        def create_publisher(self, _t, topic, _q):
            p = types.SimpleNamespace(sent=[])
            p.publish = p.sent.append
            self.pubs[topic] = p
            return p

        def create_subscription(self, _t, topic, cb, _q):
            self.subs[topic] = cb
            return topic

        def destroy_subscription(self, topic):
            self.subs.pop(topic, None)

        def create_timer(self, period, cb, clock=None):
            self.timers.append(cb)

        def create_client(self, _t, name):
            c = types.SimpleNamespace(calls=[], service_is_ready=lambda: True)
            c.call_async = c.calls.append
            self.clients[name] = c
            return c

        def get_clock(self):
            return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: "stamp"))

        def destroy_node(self):
            pass

    class Buffer:
        def lookup_transform(self, target, source, _t):
            if (target, source) == ("robot_0/base_link", "robot_0/camera_color_optical_frame"):
                R, c = cam_pose(World.head[1] / math.pi * 180 - 17.0, World.head[0] / math.pi * 180)
                return tf_msg(R, c)
            if (target, source) == ("map", "robot_0/base_link"):
                x, y, yaw = World.robot
                R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
                return tf_msg(R, (x, y, 0.0))
            raise LookupError((target, source))

    class Listener:
        def __init__(self, buf, node):
            pass

        def unregister(self):
            World.unregistered += 1

    made = {}

    def spin(node):
        made["node"] = node

    rclpy = mod("rclpy", init=lambda: None, spin=spin, shutdown=lambda: None, ok=lambda: False,
                time=types.SimpleNamespace(Time=lambda: None))
    mod("rclpy.node", Node=Node)
    mod("rclpy.clock", Clock=lambda clock_type=None: None, ClockType=types.SimpleNamespace(STEADY_TIME=1))
    mod("rclpy.qos", QoSProfile=lambda **k: None, DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
        ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1), qos_profile_sensor_data=None)

    class JointState:
        def __init__(self):
            self.name, self.position = [], []

    class PointCloud2:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")

    mod("sensor_msgs")
    mod("sensor_msgs.msg", CameraInfo=object, Image=object, JointState=JointState, PointCloud2=PointCloud2,
        PointField=lambda **k: types.SimpleNamespace(**k))
    PointField = sys.modules["sensor_msgs.msg"].PointField
    PointField.FLOAT32 = 7
    mod("std_msgs")
    mod("std_msgs.msg", String=Msg)
    mod("std_srvs")
    mod("std_srvs.srv", Empty=types.SimpleNamespace(Request=lambda: "empty"))
    mod("tf2_ros", Buffer=Buffer, TransformListener=Listener)
    assert rclpy
    return made, Msg


@pytest.fixture
def node(monkeypatch, tmp_path):
    made, Msg = install(monkeypatch)
    cfg = tmp_path / "zs.yaml"
    cfg.write_text(json.dumps({"poses": {"pick": [{"pan_deg": 0, "tilt_deg": 67}, {"pan_deg": -45, "tilt_deg": 67}],
                                         "drop": [{"pan_deg": 0, "tilt_deg": 52}]},
                               "frames": 2, "settle_s": 0.2, "gate": True}))
    sys.modules.pop("zone_survey", None)
    import zone_survey
    clock = {"t": 100.0}
    monkeypatch.setattr(zone_survey.time, "monotonic", lambda: clock["t"])
    monkeypatch.setattr(zone_survey, "REPO", tmp_path)          # data/zones/ goes to tmp
    World.head, World.robot, World.unregistered = World.nav, (1.0, 2.0, 0.0), 0
    World.cmds = World.modes = 0
    zone_survey.main(["--config", str(cfg)])
    n = made["node"]
    n.clock, n.Msg, n.tmp = clock, Msg, tmp_path
    return n


def sent(n, topic):
    return n.pubs[topic].sent


def head_state(n):
    pan, tilt = World.head
    n.subs["/robot_0/head_state"](n.Msg(json.dumps({"pan": pan, "tilt": tilt, "held": True,
                                                    "nav": {"pan": World.nav[0], "tilt": World.nav[1]}})))


def arm_driver(n, follow_head=True):
    """Plays arm_driver: the head goes where it is sent and back to its nav pose on nav mode,
    which the node waits for before it answers (the result is held until the head is home)."""
    cmds, modes = sent(n, "/robot_0/head_cmd"), sent(n, "/robot_0/robot_mode_cmd")
    if follow_head and len(cmds) > World.cmds:
        World.head = tuple(cmds[-1].position)
    if len(modes) > World.modes and json.loads(modes[-1].data) == {"mode": "nav"}:
        World.head = World.nav
    World.cmds, World.modes = len(cmds), len(modes)
    head_state(n)


def depth_frame(n, boxes=()):
    R, c = cam_pose(World.head[1] / math.pi * 180 - 17.0, World.head[0] / math.pi * 180)
    d = _render(R, c, [FLOOR, *boxes], K=K, h=H, w=W)
    m = types.SimpleNamespace(data=d.astype(np.float32).tobytes(), encoding="32FC1", height=H, width=W,
                              header=types.SimpleNamespace(frame_id="robot_0/camera_color_optical_frame"))
    n.subs["/robot_0/camera/depth"](m)


def run(n, boxes=(), ticks=200, follow_head=True, creep_m=0.0):
    """Tick the node: the head goes wherever it is sent, a frame arrives every tick, the base
    creeps creep_m a tick."""
    for _ in range(ticks):
        n.clock["t"] += 0.1
        arm_driver(n, follow_head)
        if "/robot_0/camera/depth" in n.subs:
            depth_frame(n, boxes)
        World.robot = (World.robot[0] + creep_m, World.robot[1], World.robot[2])
        for cb in n.timers:
            cb()
        if sent(n, "/robot_0/zone_survey_result"):
            return json.loads(sent(n, "/robot_0/zone_survey_result")[-1].data)
    return None


def start(n, kind="pick"):
    n.subs["/robot_0/zone_survey_cmd"](n.Msg(json.dumps({"cmd": "survey", "task_id": "t1", "zone": "shelf",
                                                         "kind": kind})))
    n.subs["/robot_0/camera/camera_info"](types.SimpleNamespace(k=[K[0], 0, K[2], 0, K[1], K[3], 0, 0, 1]))


def test_a_survey_turns_the_head_through_its_poses_and_answers(node):
    start(node)
    res = run(node, boxes=[((0.7, 0.8), (-0.1, 0.1), (0.0, 0.05))])   # base_link: rendered from the robot
    assert res is not None and res["task_id"] == "t1" and res["zone"] == "shelf"
    cmds = {tuple(round(math.degrees(v)) for v in m.position) for m in sent(node, "/robot_0/head_cmd")}
    assert cmds == {(0, 67), (-45, 67)}
    # two poses can't see right and left: the gate says why
    assert res["ok"] is False and "not enough seen" in res["note"]
    st = json.loads(sent(node, "/robot_0/zone_status")[-1].data)
    assert st["state"] == "failed" and len(st["fits"]) == 2 and st["grid"]["n"] == 80
    assert any("#" in row for row in st["grid"]["rows"])        # the 5 cm box, 70 cm ahead
    cloud = sent(node, "/robot_0/zone_cloud")[-1]
    assert cloud.header.frame_id == "map" and cloud.width > 1000 and len(cloud.data) == 12 * cloud.width
    # head handed back, TF listener and camera dropped, a copy saved
    assert json.loads(sent(node, "/robot_0/robot_mode_cmd")[-1].data) == {"mode": "nav"}
    assert World.unregistered == 1 and "/robot_0/camera/depth" not in node.subs
    assert (node.tmp / "data" / "zones" / "shelf.json").is_file()
    assert np.load(node.tmp / "data" / "zones" / "shelf.npy").shape[1] == 3
    # mapping paused for the survey, resumed with the head home
    assert len(node.clients["/robot_0/rtabmap/pause"].calls) == 1
    assert len(node.clients["/robot_0/rtabmap/resume"].calls) == 1


def test_a_moving_base_fails_the_survey(node):
    start(node)
    res = run(node, ticks=60, creep_m=0.02)
    assert res["ok"] is False and "moved" in res["note"]


def test_cancel_and_a_head_that_never_arrives(node):
    start(node)
    node.subs["/robot_0/zone_survey_cmd"](node.Msg('{"cmd": "cancel"}'))
    res = run(node, ticks=20)
    assert res["ok"] is False and res["note"].startswith("cancelled")
    sent(node, "/robot_0/zone_survey_result").clear()
    start(node, kind="drop")
    res = run(node, follow_head=False, ticks=200)      # the head stays at the nav pose
    assert res["ok"] is False and "not there" in res["note"]
