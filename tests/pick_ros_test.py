"""nodes/pick_ros.py: the adapters that put scripts/pick_core.py on arm_driver's board, the ROS
camera, the magnet and the base. Fakes only: no ROS, no hardware."""
import sys
import math
import threading
import types
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "tests"))
import arm_driver as ad  # noqa: E402
import feetech as ft  # noqa: E402
import pick_ros as pr  # noqa: E402
from arm_driver_test import CFG, arm_bus, READY  # noqa: E402


def test_arm_io_reads_writes_and_holds_without_a_jerk():
    bus = arm_bus(present_deg=READY)
    io = pr.BusArmIO(bus, CFG["head"]["cal"], CFG["arm"]["cal"])
    pos = io.read()
    assert set(pos) == set(pr.ARM + pr.HEAD)
    assert abs(pos["shoulder_lift"] - READY["shoulder_lift"]) < 0.2
    io.hold(pr.ARM)
    hold_goal = bus.goals[-1]
    for j in pr.ARM:
        sid = io.ids[j]
        assert hold_goal[sid] == bus.regs[sid][ft.PRESENT_POSITION]
        assert bus.regs[sid][ft.TORQUE_ENABLE] == 1
    io.write({"elbow_flex": 10.0})
    c = CFG["arm"]["cal"]["elbow_flex"]
    assert bus.goals[-1] == {io.ids["elbow_flex"]: ft.deg_to_raw(10.0, c["range_min"], c["range_max"])}
    io.set_torque_limit("wrist_flex", 100)
    assert bus.regs[io.ids["wrist_flex"]][pr.TORQUE_LIMIT] == 100


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.t += s


def _sent(turns=None):
    out = []

    def publish(x, y=0.0, w=0.0):
        out.append((x, y))
        if turns is not None:
            turns.append(w)
    return out, publish


def test_base_moves_for_dist_over_speed_and_stops():
    clock = FakeClock()
    sent, publish = _sent()
    base = pr.CmdVelBase(publish, lambda: {"state": "driving"}, threading.Event(), clock=clock)
    assert base.move(-0.15, 0.05)
    assert abs(clock.t - 3.0) < 0.1
    assert all(v == (-0.05, 0.0) for v in sent[:-3]) and sent[-3:] == [(0.0, 0.0)] * 3


def test_base_strafes_in_one_straight_line():
    clock = FakeClock()
    sent, publish = _sent()
    base = pr.CmdVelBase(publish, lambda: {"state": "driving"}, threading.Event(), clock=clock)
    assert base.move_xy(0.03, 0.04, 0.05)               # 5 cm at 5 cm/s: 1 s, 3:4 forward:left
    assert abs(clock.t - 1.0) < 0.1
    assert all(abs(x - 0.03) < 1e-9 and abs(y - 0.04) < 1e-9 for x, y in sent[:-3])
    assert sent[-3:] == [(0.0, 0.0)] * 3


def test_base_turns_in_place():
    clock, turns = FakeClock(), []
    sent, publish = _sent(turns)
    base = pr.CmdVelBase(publish, lambda: {"state": "driving"}, threading.Event(), clock=clock)
    assert base.turn(-40.0, 20.0)                       # 40 deg clockwise at 20 deg/s: 2 s
    assert abs(clock.t - 2.0) < 0.1
    assert all(abs(w - math.radians(-20.0)) < 1e-9 for w in turns[:-3]) and turns[-3:] == [0.0] * 3
    assert all(v == (0.0, 0.0) for v in sent)


class SlipFloor:
    """A base on odometry whose wheels only deliver `eff` of what is commanded (the real floor:
    40-60% short on the line-up's moves, 2026-11-29). Integrates each command over the clock."""

    def __init__(self, clock, eff=0.6, yaw=0.3, slide=0.0, swing=0.0):
        self.clock, self.eff, self.slide, self.swing = clock, eff, slide, swing
        self.x, self.y, self.yaw, self.cmd, self.t = 1.0, -2.0, yaw, (0.0, 0.0, 0.0), 0.0
        self.lost_after = None

    def publish(self, x, y=0.0, w=0.0):
        self._step()
        self.cmd = (x, y, w)

    def _step(self):
        dt, self.t = self.clock.t - self.t, self.clock.t
        vx, vy, w = (self.eff * v for v in self.cmd)
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * vx - s_ * vy) * dt + self.slide * abs(w) * dt   # a turn drags it sideways
        self.y += (s_ * vx + c * vy) * dt
        self.yaw += w * dt + self.swing * math.hypot(vx, vy) * dt        # a strafe turns it a little

    def odom(self):
        self._step()
        if self.lost_after is not None and self.clock.t > self.lost_after:
            return None
        return (self.x, self.y, self.yaw, self.clock.t)


def test_base_on_odometry_strafes_the_whole_way_on_a_slipping_floor():
    clock = FakeClock()
    f = SlipFloor(clock)
    base = pr.CmdVelBase(f.publish, lambda: {"state": "driving"}, threading.Event(), clock=clock, odom=f.odom)
    x0, y0, yaw0 = f.x, f.y, f.yaw
    assert base.move_xy(0.05, 0.16, 0.05)
    gx, gy = f.x - x0, f.y - y0   # back into the start frame
    done = (math.cos(yaw0) * gx + math.sin(yaw0) * gy, -math.sin(yaw0) * gx + math.cos(yaw0) * gy)
    assert abs(done[0] - 0.05) < 0.01 and abs(done[1] - 0.16) < 0.01, done
    assert f.cmd == (0.0, 0.0, 0.0)


def test_base_on_odometry_turns_the_whole_way():
    clock = FakeClock()
    f = SlipFloor(clock, eff=0.5)
    base = pr.CmdVelBase(f.publish, lambda: {"state": "driving"}, threading.Event(), clock=clock, odom=f.odom)
    yaw0 = f.yaw
    assert base.turn(-23.0, 20.0)
    assert abs(math.degrees(f.yaw - yaw0) + 23.0) < 1.5, math.degrees(f.yaw - yaw0)


def test_a_turn_that_shifts_the_base_still_finishes():
    # 2026-11-29: a 75 deg turn that slid the base 3 cm never counted as done (it wanted the
    # position too), sent zeros until base_driver idled, and the pick aborted "base stopped"
    clock = FakeClock()
    f = SlipFloor(clock, slide=0.05)
    idle_after = {"t": None}

    def state():   # base_driver: idle once only zeros have come for 3 s
        if f.cmd != (0.0, 0.0, 0.0):
            idle_after["t"] = None
        elif idle_after["t"] is None:
            idle_after["t"] = clock.t
        return {"state": "idle" if idle_after["t"] is not None and clock.t - idle_after["t"] > 3.0 else "driving"}
    base = pr.CmdVelBase(f.publish, state, threading.Event(), clock=clock, odom=f.odom)
    yaw0 = f.yaw
    assert base.turn(75.0, 20.0)
    assert abs(math.degrees(f.yaw - yaw0) - 75.0) < 1.5
    assert clock.t < 9.0, clock.t


def test_a_strafe_that_turns_the_base_still_finishes():
    clock = FakeClock()
    f = SlipFloor(clock, swing=0.5)    # ~5 deg over 35 cm
    base = pr.CmdVelBase(f.publish, lambda: {"state": "driving"}, threading.Event(), clock=clock, odom=f.odom)
    assert base.move_xy(-0.06, -0.35, 0.05)
    assert clock.t < 15.0, clock.t      # finished on the distance, not at the cap


def test_base_with_odometry_lost_stops_on_the_clock():
    clock = FakeClock()
    f = SlipFloor(clock)
    f.lost_after = 0.5
    base = pr.CmdVelBase(f.publish, lambda: {"state": "driving"}, threading.Event(), clock=clock, odom=f.odom)
    assert base.move_xy(0.10, 0.0, 0.05)    # 2 s timed: no further blind than that
    assert clock.t < 2.3, clock.t


def test_base_on_odometry_that_sees_no_motion_stops_on_the_clock():
    clock = FakeClock()
    f = SlipFloor(clock, eff=0.0)           # wheels spinning, going nowhere
    base = pr.CmdVelBase(f.publish, lambda: {"state": "driving"}, threading.Event(), clock=clock, odom=f.odom)
    assert base.move_xy(0.10, 0.0, 0.05)
    # the timed move's 2 s + 0.5 s of grace, not the 6 s cap: running on to the cap overshot over
    # twofold when the odometry was watching something that rides along (2026-12-16)
    assert 2.4 < clock.t < 2.8, clock.t


def test_base_gives_up_without_wheels():
    clock = FakeClock()
    sent, publish = _sent()
    base = pr.CmdVelBase(publish, lambda: {"state": "error"}, threading.Event(), clock=clock)
    assert not base.move(0.15, 0.05)
    assert clock.t < 1.5 and sent[-1] == (0.0, 0.0)      # stopped soon after START_S, wheels zeroed


def test_base_stops_on_abort():
    clock, abort = FakeClock(), threading.Event()
    sent, publish = _sent()
    def state():
        if clock.t > 1.0:
            abort.set()
        return {"state": "driving"}
    base = pr.CmdVelBase(publish, state, abort, clock=clock)
    assert not base.move(0.15, 0.05)
    assert clock.t < 1.5 and sent[-1] == (0.0, 0.0)


def _img(h, w, enc, data, sec=1, ns=0, step=None):
    return types.SimpleNamespace(height=h, width=w, encoding=enc, data=bytes(data), step=step or len(data) // h,
                                 header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=ns)))


def test_camera_bundle_converts_and_pairs_by_stamp():
    io = types.SimpleNamespace(last={"head_pan": 9.0, "head_tilt": 57.0})
    cam = pr.RosCamera(io)
    assert cam.latest() is None
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 200                                   # red in RGB
    cam.on_rgb(_img(2, 3, "rgb8", rgb.tobytes()))
    cam.on_depth(_img(2, 3, "16UC1", np.full((2, 3), 1234, np.uint16).tobytes()))
    cam.on_info(types.SimpleNamespace(k=[600, 0, 1.5, 0, 600, 1, 0, 0, 1]))
    b = cam.latest()
    assert b["color"][0, 0, 2] == 200 and b["color"][0, 0, 0] == 0   # BGR now
    assert abs(b["depth"][0, 0] - 1.234) < 1e-6 and b["K"][0, 0] == 600
    assert b["head_deg"] == (9.0, 57.0)
    cam.on_depth(_img(2, 3, "16UC1", np.zeros((2, 3), np.uint16).tobytes(), sec=2))  # 1 s apart
    assert cam.latest() is None


def test_magnet_io_asks_the_board():
    asked = []
    m = types.SimpleNamespace(ask=lambda c: asked.append(c) or ("ON" if c != "off" else "OFF"))
    io = pr.MagnetIO(m)
    io.on(30); io.rearm(); io.off()
    assert io.status() == "ON" and asked == ["on", "on", "off", "status"]


# ---- the Drop pin and the segmenter's surface query -------------------------------------------
def _hc():
    sys.path.insert(0, str(REPO / "scripts"))
    import head_cam
    return head_cam.HeadCam.load(REPO / "configs/calibration/robots/sortbots_head/sortbots_head_camera.json")


def test_the_arm_in_the_map_doesnt_depend_on_where_the_head_is():
    # TF's map -> camera_link is made from the live head mount (ad.live_mount); composed back
    # through the head model, the arm's frame in the map is the same at any head angle
    hc = _hc()
    # the arm's frame on base_link, level, where the arm sits (arm_board.yaml arm_xy_m); the
    # mount measured at the nav pose is then that through the head model at the nav pose
    nav = {"head_pan": 0.0, "head_tilt": 32.0}
    T_base_arm = np.eye(4)
    T_base_arm[:3, 3] = (0.005, -0.146, 0.81)
    L = np.eye(4)
    L[:3, :3] = ad.LINK_FROM_OPTICAL
    mount = T_base_arm @ hc.matrix(nav["head_pan"], nav["head_tilt"]) @ np.linalg.inv(L)
    yaw = math.radians(30)
    T_map_base = np.eye(4)
    T_map_base[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T_map_base[:3, 3] = (2.0, -1.0, 0.0)
    got = []
    for pan, tilt in ((0.0, 32.0), (72.0, 79.0), (-30.0, 50.0)):
        T_link = T_map_base @ ad.live_mount(mount, hc, nav, {"head_pan": pan, "head_tilt": tilt})
        got.append(pr.arm_in_map(T_link, hc, pan, tilt))
    assert np.allclose(got[0], got[1], atol=1e-9) and np.allclose(got[0], got[2], atol=1e-9)
    assert np.allclose(got[0], T_map_base @ T_base_arm, atol=1e-9)
    assert np.allclose(pr.LINK_FROM_OPTICAL, ad.LINK_FROM_OPTICAL)
    # a pin straight back out to the map lands on itself, at the table height asked for
    p = pr.pin_in_arm(got[0], (2.3, -0.8), -0.14)
    back = got[0] @ np.append(p, 1.0)
    assert np.allclose(back[:2], (2.3, -0.8), atol=1e-9) and p[2] == -0.14


def test_tf_matrix_reads_a_transform():
    q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25))
    tf = types.SimpleNamespace(transform=types.SimpleNamespace(
        rotation=q, translation=types.SimpleNamespace(x=1.0, y=2.0, z=3.0)))
    T = pr.tf_matrix(tf)
    assert np.allclose(T[:3, 3], (1, 2, 3)) and abs(math.atan2(T[1, 0], T[0, 0]) - 0.5) < 1e-9


class _QClock:
    def __init__(self, on_sleep):
        self.t, self.on_sleep = 0.0, on_sleep

    def monotonic(self):
        return self.t

    def time(self):
        return 1.8e9 + self.t

    def sleep(self, dt):
        self.t += dt
        self.on_sleep()


def _mask_msg(stamp, mask):
    sec = int(stamp)
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(
        sec=sec, nanosec=int(round((stamp - sec) * 1e9)))), height=mask.shape[0], width=mask.shape[1],
        step=mask.shape[1], data=(mask.astype(np.uint8) * 255).tobytes())


def test_surface_query_matches_its_answer_by_id_and_stamp():
    import json
    sent, plan = [], []
    m = np.zeros((4, 6), bool)
    m[1:3, 2:5] = True

    def answer():
        if sent and not plan:
            qid = json.loads(sent[-1])["id"]
            # someone else's answer first, then a mask from an older frame, then the right pair
            q.on_result(types.SimpleNamespace(data=json.dumps({"id": "other", "n": 1, "stamp": 5.0})))
            q.on_mask(_mask_msg(4.0, ~m))
            q.on_result(types.SimpleNamespace(data=json.dumps({"id": qid, "n": 1, "stamp": 5.0})))
            plan.append(1)
        elif plan == [1]:
            q.on_mask(_mask_msg(5.0, m))
            plan.append(2)
    q = pr.SurfaceQuery(sent.append, clock=_QClock(answer))
    mask, why = q.mask("table")
    assert json.loads(sent[0])["cls"] == "table"
    assert why == "" and mask is not None and (mask == m).all()


def test_surface_query_says_why_when_nothing_answers():
    import json
    q = pr.SurfaceQuery(lambda text: None, timeout_s=0.5, clock=_QClock(lambda: None))
    assert q.mask("table")[0] is None and "no answer from the segmenter" in q.mask("table")[1]
    sent = []

    def none_found():
        if sent:
            q2.on_result(types.SimpleNamespace(data=json.dumps({"id": json.loads(sent[-1])["id"], "n": 0})))
    q2 = pr.SurfaceQuery(sent.append, clock=_QClock(none_found))
    assert q2.mask("table") == (None, "no table detected")
