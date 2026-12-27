"""The real robot's one-button pick (scripts/pick_core.py, handeye.py's PICK) on the pieces
nodes/arm_driver.py already owns: the arm board, the magnet, and the ROS camera and base.

arm_driver imports this; it holds the board, so the pick runs in its process, on its own
thread, through these adapters (pick_core's duck-typed interfaces):

    BusArmIO    ArmIO on the held feetech.Bus (lerobot DEGREES, the repo calibration)
    RosCamera   Camera: /<id>/camera/{rgb,depth,camera_info}, subscribed only while a pick
                runs (a 848x480 RGB + depth pair at 30 fps is real CPU on the Orin)
    MagnetIO    Magnet: arm_driver's Magnet thread, with a synchronous status() ask
    CmdVelBase  Base: drives by publishing /<id>/cmd_vel (base_driver owns the wheels), and
                gives up if /<id>/base_status doesn't say "driving" soon: handeye's
                drive_base returning False, which stops the place before the arm swings

    SurfaceQuery  SurfaceSeg: asks nodes/dynamic_segment.py for a surface class's mask
                (/<id>/surface_query -> /<id>/camera/surface_seg + surface_query/result)
    pin_in_arm  a map point (a Drop pin) in the arm's frame, from one map -> camera_link lookup

No ROS imports at module level: the tests drive these with fakes.
"""
from __future__ import annotations

import logging
import math
import threading
import time

import feetech as ft

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
HEAD = ["head_pan", "head_tilt"]
TORQUE_LIMIT = (48, 2)


class BusArmIO:
    """pick_core's ArmIO on one held board: read/write in lerobot's DEGREES convention."""

    def __init__(self, bus, head_cal: dict, arm_cal: dict):
        self.bus = bus
        self.cal = {**{m: head_cal[m] for m in HEAD}, **{j: arm_cal[j] for j in ARM}}
        self.ids = {j: int(c["id"]) for j, c in self.cal.items()}
        self.last = {}
        self.goal = {}   # the last goal written per joint: arm_driver's pick_trace (no second bus reader)

    def _deg(self, j, raw):
        c = self.cal[j]
        return ft.raw_to_deg(raw, c["range_min"], c["range_max"])

    def _raw(self, j, deg):
        c = self.cal[j]
        return ft.deg_to_raw(deg, c["range_min"], c["range_max"])

    def read(self):
        out = {j: self._deg(j, self.bus.read(sid, ft.PRESENT_POSITION)) for j, sid in self.ids.items()}
        self.last = out
        return dict(out)

    def write(self, deg: dict):
        self.bus.sync_write(ft.GOAL_POSITION, {self.ids[j]: self._raw(j, d) for j, d in deg.items()})
        self.goal = {**self.goal, **deg}

    def set_torque_limit(self, joint, raw):
        self.bus.write(self.ids[joint], TORQUE_LIMIT, int(max(0, min(1000, raw))))

    def hold(self, joints):
        """handeye's set_hold: goal = present, then torque on (never a jerk)."""
        now = {j: self._deg(j, self.bus.read(self.ids[j], ft.PRESENT_POSITION)) for j in joints}
        self.write(now)
        for j in joints:
            self.bus.write(self.ids[j], ft.TORQUE_ENABLE, 1)
            self.bus.write(self.ids[j], ft.LOCK, 1)


def image_to_bgr(msg):
    import numpy as np
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    return a[..., ::-1].copy() if msg.encoding.lower() == "rgb8" else a.copy()


def depth_to_m(msg):
    import numpy as np
    if msg.encoding in ("16UC1", "mono16"):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32) * 0.001
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width).copy()
    raise ValueError(f"depth encoding {msg.encoding}")


class RosCamera:
    """pick_core's Camera from the RealSense topics (depth aligned to colour, one camera_info).
    Frames are paired by nearest stamp; head_deg is the head the pick last read, which is where
    the head sat while the frame was taken (pick_core reads the head after a move settles)."""

    MAX_SKEW_S = 0.025

    def __init__(self, io: BusArmIO):
        self.io = io
        self.lock = threading.Lock()
        self.rgb = self.depth = self.K = None
        self.seq = 0

    @staticmethod
    def _t(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_rgb(self, msg):
        with self.lock:
            self.rgb = msg
            self.seq += 1

    def on_depth(self, msg):
        with self.lock:
            self.depth = msg

    def on_info(self, msg):
        import numpy as np
        with self.lock:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def latest(self):
        with self.lock:
            rgb, depth, K, seq = self.rgb, self.depth, self.K, self.seq
        if rgb is None or depth is None or K is None or abs(self._t(rgb) - self._t(depth)) > self.MAX_SKEW_S:
            return None
        head = self.io.last
        return {"color": image_to_bgr(rgb), "depth": depth_to_m(depth), "K": K, "stamp": seq,
                "head_deg": (head.get("head_pan", 0.0), head.get("head_tilt", 0.0))}


class MagnetIO:
    """pick_core's Magnet on arm_driver's Magnet thread. on/off wait for the board's reply;
    status() asks the board, so a confirmation is the ESP32's word, as handeye trusts."""

    def __init__(self, magnet, wait_s=2.0):
        self.m, self.wait_s = magnet, wait_s

    def on(self, seconds=None):
        self.m.ask("on")

    def off(self):
        self.m.ask("off")

    def rearm(self):
        self.m.ask("on")

    def status(self):
        return self.m.ask("status")


class CmdVelBase:
    """pick_core's Base: a straight move (or a strafe, move_xy, or a turn in place) by publishing
    cmd_vel, the way the drive pad does. publish(x, y, w) sends a Twist with linear.x = x,
    linear.y = y (m/s, forward and left), angular.z = w (rad/s, counter-clockwise);
    base_state() is base_driver's last status."""

    HZ = 20
    START_S = 0.8   # base_driver opens the board on the first command; this long to say "driving"

    # Closed on odometry (2026-11-29): timed, the line-up's turns and strafes came up 40-60% short
    # on the real floor (a 23 deg turn left the box 13 deg off, then 8, then 6; a 16 cm strafe
    # went ~10), so each box took two or three line-ups. With odom(), it drives until the visual
    # odometry says it has gone that far; odometry stale or lost, it finishes on the clock as before.
    ODOM_STALE_S = 0.4
    DONE_M, DONE_DEG = 0.008, 1.0
    MIN_MPS, MIN_DPS = 0.015, 4.0
    GAIN_MPS, GAIN_DPS = 1.5, 2.0     # per metre and per degree left to go

    def __init__(self, publish, base_state, abort, clock=time, odom=None):
        """odom: optional, () -> (x, y, yaw rad, monotonic time it arrived) or None, the base's
        pose in the odometry frame (None while tracking is lost)."""
        self.publish, self.base_state, self.abort, self.clock = publish, base_state, abort, clock
        self.odom = odom

    def move(self, dist_m, speed_mps):
        return self.move_xy(dist_m, 0.0, speed_mps)

    def move_xy(self, dx_m, dy_m, speed_mps):
        """dx forward, dy left (metres) in one straight line at speed_mps, logged (_logged)."""
        return self._logged(f"move {dx_m * 100:+.1f} cm forward {dy_m * 100:+.1f} cm left",
                            lambda: self._move_xy(dx_m, dy_m, speed_mps))

    def turn(self, deg, dps):
        """Turn in place, deg counter-clockwise, at dps, logged (_logged)."""
        return self._logged(f"turn {deg:+.1f} deg", lambda: self._turn(deg, dps))

    def _logged(self, asked, run):
        """run() with one log line after: what was asked, what the odometry says it did (in the
        frame it started in), odometry- or clock-driven, how it ended. The base driver only
        sees cmd_vel, and two boxes went on the floor with no record of where the wheels took
        the robot (2026-12-12)."""
        o0, t0 = self._odom_now(), self.clock.monotonic()
        ok = run()
        o1 = self._odom_now()
        if o0 is not None and o1 is not None:
            gx, gy = o1[0] - o0[0], o1[1] - o0[1]
            c, s_ = math.cos(o0[2]), math.sin(o0[2])
            did = (f"odometry: {(c * gx + s_ * gy) * 100:+.1f} cm forward {(-s_ * gx + c * gy) * 100:+.1f} cm left, "
                   f"turned {math.degrees((o1[2] - o0[2] + math.pi) % (2 * math.pi) - math.pi):+.1f} deg")
        else:
            did = "odometry " + ("lost by the end" if o0 is not None else "stale: driven on the clock")
        _log.info("base: %s asked; %s; %s in %.1f s", asked, did,
                  "done" if ok else "stopped" + (" (abort)" if self.abort.is_set() else " (no wheels / cap)"),
                  self.clock.monotonic() - t0)
        return ok

    def _move_xy(self, dx_m, dy_m, speed_mps):
        speed, dist = abs(float(speed_mps)), math.hypot(dx_m, dy_m)
        if speed <= 0 or dist == 0:
            return True
        if self._odom_now() is not None:
            return self._drive_to(dx_m, dy_m, 0.0, speed, 0.0, dist / speed)
        return self._drive(dx_m / dist * speed, dy_m / dist * speed, 0.0, dist / speed)

    def _turn(self, deg, dps):
        rate = abs(float(dps))
        if rate <= 0 or deg == 0:
            return True
        if self._odom_now() is not None:
            return self._drive_to(0.0, 0.0, math.radians(deg), 0.0, math.radians(rate), abs(deg) / rate)
        return self._drive(0.0, 0.0, math.radians(math.copysign(rate, deg)), abs(deg) / rate)

    def _odom_now(self):
        if self.odom is None:
            return None
        o = self.odom()
        if o is None or self.clock.monotonic() - o[3] > self.ODOM_STALE_S:
            return None
        return o

    def _drive_to(self, dx, dy, dyaw, vmax, wmax, nominal_s):
        """Drive by (dx, dy) in the start frame, or turn dyaw (rad), until the odometry says so.
        Stale or lost odometry: on at the last command until nominal_s, as _drive. At most
        2 x nominal_s + 2 s either way: a wheel that slips forever must not drive forever."""
        o0 = self._odom_now()
        x0, y0, yaw0 = o0[0], o0[1], o0[2]
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        t0 = self.clock.monotonic()
        cap = 2.0 * nominal_s + 2.0
        dist = math.hypot(dx, dy)
        # until the odometry says otherwise (and on, should it go stale): the timed move's command
        cmd = ((dx / dist * vmax, dy / dist * vmax, 0.0) if dist else (0.0, 0.0, math.copysign(wmax, dyaw)))
        ok = True
        try:
            while True:
                now = self.clock.monotonic()
                if self.abort.is_set():
                    ok = False
                    break
                if now - t0 > cap:
                    break
                o = self._odom_now()
                if o is None:
                    if now - t0 >= nominal_s:   # blind: no further than the timed move would go
                        break
                else:
                    gx, gy = o[0] - x0, o[1] - y0
                    done_x, done_y = c0 * gx + s0 * gy, -s0 * gx + c0 * gy   # in the start frame
                    turned = (o[2] - yaw0 + math.pi) % (2 * math.pi) - math.pi
                    ex, ey, eyaw = dx - done_x, dy - done_y, dyaw - turned
                    e = math.hypot(ex, ey)
                    # Driven for the whole nominal time and the odometry says it hardly moved: it is
                    # looking at something that rides along (the basket), or the wheels slip. Stop
                    # at the timed distance; running on to the cap overshot over twofold (2026-12-16).
                    if now - t0 >= nominal_s + 0.5 and (e > 0.7 * dist if dist else abs(eyaw) > 0.7 * abs(dyaw)):
                        _log.warning("base: odometry sees almost no motion: stopped on the clock")
                        break
                    # done on what was asked for only: a turn in place shifts the base a few cm
                    # (it doesn't pivot on base_link), and a strafe turns it a degree or so. Judged on
                    # both, a finished turn sent zeros until base_driver idled and the pick read
                    # "base stopped" (2026-11-29).
                    if (not vmax or e < self.DONE_M) and (not wmax or abs(math.degrees(eyaw)) < self.DONE_DEG):
                        break
                    v = 0.0 if e < self.DONE_M else min(vmax, max(self.MIN_MPS, self.GAIN_MPS * e)) if vmax else 0.0
                    # the error is in the start frame; the wheels go by the frame it has turned to
                    cr, sr = math.cos(turned), math.sin(turned)
                    vx, vy = (cr * ex + sr * ey) / max(e, 1e-9) * v, (-sr * ex + cr * ey) / max(e, 1e-9) * v
                    w = 0.0
                    if wmax and abs(math.degrees(eyaw)) >= self.DONE_DEG:
                        w = math.copysign(min(wmax, max(math.radians(self.MIN_DPS),
                                                        math.radians(self.GAIN_DPS * abs(math.degrees(eyaw))))), eyaw)
                    cmd = (vx, vy, w)
                    if not vmax and not wmax:
                        break
                self.publish(*cmd)
                st = self.base_state() or {}
                if now - t0 > self.START_S and st.get("state") != "driving":
                    ok = False   # no wheels (board unplugged, busy, error): stop before the arm swings
                    break
                self.clock.sleep(1.0 / self.HZ)
        finally:
            for _ in range(3):
                self.publish(0.0, 0.0, 0.0)
        return ok

    def _drive(self, vx, vy, wz, dur_s):
        t0 = self.clock.monotonic()
        end = t0 + dur_s
        ok = True
        try:
            while self.clock.monotonic() < end:
                if self.abort.is_set():
                    ok = False
                    break
                self.publish(vx, vy, wz)
                st = self.base_state() or {}
                if self.clock.monotonic() - t0 > self.START_S and st.get("state") != "driving":
                    ok = False   # no wheels (board unplugged, busy, error): stop before the arm swings
                    break
                self.clock.sleep(1.0 / self.HZ)
        finally:
            for _ in range(3):
                self.publish(0.0, 0.0, 0.0)
        return ok


_log = logging.getLogger("pick_core.base")   # under pick_core's logger: arm_driver forwards it


# camera_link <- the optical frame: arm_driver.LINK_FROM_OPTICAL (the same numbers; this module
# can't import the node)
LINK_FROM_OPTICAL = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))


def arm_in_map(T_map_link, hc, pan_deg, tilt_deg):
    """map <- the SO-101 arm's base frame (pick_core's frame), 4x4: map -> camera_link as TF has
    it, through the optical frame, back to the arm by the head model at these head angles. The
    live head TF is made from the same model, so the two agree whatever the head's angle."""
    import numpy as np
    L = np.eye(4)
    L[:3, :3] = LINK_FROM_OPTICAL
    return np.asarray(T_map_link, float) @ L @ np.linalg.inv(hc.matrix(pan_deg, tilt_deg))


def pin_in_arm(T_map_arm, xy, z_arm):
    """A map pin (x, y) in the arm's frame, at height z_arm there (the map has no table height:
    the look goes where a table top would be). Map and arm z are both up on a level robot."""
    import numpy as np
    p = (np.linalg.inv(np.asarray(T_map_arm, float)) @ np.array([float(xy[0]), float(xy[1]), 0.0, 1.0]))[:3]
    p[2] = float(z_arm)
    return p


def tf_matrix(tf):
    """4x4 of a geometry_msgs/TransformStamped."""
    import numpy as np
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, (t.x, t.y, t.z)
    return T


class SurfaceQuery:
    """pick_core's SurfaceSeg over nodes/dynamic_segment.py's query: mask(cls) publishes
    {"cls", "id"} and waits for the answer with that id, and the mask image with its stamp.
    publish(text) sends on /<id>/surface_query; on_result / on_mask are the two subscriptions'
    callbacks. The segmenter is off on the robot unless asked for (run_robot.sh --dynamic-seg
    model): then nothing answers, and the place goes on from the depth alone, saying so."""

    def __init__(self, publish, timeout_s=3.0, clock=time):
        self.publish, self.timeout_s, self.clock = publish, timeout_s, clock
        self.lock = threading.Lock()
        self.result = self.masks = None
        self.n = 0

    def on_result(self, msg):
        import json
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.result = d

    def on_mask(self, msg):
        import numpy as np
        a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width] > 0
        with self.lock:
            self.masks = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, a)

    def mask(self, cls):
        import json
        self.n += 1
        qid = f"q{self.n}-{int(self.clock.time() * 1000) % 100000}"
        with self.lock:
            self.result = None
        self.publish(json.dumps({"cls": cls, "id": qid}))
        t0 = self.clock.monotonic()
        while self.clock.monotonic() - t0 < self.timeout_s:
            with self.lock:
                r, m = self.result, self.masks
            if r is not None and r.get("id") == qid:
                if r.get("error"):
                    return None, r["error"]
                if not r.get("n"):
                    return None, f"no {cls} detected"
                if m is not None and abs(m[0] - float(r.get("stamp", -1))) < 1e-3:
                    return m[1], ""
            self.clock.sleep(0.02)
        return None, f"no answer from the segmenter in {self.timeout_s:.0f} s (is dynamic_seg running?)"
