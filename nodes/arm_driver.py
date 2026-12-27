#!/usr/bin/env python3
"""The real robot's arm board over ROS: the pan/tilt head, the SO-101 arm and the magnet.

    python3 nodes/arm_driver.py --robot-id robot_0     the node (platform:=real bringup)

One process owns the board (configs/arm_board.yaml), because the head and the arm share it
and a servo board takes one owner: anything that moves either goes through here.

    /<id>/head_cmd    sensor_msgs/JointState  head_pan_joint / head_tilt_joint, radians, in
                                              the sim's convention (tilt > 0 looks down), the
                                              same message the operator view's sliders send
    /<id>/head_state  std_msgs/String (JSON)  {"pan", "tilt"} radians where the head IS,
                                              "held", and "state"/"message" when it can't move
    /<id>/arm_cmd     std_msgs/String (JSON)  {"jog": {"out","left","up","tilt","wf","roll"},
                                              "level": 0..3}: each axis -1..1 (proportional, the
                                              touchpad's deflection), re-sent every ~80 ms while a
                                              finger is down (the deadman); {"magnet": "on"|"off"};
                                              {"stop": true}
    /<id>/arm_state   std_msgs/String (JSON)  "engaged", "state"/"message", "pose" (the tip in
                                              base_link: x, y, z m, pitch rad), "magnet"
    /<id>/pick_request std_msgs/String (JSON) {"cmd": "auto"} the one-button pick and place
                                              (scripts/pick_core.py, handeye.py's PICK);
                                              {"cmd": "pick_hold"} the pick without the place:
                                              it holds the package and hands the arm back to
                                              the pad; {"cmd": "save_place"} saves where the
                                              arm is now as the place pose;
                                              {"cmd": "unload"} the package in the body out
                                              onto the table pose (pick_core.unload), and
                                              {"cmd": "save_table"} saves that pose;
                                              {"cmd": "finish"} takes the package the arm was
                                              driven onto by hand: magnet on, lift, place;
                                              {"cmd": "rest"} back to the taught rest pose,
                                              releasing the magnet first if it's on;
                                              {"cmd": "cancel"} holds the arm where it is
    /<id>/arm_task     std_msgs/String (JSON) task_manager's drop task: {"cmd": "drop",
                                              "task_id", "x", "y", "cls"} sets the package in
                                              the body down on a free spot of the table at that
                                              map point (pick_core.unload with a look point);
                                              {"cmd": "cancel", "task_id"} aborts that task's
                                              run only (an operator's own pick is never hit)
    /<id>/pick_result  std_msgs/String (JSON)  a drop task's end: {"task_id", "result", "note"}
    /<id>/pick_status  std_msgs/String (JSON, latched) phase/busy/note/result, the keys the
                                              sim's magnet_pick.py publishes
    /<id>/pick_trace   std_msgs/String (JSON)  during a pick only, at the state rate: "phase",
                                              "goal_deg" / "read_deg" (the arm's last goal and
                                              last read, no extra bus traffic) and "pose" (the
                                              goal's tip, as arm_state's). arm_state goes quiet
                                              while the pick owns the board, so without this a
                                              bag of a failed pick had no arm at all (2026-11-20)
    /<id>/estop        std_msgs/Bool           true latches the e-stop (nodes/base_driver.py
                                              brakes the wheels): a running pick is aborted
                                              (the arm holds, the magnet is NOT dropped),
                                              and arm jogs and picks are refused until false
    /<id>/robot_mode_cmd std_msgs/String (JSON) {"mode": "nav" | "manip"}
    /<id>/robot_mode   std_msgs/String (JSON)  {"mode", "mapping": running|paused|unavailable}

Nav and manipulation are robot states. Manipulation pauses RTAB-Map's mapping (a full core on
the Orin, 2026-11-16, and the robot isn't exploring while it picks); nav resumes it on the same
map. Odometry runs in both: the place backs the base off, and the robot must stay localized.
A pick or rest switches to manipulation by itself; nav is refused while one runs. Nav holds
the head at head.nav_pose, and a /head_cmd in nav still turns it (2026-11-20: looking around
without leaving nav); entering nav, or a /head_cmd at the nav pose, hands it back.

--head-tf live (the robot's default): this node publishes <id>/base_link -> <id>/camera_link
from the head's angles (live_mount: the measured nav-pose mount times the hand-eye model's
camera motion since the nav pose), so the head can turn while mapping and the walls stay put.
--head-tf static: the launch publishes a fixed mount instead, and a head turned in nav pauses
mapping until it is back at the nav pose, by where it IS, not just where it was sent.

During a pick the pads are paused (their goal re-sends would fight it) and any arm pad touch
aborts it, as any key did on handeye's page. An abort holds the arm and never drops the magnet.

The arm jogs the HAND, not joints: scripts/arm_cartesian.py's teleop (radial / around the
base / up-down / tool tilt / wrist roll, damped-least-squares IK in so101_kin, joint speed
capped so a goal never outruns the servo), driven by the operator view's arm pad.

The servo work is head.py's, re-homed on nodes/feetech.py because lerobot isn't in the robot
container: the same calibration file, position mode, gains and limits, with every frame
checked against lerobot's (tests/feetech_test.py).

Safety:
- The board is opened on the first head command and a holder is never opened underneath
  (the Robot view's handeye pick, head.py keys): /<id>/head_state names it.
- The servo registers must match the calibration file (homing offset, position limits), as
  lerobot's is_calibrated checks: a swapped or re-homed servo is refused, not driven.
- Goals are clamped inside the calibrated range and slewed at `head.max_dps`.
- Torque comes on only after the goal is set to where the head already is, so it never jerks.
  The arm likewise, and its jog stops ARM_WATCHDOG after the last command (deadman).
- On stop the magnet is switched off and the arm HOLDS where it is, torque on: limp, it
  would drop onto whatever is under it (decided 2026-11-16; handeye.py goes limp instead).
"""
from __future__ import annotations

import argparse
import dataclasses
import fcntl
import glob
import json
import logging
import math
import os
import queue
import select
import signal
import struct
import sys
import termios
import threading
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
# so101_kin reads the arm's kinematic offsets from lerobot's calibration dir; in the robot
# container that is the repo copy (~/.cache isn't mounted there, scripts/calibration.sh).
os.environ.setdefault("HF_LEROBOT_CALIBRATION", str(REPO / "configs" / "calibration"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(REPO / "scripts"))
import feetech as ft  # noqa: E402
from drive_bridge import busy_message, holders  # noqa: E402

CONTROL_HZ = 50
STATE_HZ = 5
RETRY_OPEN_S = 2.0
MAGNET_PROBE_S = 5.0
PEEK_S = 1.0  # while not holding the board: read where the head is this often, torque untouched
POSE_STALE_S = 5.0  # a pose older than this isn't reported (a failed peek keeps the last one)
NAV_TOL_DEG = 3.0   # "back at the nav pose": servo settle plus the tilt's sag under the camera
# Live head TF (2026-11-20, --head-tf live, the robot's default): base_link -> camera_link
# follows the head, so the camera can turn while mapping. Published this often (above the
# camera's 15 fps, so tf2 interpolates every frame's stamp), from head reads this often while
# the head moves (the state rate's 5 Hz poll otherwise). 30 / 20 Hz always cost ~20% of a core
# on the Orin with Nav2 up (load 23, 2026-11-20).
HEAD_TF_HZ, HEAD_READ_HZ = 20.0, 20.0
HEAD_MOVING_S = 1.0   # this long after a head command or a changed read still counts as moving
# camera_link (RealSense body: x forward, y left, z up) <- its optical frame (z forward, x right,
# y down). The colour sensor's ~1.5 cm offset along y is left out: it only shifts the camera by
# (I - R) * offset as the head turns, under 1 cm at 30 deg.
LINK_FROM_OPTICAL = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))


def rpy_matrix(xyz, rpy):
    """4x4 from static_transform_publisher's xyz / roll-pitch-yaw (R = Rz Ry Rx)."""
    import numpy as np
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [float(v) for v in xyz]
    return T


def live_mount(mount, hc, nav_deg: dict, cur_deg: dict):
    """base_link <- camera_link with the head at cur_deg: the measured mount (true at the nav
    pose, configs/sensors/d435_real.yaml) times how the camera moved since the nav pose, from
    the hand-eye head model (head_cam.HeadCam: arm base <- optical frame at bus degrees). At
    the nav pose it IS the mount, so turning live on moves nothing that was mapped."""
    import numpy as np
    L = np.eye(4)
    L[:3, :3] = LINK_FROM_OPTICAL
    rel = np.linalg.inv(hc.matrix(nav_deg["head_pan"], nav_deg["head_tilt"])) @ \
        hc.matrix(cur_deg["head_pan"], cur_deg["head_tilt"])
    return np.asarray(mount) @ L @ rel @ np.linalg.inv(L)


def matrix_quat(R) -> tuple[float, float, float, float]:
    """3x3 rotation -> (x, y, z, w)."""
    m = [[float(R[i][j]) for j in range(3)] for i in range(3)]
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i][i] - m[j][j] - m[k][k]) * 2
    q = [0.0, 0.0, 0.0, (m[k][j] - m[j][k]) / s]
    q[i], q[j], q[k] = 0.25 * s, (m[j][i] + m[i][j]) / s, (m[k][i] + m[i][k]) / s
    return q[0], q[1], q[2], q[3]
# The arm board's link dropped out for ~1-2 s at a time (2026-11-16: ~25% of reads lost in
# bursts, through lerobot too). The cause was the arm's half-seated servo cable loading the
# shared line; reseated, 0 of 1488 were lost. Still ridden through, in case it comes back:
# opening retries fast for a while, and a held board is dropped only after this much silence.
LINK_LOST_S, OPEN_RETRY_FAST_S, OPEN_GIVE_UP_S = 5.0, 0.3, 6.0
GOAL_RESEND_S = 0.2
REST_RELEASE_S = 0.6  # Rest with the magnet on: release, wait this long for the package to drop
HELD_READ_TIMEOUT_S = 0.015  # a reply takes ~0.4 ms when it comes
# Every other peek, and the first head command, failed live (2026-11-16): the first read right
# after opening the port went unanswered. A short settle after open, and a longer reply wait
# than the 20 ms default, on every open of this board.
PEEK_SETTLE_S, PEEK_TIMEOUT_S = 0.03, 0.05
HEAD_JOINTS = {"head_pan_joint": "head_pan", "head_tilt_joint": "head_tilt"}
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOG_AXES = ("out", "left", "up", "tilt", "wf", "roll")
# handeye.py's speed buttons L1..L4 (arm_xpad.LEVELS' first four), multiplying the base speeds.
LEVELS = (0.25, 0.5, 0.75, 1.0)
TORQUE_LIMIT = (48, 2)  # RAM, 0..1000; handeye.py cuts it for the press and restores 1000


def load_config(path: Path) -> dict:
    with open(path) as f:
        cfg = yaml.safe_load(f)
    cfg["_path"] = str(path)
    head = cfg["head"]
    with open(REPO / head["calibration"]) as f:
        head["cal"] = json.load(f)
    for m in ("head_pan", "head_tilt"):
        if m not in head["cal"]:
            raise ValueError(f"{head['calibration']}: no {m}")
    arm = cfg.get("arm")
    if arm:
        with open(REPO / arm["calibration"]) as f:
            arm["cal"] = json.load(f)
        missing = [j for j in ARM_JOINTS if j not in arm["cal"]]
        if missing:
            raise ValueError(f"{arm['calibration']}: no {missing}")
    return cfg


def head_limits(cal: dict, margin: float) -> dict:
    """Degrees around the calibrated centre, `margin` inside each stop (head.py limits())."""
    out = {}
    for m, c in cal.items():
        lo = ft.raw_to_deg(c["range_min"], c["range_min"], c["range_max"])
        hi = ft.raw_to_deg(c["range_max"], c["range_min"], c["range_max"])
        out[m] = (lo + margin, hi - margin)
    return out


def homing_register(offset: int) -> int:
    """Homing_Offset as the servo stores it: sign-magnitude on bit 11."""
    return abs(offset) | (1 << 11 if offset < 0 else 0)


class CalibrationMismatch(ft.BusError):
    """The servos answer, but not as the calibration file says: never retried into."""


class Head:
    """Commands in, goal frames out, on whatever bus `opener` returns. `now` is passed in so
    the tests can run it on a fake clock."""

    def __init__(self, cfg: dict, opener=None, holders_of=holders):
        h = cfg["head"]
        self.port, self.cal = cfg["port"], h["cal"]
        self.ids = {m: int(self.cal[m]["id"]) for m in ("head_pan", "head_tilt")}
        self.sign = {"head_pan": float(h.get("pan_sign", 1.0)), "head_tilt": float(h.get("tilt_sign", 1.0))}
        self.max_dps = float(h.get("max_dps", 90.0))
        self.pid = h.get("pid") or {"p": 16, "i": 0, "d": 32}
        self.lim = head_limits(self.cal, float(h.get("margin_deg", 2.0)))
        # Where nav mode holds the camera, in /head_cmd's radians: the static base_link ->
        # camera_link mount (configs/sensors/d435_real.yaml) is what mapping assumes.
        nav = h.get("nav_pose") or {}
        self.nav = {"head_pan_joint": math.radians(float(nav.get("pan_deg", 0.0))),
                    "head_tilt_joint": math.radians(float(nav.get("tilt_deg", 0.0)))}
        self.opener = opener or (lambda port, timeout_s=0.02: ft.Bus(port, timeout_s=timeout_s))
        self.holders_of = holders_of
        self.bus = None
        self.looking = False    # nav: turned by the operator, so hold_nav leaves it (mapping pauses)
        self.target = None      # degrees, where the operator wants it
        self.goal = None        # degrees, slewed toward target, what was last sent
        self.pos = None         # degrees, last read
        self.pos_at = -1e9
        self.next_open = 0.0
        self.next_peek = 0.0
        self.open_fail_since = None
        self.read_fail_since = None
        self.goal_sent_at = -1e9
        self.state, self.message = "idle", ""
        # The board as the operator view shows it (feetech.probe's words), from the peek while
        # not holding it: unplugged or unpowered showed only once a press failed (2026-11-19).
        # The arm's ids are pinged too: one board, and a dead arm cable is worth saying.
        arm_cal = (cfg.get("arm") or {}).get("cal") or {}
        self.arm_ids = [int(c["id"]) for c in arm_cal.values() if isinstance(c, dict) and "id" in c]
        self.board, self.missing = "unknown", []

    # -- conversions: the sim's radians <-> head.py's degrees -----------------------------------
    def to_deg(self, m, rad):
        lo, hi = self.lim[m]
        return max(lo, min(hi, self.sign[m] * math.degrees(rad)))

    def to_rad(self, m, deg):
        return math.radians(deg) * self.sign[m]

    def command(self, joints: dict, now: float):
        """joints: {"head_pan_joint": rad, ...}; unknown names and non-numbers are ignored."""
        tgt = dict(self.target or {})
        for name, rad in joints.items():
            m = HEAD_JOINTS.get(name)
            try:
                rad = float(rad)
            except (TypeError, ValueError):
                continue
            if m and math.isfinite(rad):
                tgt[m] = self.to_deg(m, rad)
        if tgt:
            self.target = tgt
        if self.bus is None and now >= self.next_open:
            self._open(now)

    def nav_deg(self) -> dict:
        return {HEAD_JOINTS[n]: self.to_deg(HEAD_JOINTS[n], rad) for n, rad in self.nav.items()}

    def look(self, joints: dict, now: float):
        """Nav mode's /head_cmd: turn the head and keep it there, or, sent to the nav pose,
        hand it back to hold_nav."""
        self.command(joints, now)
        tgt = self.target or {}
        self.looking = any(abs(tgt.get(m, d) - d) > NAV_TOL_DEG for m, d in self.nav_deg().items())

    def off_nav(self) -> bool:
        """The head is away from the nav pose, or still on its way back: what it last read AND
        where it was sent both have to be there before mapping may resume."""
        want = self.nav_deg()
        return any(src and any(abs(src.get(m, d) - d) > NAV_TOL_DEG for m, d in want.items())
                   for src in (self.pos, self.target))

    def hold_nav(self, now):
        """Nav mode: aim at the nav pose and keep it there, unless the operator turned it
        (look). Called at STATE_HZ, so a board plugged in (or freed by another process)
        later is opened and aimed by itself."""
        if self.looking:
            if self.bus is None and now >= self.next_open:
                self._open(now)
            return
        want = self.nav_deg()
        if self.bus is None or self.target != want:
            self.command(self.nav, now)

    def _open(self, now):
        self.next_open = now + RETRY_OPEN_S
        held = self.holders_of(self.port)
        if held:
            self.state, self.message = "busy", busy_message(f"The arm board {self.port}", held)
            return
        bus = self.opener(self.port, timeout_s=PEEK_TIMEOUT_S)
        try:
            bus.open()
            time.sleep(PEEK_SETTLE_S)  # the same first-read-after-open loss the peek hit
            self._configure(bus)
        except (OSError, ft.BusError) as e:
            try:
                bus.close()
            except OSError:
                pass
            if isinstance(e, ft.BusError) and not isinstance(e, CalibrationMismatch):
                # A link dropout: try again soon, and only call it an error once it has lasted.
                self.open_fail_since = self.open_fail_since if self.open_fail_since is not None else now
                if now - self.open_fail_since < OPEN_GIVE_UP_S:
                    self.next_open = now + OPEN_RETRY_FAST_S
                    self.state, self.message = "connecting", f"arm board not answering yet: {e}"
                    return
            self.open_fail_since = None
            self.state, self.message = "error", f"arm board {self.port}: {e}"
            return
        self.bus, self.open_fail_since, self.read_fail_since = bus, None, None
        self.state, self.message = "holding", ""

    def _configure(self, bus):
        for m, sid in self.ids.items():
            c = self.cal[m]
            if bus.read(sid, ft.MODEL_NUMBER) != ft.STS3215_MODEL:
                raise ft.BusError(f"{m} (id {sid}) is not an STS3215")
            # lerobot's is_calibrated: the registers must be the ones the file was made with.
            got = (bus.read(sid, ft.MIN_POSITION_LIMIT), bus.read(sid, ft.MAX_POSITION_LIMIT),
                   bus.read(sid, ft.HOMING_OFFSET))
            want = (c["range_min"], c["range_max"], homing_register(c["homing_offset"]))
            if got != want:
                raise CalibrationMismatch(f"{m} (id {sid}) registers {got} don't match the calibration {want}: "
                                  f"servo swapped or re-homed? Recalibrate (head.py calibrate)")
        for m, sid in self.ids.items():
            # head.py keys: configure_motors, position mode, the follower's gains, all with
            # torque off (the EEPROM lock opens with torque off). lerobot rewrites them on
            # every connect; here only a value that differs is written, since EEPROM wears.
            bus.write(sid, ft.TORQUE_ENABLE, 0)
            bus.write(sid, ft.LOCK, 0)
            for reg, val in ((ft.RETURN_DELAY, 0), (ft.MAX_ACCELERATION, 254), (ft.ACCELERATION, 254),
                             (ft.OPERATING_MODE, ft.POSITION_MODE), (ft.P_COEFFICIENT, int(self.pid["p"])),
                             (ft.I_COEFFICIENT, int(self.pid["i"])), (ft.D_COEFFICIENT, int(self.pid["d"]))):
                if bus.read(sid, reg) != val:
                    bus.write(sid, reg, val)
        # Start from where the head is, so torque-on never jerks it.
        pos = self._read(bus)
        bus.sync_write(ft.GOAL_POSITION, {self.ids[m]: self._raw(m, d) for m, d in pos.items()})
        for m, sid in self.ids.items():
            bus.write(sid, ft.TORQUE_ENABLE, 1)
            bus.write(sid, ft.LOCK, 1)
        self.pos, self.goal = pos, dict(pos)
        self.pos_at = time.monotonic()
        # An axis the first command didn't name stays where it is.
        self.target = {**pos, **(self.target or {})}

    def _raw(self, m, deg):
        c = self.cal[m]
        return ft.deg_to_raw(deg, c["range_min"], c["range_max"])

    def _read(self, bus, retries=2):
        out = {}
        for m, sid in self.ids.items():
            c = self.cal[m]
            out[m] = ft.raw_to_deg(bus.read(sid, ft.PRESENT_POSITION, retries=retries), c["range_min"], c["range_max"])
        return out

    def tick(self, now, dt):
        if self.bus is None:
            if self.state == "connecting" and now >= self.next_open:
                self._open(now)
            elif self.state == "error" and self.target is not None and self.board == "ok" \
                    and now >= self.next_open:
                self._open(now)       # the board came back (the peek saw it): hold again
            return
        if self.target is None:
            return
        step = self.max_dps * dt
        moved = False
        for m in self.ids:
            g, t = self.goal[m], self.target[m]
            ng = t if abs(t - g) <= step else g + math.copysign(step, t - g)
            if ng != g:
                self.goal[m], moved = ng, True
        # Re-sent while holding even when unchanged: a goal frame is never acknowledged, and one
        # lost in a link dropout would otherwise leave the head short of where it was sent.
        if moved or now - self.goal_sent_at >= GOAL_RESEND_S:
            self.goal_sent_at = now
            try:
                self.bus.sync_write(ft.GOAL_POSITION, {self.ids[m]: self._raw(m, d) for m, d in self.goal.items()})
            except (OSError, ft.BusError) as e:
                self._lost(now, f"arm board write failed: {e}")

    def poll(self, now):
        """Read where the head is, for /head_state (STATE_HZ, not every tick)."""
        if self.bus is None:
            self._peek(now)
            return
        try:
            # One quick attempt per servo: this runs on the node's only thread, and retried
            # reads through a link dropout held up the goal frames ~300 ms at a time, which
            # made the head lag the pad (2026-11-16). The next poll is 1/STATE_HZ away anyway.
            saved, self.bus.timeout_s = self.bus.timeout_s, HELD_READ_TIMEOUT_S
            try:
                self.pos, self.pos_at = self._read(self.bus, retries=0), now
            finally:
                self.bus.timeout_s = saved
            self.read_fail_since = None
            self.board, self.missing = "ok", []
        except OSError as e:
            self.board = "no_usb"
            self._lost(now, f"arm board gone: {e}")
        except ft.BusError as e:
            # A dropout: keep holding (the goal frames are re-sent) unless it has gone on.
            self.read_fail_since = self.read_fail_since if self.read_fail_since is not None else now
            if now - self.read_fail_since >= LINK_LOST_S:
                self.board = "no_power"
                self._lost(now, f"arm board silent for {LINK_LOST_S:.0f} s: {e}")

    def _peek(self, now):
        """Not holding the board: open it just long enough to read the head's position, so the
        operator view can show the sliders where the head is before anyone moves it. Reads only
        (torque untouched), and never while another process holds the board."""
        if now < self.next_peek:
            return
        self.next_peek = now + PEEK_S
        if self.holders_of(self.port):
            self.board = "busy"
            return
        bus = self.opener(self.port, timeout_s=PEEK_TIMEOUT_S)
        try:
            bus.open()
            time.sleep(PEEK_SETTLE_S)
            missing = []
            try:
                self.pos, self.pos_at = self._read(bus), now
            except ft.BusError:
                missing += list(self.ids.values())  # keep the last pose; status() ages it out
            for sid in self.arm_ids:
                try:
                    bus.read(sid, ft.MODEL_NUMBER, retries=0)
                except ft.BusError:
                    missing.append(sid)
            n = len(self.ids) + len(self.arm_ids)
            self.board = "no_power" if len(missing) == n else "partial" if missing else "ok"
            self.missing = missing
        except OSError:
            self.board, self.missing = "no_usb", []
        finally:
            try:
                bus.close()
            except OSError:
                pass

    def _lost(self, now, why):
        bus, self.bus = self.bus, None
        try:
            bus.close()
        except OSError:
            pass
        self.state, self.message = "error", why
        self.next_open = now + RETRY_OPEN_S

    def release(self, limp=True):
        """Close the board. limp: torque off first (head.py's own exit; the tilt may settle
        under its weight). The node passes limp=False: hold where it is (see the docstring)."""
        if self.bus is None:
            return
        bus, self.bus = self.bus, None
        try:
            for sid in (self.ids.values() if limp else ()):
                try:
                    bus.write(sid, ft.TORQUE_ENABLE, 0)
                except ft.BusError:
                    pass
        finally:
            bus.close()
        self.state = "idle"

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        s = {"held": self.bus is not None, "state": self.state, "message": self.message,
             "board": "ok" if self.bus is not None and self.read_fail_since is None else self.board,
             "missing": self.missing}
        if self.pos and now - self.pos_at <= POSE_STALE_S:
            s["pan"] = round(self.to_rad("head_pan", self.pos["head_pan"]), 4)
            s["tilt"] = round(self.to_rad("head_tilt", self.pos["head_tilt"]), 4)
            # calibrated servo degrees, handeye's head_deg: what the camera model takes
            s["deg"] = {"head_pan": round(float(self.pos["head_pan"]), 3), "head_tilt": round(float(self.pos["head_tilt"]), 3)}
        # where nav holds it, for the page's "back to the nav pose" key, and whether it's turned
        s["nav"] = {"pan": round(self.nav["head_pan_joint"], 4), "tilt": round(self.nav["head_tilt_joint"], 4)}
        s["looking"] = self.looking
        return s


class Arm:
    """Cartesian jog of the SO-101 on the board Head holds (scripts/arm_cartesian.py's loop):
    jog values in, joint goal frames out. `now` is passed in so tests run it on a fake clock."""

    def __init__(self, cfg: dict, kin=None):
        a = cfg["arm"]
        self.cal = a["cal"]
        self.ids = {j: int(self.cal[j]["id"]) for j in ARM_JOINTS}
        # handeye.py's jog_cfg, scaled by the speed level (default L2, x0.5: positioning, not racing)
        self.hand_mps = float(a.get("hand_mps", 0.10))
        self.tilt_rps = math.radians(float(a.get("tilt_dps", 45.0)))
        self.roll_rps = math.radians(float(a.get("roll_dps", 90.0)))
        self.joint_rps = math.radians(float(a.get("joint_dps", 150.0)))
        self.level = max(0, min(len(LEVELS) - 1, int(a.get("level", 1))))
        self.watchdog_s = float(a.get("watchdog_s", 0.5))
        self.pid = a.get("pid") or {"p": 16, "i": 0, "d": 32}
        margin = float(a.get("margin_deg", 2.0))
        # Calibrated range, `margin` inside each stop, in radians (arm_cartesian's lo/hi).
        lim = head_limits(self.cal, margin)
        self.lo = [math.radians(lim[j][0]) for j in ARM_JOINTS]
        self.hi = [math.radians(lim[j][1]) for j in ARM_JOINTS]
        # the end effector's own stop narrows the roll's jog too (so101_kin.load_roll_range)
        import so101_kin
        rr = so101_kin.load_roll_range()
        if rr is not None:
            self.lo[4], self.hi[4] = max(self.lo[4], math.radians(rr[0])), min(self.hi[4], math.radians(rr[1]))
        if kin is None:
            from so101_kin import SO101Kin
            kin = SO101Kin()
        self.kin = kin
        self.engaged = False
        self.q = None            # radians, the goal last sent (robot angles, arm_cartesian's q)
        self.target = None       # (x, y, z, pitch): the hand target the jog integrates
        self.pose = None         # where the tip IS (last read), for arm_state
        self.pose_at = -1e9
        self.jog, self.jog_at = dict.fromkeys(JOG_AXES, 0.0), -1e9
        self.goal_sent_at = -1e9
        self.state, self.message = "idle", ""

    def command(self, jog: dict, now: float, level=None):
        if level is not None:
            try:
                self.level = max(0, min(len(LEVELS) - 1, int(level)))
            except (TypeError, ValueError):
                pass
        clean = {}
        for k in JOG_AXES:
            try:
                v = float(jog.get(k, 0.0))
            except (TypeError, ValueError):
                v = 0.0
            clean[k] = max(-1.0, min(1.0, v)) if math.isfinite(v) else 0.0
        self.jog, self.jog_at = clean, now

    def stop(self):
        self.jog_at = -1e9

    def _clip(self, q):
        import numpy as np
        return np.clip(q, self.lo, self.hi)

    def _read_q(self, bus, retries=2):
        import numpy as np
        deg = []
        for j in ARM_JOINTS:
            c = self.cal[j]
            deg.append(ft.raw_to_deg(bus.read(self.ids[j], ft.PRESENT_POSITION, retries=retries),
                                     c["range_min"], c["range_max"]))
        return np.radians(deg)

    def _send(self, bus, q):
        bus.sync_write(ft.GOAL_POSITION, {
            self.ids[j]: ft.deg_to_raw(math.degrees(v), self.cal[j]["range_min"], self.cal[j]["range_max"])
            for j, v in zip(ARM_JOINTS, q)})

    def engage(self, bus):
        """Check the arm against its calibration, configure it like handeye.py's open_bus, set
        the goal to where it is, then torque on: engaging never moves it."""
        for j, sid in self.ids.items():
            c = self.cal[j]
            if bus.read(sid, ft.MODEL_NUMBER) != ft.STS3215_MODEL:
                raise ft.BusError(f"{j} (id {sid}) is not an STS3215")
            got = (bus.read(sid, ft.MIN_POSITION_LIMIT), bus.read(sid, ft.MAX_POSITION_LIMIT),
                   bus.read(sid, ft.HOMING_OFFSET))
            want = (c["range_min"], c["range_max"], homing_register(c["homing_offset"]))
            if got != want:
                raise CalibrationMismatch(f"{j} (id {sid}) registers {got} don't match the arm calibration "
                                          f"{want}: servo swapped or re-homed? Recalibrate")
        for j, sid in self.ids.items():
            bus.write(sid, ft.TORQUE_ENABLE, 0)
            bus.write(sid, ft.LOCK, 0)
            for reg, val in ((ft.RETURN_DELAY, 0), (ft.MAX_ACCELERATION, 254), (ft.ACCELERATION, 254),
                             (ft.OPERATING_MODE, ft.POSITION_MODE), (ft.P_COEFFICIENT, int(self.pid["p"])),
                             (ft.I_COEFFICIENT, int(self.pid["i"])), (ft.D_COEFFICIENT, int(self.pid["d"]))):
                if bus.read(sid, reg) != val:
                    bus.write(sid, reg, val)
            # handeye.py cuts the torque limit for the press; a crash mid-press must not leave
            # the arm weak, so every engage restores it (handeye.py does the same at open).
            bus.write(sid, TORQUE_LIMIT, 1000)
        # The folded rest pose sits a hair outside the margin (shoulder_lift -105.3 against a
        # -105.0 limit): clip what is read, as arm_cartesian does, or IK refuses every move.
        q_read = self._read_q(bus)
        self._send(bus, q_read)
        for sid in self.ids.values():
            bus.write(sid, ft.TORQUE_ENABLE, 1)
            bus.write(sid, ft.LOCK, 1)
        self.q = self._clip(q_read)
        self.target = self.kin.pose(self.q)
        self.pose, self.pose_at = self.kin.pose(q_read), time.monotonic()
        self.engaged = True
        self.state, self.message = "holding", ""

    def tick(self, bus, now, dt):
        """One control step: integrate the jog into a hand target, IK it, send joint goals."""
        import numpy as np
        if not self.engaged:
            return
        moving = now - self.jog_at <= self.watchdog_s and any(self.jog.values())
        if moving:
            # arm_xpad.cartesian_step, which handeye.py's touchpad drives (that module imports
            # evdev at the top, which the robot container doesn't have, hence the copy).
            j, k = self.jog, LEVELS[self.level]
            if j["wf"]:
                # direct wrist_flex. Which way "up" is depends on the motor sign: probe it at the
                # zero pose, NOT at q (tool pitch peaks with the magnet straight down, so a probe
                # at q flips sign there and the wrist dithered in place, live 2026-11-10).
                ref = np.zeros(5)
                probe = ref.copy()
                probe[3] += 1e-3
                up = 1.0 if self.kin.pose(probe)[3] > self.kin.pose(ref)[3] else -1.0
                self.q = self.q.copy()
                self.q[3] = min(self.hi[3], max(self.lo[3], self.q[3] + up * j["wf"] * self.tilt_rps * k * dt))
                self.target = self.kin.pose(self.q)   # the hand moves with the joint
            x, y, z, pitch = self.target
            r, th = math.hypot(x, y), math.atan2(y, x)
            r = max(0.03, r + j["out"] * self.hand_mps * k * dt)
            th += j["left"] * self.hand_mps * k * dt / max(r, 0.08)   # left = counter-clockwise from above
            z += j["up"] * self.hand_mps * k * dt
            pitch += j["tilt"] * self.tilt_rps * k * dt
            cand = np.array([r * math.cos(th), r * math.sin(th), z, pitch])
            q_try = self.q.copy()
            q_try[4] = min(self.hi[4], max(self.lo[4], q_try[4] + j["roll"] * self.roll_rps * k * dt))
            q_new, ok = self.kin.ik(cand, q_try, self.lo, self.hi)
            if not ok:
                # can't hold the tool tilt here (wrist_flex on a stop): put the HAND first and
                # let the tilt drift, instead of freezing the whole arm (arm_cartesian.py)
                q_new, ok = self.kin.ik(cand, q_try, self.lo, self.hi, pitch_w=0.001)
                if ok:
                    cand[3] = self.kin.pose(q_new)[3]
            if ok:
                cap = self.joint_rps * k * dt
                if np.any(np.abs(q_new - self.q) > cap + 1e-9):
                    q_new = self.q + np.clip(q_new - self.q, -cap, cap)
                    cand = self.kin.pose(q_new)
                self.target, self.q = cand, q_new
                self.message = ""
            else:
                self.q = q_try                      # the hand can't go there; roll still can
                self.message = "out of reach"
        if moving or now - self.goal_sent_at >= GOAL_RESEND_S:
            self.goal_sent_at = now
            self._send(bus, self.q)

    def poll(self, bus, now):
        # Read free as well as held: the joint angles go out on arm_state ("deg") so a recording
        # can be turned into calibration samples offline, and an arm moved by hand is the
        # easiest way to cover its poses (2026-12-11). Reading never moves it.
        saved, bus.timeout_s = bus.timeout_s, HELD_READ_TIMEOUT_S
        try:
            q = self._read_q(bus, retries=0)
            self.deg, self.deg_at = [round(math.degrees(float(v)), 3) for v in q], now
            if self.engaged:
                self.pose, self.pose_at = self.kin.pose(q), now
        except ft.BusError:
            pass
        finally:
            bus.timeout_s = saved

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        s = {"engaged": self.engaged, "state": self.state, "message": self.message}
        if self.pose is not None and now - self.pose_at <= POSE_STALE_S:
            x, y, z, p = (float(v) for v in self.pose)
            s["pose"] = {"x": round(x, 4), "y": round(y, 4), "z": round(z, 4), "pitch": round(p, 4)}
        # lerobot degrees, handeye's arm_deg (pan, lift, elbow, wrist_flex, wrist_roll)
        if getattr(self, "deg", None) is not None and now - self.deg_at <= POSE_STALE_S:
            s["deg"] = dict(zip(ARM_JOINTS, self.deg))
        s["level"] = self.level
        return s


class Magnet:
    """The electromagnet's ESP32 (hardware/magnet_esp32/main.py) on its CP2102, stdlib only:
    scripts/magnet.py's protocol (115200, "on [s]" / "off" / "status" / "ping", replies "ok ..."
    or "err ..."). Every exchange runs on its own thread: a reply can take up to a second, and
    the arm's 50 Hz loop must never wait on it.

    "on" is re-armed every `rearm_s` with `on <on_s>`: the firmware switches off by itself after
    its cap, so a dead process can't leave a package glued on (handeye.py's rearm_if_due)."""

    def __init__(self, cfg: dict):
        m = cfg.get("magnet") or {}
        self.port_glob = m.get("port_glob", "/dev/serial/by-id/usb-Silicon_Labs_CP2102*")
        self.on_s, self.rearm_s = float(m.get("on_s", 30)), float(m.get("rearm_s", 10))
        self.want = None            # "on" / "off" / None (nothing asked yet)
        self.board = None           # "ON" / "OFF" / None: what the ESP32 last said
        self.state, self.message = "idle", ""
        self.q = queue.Queue()
        self.fd = None
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set(self, on: bool):
        self.want = "on" if on else "off"
        self.q.put(self.want)

    def ask(self, cmd, timeout=3.0):
        """Run cmd ("on" / "off" / "status") on the magnet thread and wait for it: the pick
        needs the board's own answer. -> "ON" / "OFF", or None when the board can't say."""
        if cmd in ("on", "off"):
            self.want = cmd
        done = threading.Event()
        self.q.put((cmd, done))
        if not done.wait(timeout) or self.state == "error":
            return None
        return self.board

    def close(self):
        """Switch off, then stop the thread. Called on shutdown: the magnet never stays on."""
        if self.fd is not None or self.want == "on":
            self.q.put("off")
        self.q.put(None)
        self.thread.join(timeout=3)

    # -- serial, on the thread -----------------------------------------------------------------
    def _open(self):
        port = next(iter(sorted(glob.glob(self.port_glob))), None)
        if not port:
            raise OSError(f"no magnet board ({self.port_glob})")
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            # DTR/RTS reset the ESP32 (wired to EN/GPIO0): drop them. Opening already pulsed
            # them, so it is booting (magnet off, ~2 s): wait for a real pong, as magnet.py does.
            fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
        except Exception:
            os.close(fd)
            raise
        self.fd, self.buf = fd, b""
        deadline, last = time.monotonic() + 6.0, 0.0
        while time.monotonic() < deadline:
            if time.monotonic() - last > 0.6:
                os.write(fd, b"ping\n")
                last = time.monotonic()
            line = self._line(0.2)
            if line == "ok pong":
                return
        self._close_fd()
        raise OSError("the magnet's ESP32 never answered ping")

    def _close_fd(self):
        if self.fd is not None:
            fd, self.fd = self.fd, None
            os.close(fd)

    def _line(self, timeout):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buf:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                return None
            self.buf += os.read(self.fd, 256)
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def _ask(self, cmd):
        os.write(self.fd, (cmd + "\n").encode())
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            line = self._line(deadline - time.monotonic())
            if line is None:
                break
            if line.startswith(("ok", "err")) and line not in ("ok ready", "ok pong") \
                    and not line.startswith(("ok timeout", "ok heartbeat")):
                return line
        raise OSError(f"no reply to '{cmd}'")

    def _do(self, cmd):
        if self.fd is None:
            self._open()
        reply = self._ask(f"on {self.on_s:g}" if cmd == "on" else cmd)
        if reply.startswith("err"):
            raise OSError(reply)
        self.board = "ON" if cmd == "on" else "OFF" if cmd == "off" else self.board
        if cmd == "status":
            self.board = "ON" if "on" in reply.lower().split() else "OFF"

    def _run(self):
        next_rearm = None
        while not self._stop.is_set():
            # Idle, it asks the board's status every MAGNET_PROBE_S: an unplugged or re-plugged
            # magnet shows on the page by itself, not only at the next press (2026-11-19).
            timeout = MAGNET_PROBE_S if next_rearm is None else max(0.0, next_rearm - time.monotonic())
            try:
                cmd = self.q.get(timeout=timeout)
            except queue.Empty:
                cmd = "on" if next_rearm is not None else "status"  # re-arm, or the idle check
            if cmd is None:
                break
            done = None
            if isinstance(cmd, tuple):
                cmd, done = cmd
            try:
                self._do(cmd)
                self.state, self.message = "ok", ""
            except OSError as e:
                self._close_fd()
                self.board = None
                self.state, self.message = "error", f"magnet: {e}"
            if done is not None:
                done.set()
            if cmd in ("on", "off"):
                next_rearm = time.monotonic() + self.rearm_s if (cmd == "on" and self.want == "on") else None
        self._close_fd()

    def status(self):
        return {"want": self.want, "board": self.board, "state": self.state, "message": self.message}


def _json(text):
    try:
        v = json.loads(text)
    except ValueError:
        return None
    return v if isinstance(v, dict) else None


# Visual odometry paused while the head turns over still wheels (run_node's vo_tick). A turning
# head is a moving camera on a still body: odometry sees the whole view swing and, with the head
# TF a servo's lag behind, reads part of the swing as the body's. The robot's pose on the map
# wandered with every head sweep of a pick or a survey, and odometry lost track 12 times in one
# survey (Jetson 2026-11-29). Paused, odom -> wheel_odom holds and the wheels keep base_link; on
# resume odometry tracks the new view or resets to its last pose, both right for a still base.
VO_TICK_HZ = 20.0
VO_SETTLE_S = 0.6        # held this long after the head's last change: the servo settles, the TF catches up
VO_HEAD_STEP_DEG = 0.3   # a smaller change is read jitter, not a turn


def vo_should_pause(now: float, head_moved_at: float, wheels_raw) -> bool:
    """Pause visual odometry: the head changed within VO_SETTLE_S and the wheels are still.
    wheels_raw is base_driver's last sent speeds (None: no base_status yet, so taken as still);
    while the wheels drive, odometry must run, whatever the head does."""
    if wheels_raw and any(wheels_raw):
        return False
    return now - head_moved_at < VO_SETTLE_S


# A package task's pick backs the robot out to where the pick began before answering (request
# "return_to_start": true). The line-up drives the base up against the box's table (+28 cm and
# 43 deg in one run), and Nav2 starting the next leg from there was stopped by the collision
# monitor and spun into the table for two minutes (Jetson 2026-11-30). Where the pick began is
# where Nav2 parked it, so it was clear. The sim's pick backs out the same way (pick_planner).
RETREAT_MPS, RETREAT_DPS = 0.08, 20.0
RETREAT_MIN_M, RETREAT_MIN_DEG = 0.03, 5.0
RETREAT_MAX_M = 0.9          # farther than the line-up can have gone: odometry jumped, don't drive it
# ...and then straight back this much more before Nav2 takes over (2026-12-07, seh3040): Nav2 parks
# at a pick-up nose-in, the table ~0.2 m off the bumper, and the real base needs ~0.3 m round its
# centre to turn in place. Backed out exactly to that pose, the rotation shim and the spin recovery
# both said "collision ahead" and the leg to the drop-off failed (error 104) with the box aboard.
# It came in that way, so behind is where it has just been.
RETREAT_CLEAR_M = 0.20
# The startup basket look waits this long after the node starts: the RealSense is still
# coming up (configs/arm_board.yaml basket_check_delay_s; basket_check_at_start: false skips it)
BASKET_CHECK_DELAY_S = 15.0


# A package task's place: Nav2 can stop up to ~0.55 m short of the drop-off waypoint (the
# planner's 0.3 m tolerance onto a goal inside the table's inflation, plus the 0.25 m goal
# checker), and B's unload then found no table in reach: 0.51 m short and 33 deg off on
# 2026-12-07. The rest is driven by commanded moves, slowly, onto the waypoint's own pose.
APPROACH_MPS, APPROACH_DPS = 0.08, 20.0
APPROACH_MIN_M, APPROACH_MIN_DEG = 0.05, 5.0
APPROACH_MAX_M = 0.7         # farther than Nav2 can have stopped short: a pose jump, don't drive it
# With the waypoint's table spot (its "place"): the base parks so that spot is this far out from
# the arm's pan axis, straight out to the arm's side (-90 deg, the arm is on the right): the
# middle of the side place's 13-37 cm band on table B (pick_core, 2026-12-07). Without one, the
# approach never backs away: Nav2 had stopped 24 cm PAST a waypoint, nearer the table, and
# driving back onto the waypoint took the table out of reach (2026-12-07).
PLACE_REACH_M = 0.24
ARM_XY_M, PAN_AXIS_X_M = (0.005, -0.146), 0.0388   # configs/arm_board.yaml arm_xy_m, head_cam


def approach_goal(goal, now):
    """The final approach's target pose (x, y, yaw rad or None) and whether it is from the table
    spot. With goal["place"]: the waypoint's yaw (else the robot's own), the base where the spot
    lands PLACE_REACH_M out to the arm's side; else the waypoint itself."""
    yaw = goal.get("yaw")
    yaw = float(yaw) if isinstance(yaw, (int, float)) else None
    pl = goal.get("place")
    if isinstance(pl, dict) and all(isinstance(pl.get(k), (int, float)) for k in ("x", "y")):
        th = now[2] if yaw is None else yaw
        ex, ey = ARM_XY_M[0] + PAN_AXIS_X_M, ARM_XY_M[1] - PLACE_REACH_M   # the spot in base_link
        c, s = math.cos(th), math.sin(th)
        return (pl["x"] - (c * ex - s * ey), pl["y"] - (s * ex + c * ey), th), True
    return (float(goal["x"]), float(goal["y"]), yaw), False


def approach_move(goal, now):
    """From pose `now` onto `goal` (x, y, yaw rad or None, map frame): (turn degrees ccw first,
    then dx forward, dy left in metres in the frame the turn leaves), or None if too small to
    bother. Turned where it stands, away from the table, then a straight line in: turned at the
    end the corners swing into the table it was driven up to. yaw None keeps the heading."""
    gyaw = now[2] if goal[2] is None else goal[2]
    turn = math.degrees(math.atan2(math.sin(gyaw - now[2]), math.cos(gyaw - now[2])))
    ex, ey = goal[0] - now[0], goal[1] - now[1]
    c, s = math.cos(gyaw), math.sin(gyaw)
    dx, dy = c * ex + s * ey, -s * ex + c * ey
    if math.hypot(dx, dy) < APPROACH_MIN_M and abs(turn) < APPROACH_MIN_DEG:
        return None
    return (turn if abs(turn) >= APPROACH_MIN_DEG else 0.0, dx, dy)


class MoveLog:
    """Wraps pick_core's Base and composes the moves it was told to make into a pose
    (x, y, yaw rad) from where the pick began: what back_out undoes. Not odometry: the visual
    odometry restarts its tracker on every head turn, and on 2026-12-07 it had drifted 70 cm over
    one pick, so the back-out drove "-71 cm forward, +39 cm left" (the line-ups had moved the
    base ~25 cm) and parked the robot where Nav2 couldn't leave. A move that stops short is still
    counted in full: over-backing by a few cm is harmless, and the cap still holds."""

    def __init__(self, base):
        self.base, self.pose = base, (0.0, 0.0, 0.0)

    def __getattr__(self, name):
        return getattr(self.base, name)

    def move_xy(self, dx, dy, *a, **kw):
        ok = self.base.move_xy(dx, dy, *a, **kw)
        x, y, th = self.pose
        self.pose = (x + math.cos(th) * dx - math.sin(th) * dy, y + math.sin(th) * dx + math.cos(th) * dy, th)
        return ok

    def turn(self, deg, *a, **kw):
        ok = self.base.turn(deg, *a, **kw)
        x, y, th = self.pose
        self.pose = (x, y, th + math.radians(deg))
        return ok


def retreat_move(start, now):
    """The move back from pose `now` to pose `start` (x, y, yaw rad, odometry frame):
    (dx forward, dy left in metres in the robot's CURRENT frame, then turn degrees ccw), or None
    if it's too small to bother. Strafe first, holding the heading, then turn: the reverse of the
    line-up's turn-then-strafe."""
    ex, ey = start[0] - now[0], start[1] - now[1]
    c, s = math.cos(now[2]), math.sin(now[2])
    dx, dy = c * ex + s * ey, -s * ex + c * ey
    turn = math.degrees(math.atan2(math.sin(start[2] - now[2]), math.cos(start[2] - now[2])))
    if math.hypot(dx, dy) < RETREAT_MIN_M and abs(turn) < RETREAT_MIN_DEG:
        return None
    return dx, dy, turn


# Package watch (2026-11-30): while task_manager drives to a pickup it asks for the box's markers
# (/package_watch); seen, it is reported in base_link (/package_seen) so the robot can stop and
# pick from where it is, or re-aim at the box, instead of Nav2's last metre (it turned off its
# path and dithered by the table there). Cheap on purpose: the pick's ArUco detector with no face
# fits (want = empty), a few frames a second, and only while asked.
WATCH_HZ = 3.0
# camera_link (x forward, y left, z up) <- colour optical (x right, y down, z forward), ROS's
# convention; the ~1.5 cm between camera_link and the colour imager is below what this needs
R_LINK_OPT = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))


def marker_in_base(pt_opt, T_base_link):
    """A marker's point in the colour optical frame -> base_link (x, y, z), given the 4x4
    base_link <- camera_link (the live head mount)."""
    p = [sum(R_LINK_OPT[r][c] * pt_opt[c] for c in range(3)) for r in range(3)]
    return tuple(sum(T_base_link[r][c] * p[c] for c in range(3)) + T_base_link[r][3] for r in range(3))


def package_sightings(found: dict, ids, locators: dict) -> list:
    """The detector's {marker id: entry} -> [(box id, marker id, optical point, size_px)] for the
    boxes in `ids`: a box's own (top) marker, or one of its locators (a marker on another face)."""
    out = []
    for mid, e in found.items():
        box = int(mid) if int(mid) in ids else locators.get(int(mid))
        if box is None or box not in ids:
            continue
        pt = e.get("depth_pt") or e.get("pnp_pt")
        if pt is not None:
            out.append((box, int(mid), pt, float(e.get("size_px", 0.0))))
    return out


def task_result(action, result) -> str:
    """A package task's answer on /pick_result ("picked" / "placed" / "failed", the words
    task_manager and the sim's magnet_pick share) from pick_core's result for `action`.
    Auto's "placed" is the box set down in the robot's own basket: for the task that is the
    PICK done. A pick left holding the box on the magnet (no place pose, or the place refused)
    is a failure: it isn't carried across the room on the magnet. Unload's "placed" is on the
    table: the place done."""
    if action == "auto":
        return "picked" if result == "placed" else "failed"
    if action == "unload":
        return "placed" if result == "placed" else "failed"
    return "failed"


def run_node(robot_id: str, cfg: dict, head_tf: str = "static"):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(f"arm_driver_{robot_id}")
    log = node.get_logger()

    class _ToRosLog(logging.Handler):
        """pick_core's logging (the "seated ... magnet pitch" line and the like) into this node's
        log: unconfigured, Python dropped every INFO line, so a failed pick left only "pick:
        starting auto" behind (2026-11-20). Two call sites: rclpy won't change a site's severity."""
        def emit(self, record):
            if record.levelno >= logging.WARNING:
                log.warning(f"pick_core: {record.getMessage()}")
            else:
                log.info(f"pick_core: {record.getMessage()}")
    pick_log = logging.getLogger("pick_core")
    pick_log.addHandler(_ToRosLog())
    pick_log.setLevel(logging.INFO)
    pick_log.propagate = False
    head = Head(cfg)
    arm = Arm(cfg) if cfg.get("arm") else None
    magnet = Magnet(cfg) if cfg.get("magnet") else None
    steady = Clock(clock_type=ClockType.STEADY_TIME)

    def on_head(msg):
        live["moved_at"] = time.monotonic()   # the live head TF reads it fast while it moves
        if mode["mode"] == "nav":
            # turned in nav: mapping pauses now, not at the next 1 s check (apply_mode)
            head.look(dict(zip(msg.name, msg.position)), time.monotonic())
            apply_mode()
            return
        head.command(dict(zip(msg.name, msg.position)), time.monotonic())

    def on_arm(msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(cmd, dict):
            return
        now = time.monotonic()
        if estop["on"]:
            if arm is not None:
                arm.stop()
            if magnet is not None and cmd.get("magnet") == "off":
                magnet.set(False)        # letting go is never blocked
            elif cmd.get("jog") or cmd.get("magnet") == "on":
                arm_msg["note"] = "e-stop is latched: release it to move the arm"
            return
        if pick["thread"] is not None:
            # handeye's page: any key aborts a pick. A pad touch or the stop button does here.
            if (isinstance(cmd.get("jog"), dict) and any(cmd["jog"].values())) or cmd.get("stop"):
                pick["abort"].set()
            return
        if arm is not None and isinstance(cmd.get("jog"), dict):
            arm.command(cmd["jog"], now, cmd.get("level"))
            if head.bus is None and now >= head.next_open:
                head._open(now)          # the arm shares the head's board: open it for both
        if cmd.get("stop") and arm is not None:
            arm.stop()
        if magnet is not None and cmd.get("magnet") in ("on", "off"):
            if cmd["magnet"] == "on" and not (arm and arm.engaged):
                # handeye.py's refusal: a magnet on a free arm would drop whatever it grabs.
                arm_msg["note"] = "magnet on needs the arm held: move it with the pad first"
            else:
                magnet.set(cmd["magnet"] == "on")

    arm_msg = {"note": ""}
    estop = {"on": False}

    def on_estop(msg):
        on = bool(msg.data)
        if on != estop["on"]:
            log.warning(f"e-stop {'LATCHED: pick aborted, arm holding' if on else 'released'}")
        estop["on"] = on
        if on:
            pick["abort"].set()          # pick_core holds where it is; the magnet stays as it is
            if arm is not None:
                arm.stop()

    from std_msgs.msg import Bool
    node.create_subscription(Bool, f"/{robot_id}/estop", on_estop, 10)

    # -- the one-button pick (nodes/pick_ros.py around scripts/pick_core.py) ------------------
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CameraInfo, Image
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pick_pub = node.create_publisher(String, f"/{robot_id}/pick_status", latched)
    vel_pub = node.create_publisher(Twist, f"/{robot_id}/cmd_vel", 10)
    base_state = {"st": None}
    # The visual odometry's base pose, for the pick's line-up moves (pick_ros.CmdVelBase odom):
    # (x, y, yaw, when it arrived), or None while RTAB-Map has lost tracking (it then publishes a
    # zero pose with a 9999 covariance).
    from nav_msgs.msg import Odometry
    odom_state = {"o": None}

    def on_odom(m):
        if m.pose.covariance[0] >= 1.0:
            odom_state["o"] = None
            return
        q, p_ = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        odom_state["o"] = (float(p_.x), float(p_.y), yaw, time.monotonic())
    node.create_subscription(Odometry, f"/{robot_id}/odom", on_odom, 10)
    node.create_subscription(String, f"/{robot_id}/base_status",
                             lambda m: base_state.__setitem__("st", _json(m.data)), 10)
    pick = {"thread": None, "abort": threading.Event(), "subs": [], "done": False, "robot": None, "last": None,
            "args": {}, "held": None}
    # What the robot carries (pick_core's cargo, kept on disk so a restart remembers the basket)
    # and which box the magnet holds: on every pick_status, for the page's robot list and the
    # Unload menu (asked for 2026-11-29).
    cargo_path = REPO / "data" / f"cargo_{robot_id}.json"
    spots_cm = list((cfg.get("pick") or {}).get("place_spots_cm") or [])

    def spot_name(k):
        if k is None or k >= len(spots_cm):
            return None
        if len(spots_cm) == 2:   # the basket's two halves: the one further +y (left) is "left"
            return "left" if spots_cm[k][1] >= spots_cm[1 - k][1] else "right"
        return f"spot {k + 1}"

    def cargo_now():
        if "pick_core" in sys.modules:
            items = sys.modules["pick_core"].cargo()
        else:   # no pick yet in this process: the file as the last one left it
            try:
                items = json.loads(cargo_path.read_text()).get("cargo", [])
            except (OSError, ValueError, AttributeError):
                items = []
        return [{"id": e.get("id"), "spot": e.get("spot"), "where": spot_name(e.get("spot"))} for e in items]

    def held_now():
        if magnet is None or magnet.board != "ON":
            pick["held"] = None if magnet is not None and magnet.board == "OFF" else pick["held"]
            return None
        return pick["held"]

    def pick_status(phase, note="", busy=False, **extra):
        mag = magnet.board if magnet else None
        msg = {"phase": phase, "busy": busy, "mode": "manipulation" if busy else "idle", "marker": 10,
               "note": note, "cmd": "auto", "target": None, "magnet": extra.pop("magnet", mag), **extra,
               "cargo": cargo_now(), "held": held_now()}
        pick["last"] = String(data=json.dumps(msg, default=str))
        pick_pub.publish(pick["last"])

    pick_status("IDLE", "ready" if (arm and magnet) else "no arm or magnet configured")

    def publish_vel(x, y=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(x), float(y), float(w)
        vel_pub.publish(t)

    result_pub = node.create_publisher(String, f"/{robot_id}/pick_result", 10)
    query_pub = node.create_publisher(String, f"/{robot_id}/surface_query", 10)

    def drop_result(task, result, note=""):
        """A drop task's answer to task_manager: JSON by its id (a late one is told apart), where a
        package task's is a bare word (reply_task). Not named task_result: that is the module's
        word mapping, and a closure of the same name shadowed it in reply_task (2026-12-04)."""
        if task:
            result_pub.publish(String(data=json.dumps({"task_id": task.get("task_id"), "result": result,
                                                       "note": note})))

    def lookup_once(target, source, timeout_s=3.0):
        """One TF lookup, then the listener goes: a Python TF listener decodes ALL of /tf, which
        is why this node has none (obstacle_cloud follows the head from /camera_mount instead).
        A drop needs map -> camera_link once, at the table. -> 4x4 or None."""
        import rclpy.time
        import pick_ros
        from tf2_ros import Buffer, TransformListener
        tmp = rclpy.create_node(f"arm_driver_{robot_id}_tf_once")
        buf = Buffer()
        tfl = TransformListener(buf, tmp, spin_thread=True)
        try:
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout_s:
                try:
                    return pick_ros.tf_matrix(buf.lookup_transform(target, source, rclpy.time.Time()))
                except Exception:  # noqa: BLE001 - tf2 raises several types while it fills
                    time.sleep(0.1)
            return None
        finally:
            tfl.unregister() if hasattr(tfl, "unregister") else None
            tmp.destroy_node()

    # The pick's own code, reloaded when its files change on disk: a pick fix used to need the
    # whole session restarted (camera, RTAB-Map, the map lost) because Python keeps the copy it
    # imported at the first pick (2026-12-11). Dependencies first, so pick_core binds the new
    # head_cam. Not feetech (the open bus) or this file. pick_core's process state (cargo,
    # filled spots, where markers were last seen) is carried across.
    RELOAD = ("so101_kin", "box_registry", "head_cam", "surface_spot", "pick_core", "pick_ros")
    KEEP = ("_LAST_SEEN_HEAD", "_FILLED_SPOTS", "_CARGO", "_CARGO_FILE")
    loaded_mtime = {}

    def reload_pick_code():
        import importlib
        mods = [sys.modules[n] for n in RELOAD if n in sys.modules]
        mt = {m.__name__: os.stat(m.__file__).st_mtime for m in mods}
        # ...and the calibration it loads (tool, joint offsets, camera, taught poses): a refit
        # or a re-taught pose also only reached the pick after a restart (2026-12-12).
        cal = REPO / "configs" / "calibration" / "robots"
        mt["calibration"] = max((f.stat().st_mtime for f in cal.glob("*/*.json")), default=0.0)
        if loaded_mtime and mt.get("calibration") != loaded_mtime.get("calibration") and \
                all(mt[n] == loaded_mtime.get(n) for n in mt if n != "calibration"):
            loaded_mtime.update(mt)
            pick["robot"] = None
            log.info("calibration changed on disk: the next pick reloads it")
            return
        if not loaded_mtime:
            loaded_mtime.update(mt)
            return
        if mt == {n: loaded_mtime.get(n) for n in mt}:
            return
        keep = {k: getattr(sys.modules["pick_core"], k) for k in KEEP} if "pick_core" in sys.modules else {}
        try:
            for m in mods:
                importlib.reload(m)
        except Exception as e:  # noqa: BLE001 - a broken edit must not take the driver down
            log.error(f"pick code reload failed, still running the old copy where it loaded: {e}")
            return
        for k, v in keep.items():
            setattr(sys.modules["pick_core"], k, v)
        loaded_mtime.update(mt)
        pick["robot"] = None   # kin/hc/poses rebuilt from the new classes
        log.info("pick code changed on disk: reloaded " + ", ".join(m.__name__ for m in mods))

    def start_pick(action="auto", task=None):
        """action "auto": the one-button pick and place. "rest": handeye's Go to rest (the old
        page's reset button), the same thread and pausing, so a pad touch interrupts it too.
        "drop" (task: arm_task's drop): Unload onto a free spot of the table at a map pin."""
        if pick["thread"] is None:
            reload_pick_code()
        import pick_core
        import pick_ros
        pick_core.cargo_attach(cargo_path)

        def refuse(phase, note, **kw):
            drop_result(task, "failed", note)
            return pick_status(phase, note, **kw)
        if pick["thread"] is not None:
            return refuse("BUSY", "a pick is already running", busy=True)
        if arm is None or magnet is None:
            return refuse("FAILED", "the pick needs the arm and the magnet (configs/arm_board.yaml)")
        now = time.monotonic()
        if head.bus is None:
            head._open(now)
        if head.bus is None:
            return refuse("FAILED", f"arm board not available: {head.message}")
        if pick["robot"] is None:
            try:
                pick["robot"] = pick_core.load_robot()
            except (OSError, RuntimeError, ValueError) as e:
                return refuse("FAILED", f"calibration: {e}")
        kin, hc, poses = pick["robot"]
        io = pick_ros.BusArmIO(head.bus, head.cal, arm.cal)
        pick["io"] = io
        cam = pick_ros.RosCamera(io)
        pick["subs"] = [
            node.create_subscription(Image, f"/{robot_id}/camera/rgb", cam.on_rgb, qos_profile_sensor_data),
            node.create_subscription(Image, f"/{robot_id}/camera/depth", cam.on_depth, qos_profile_sensor_data),
            node.create_subscription(CameraInfo, f"/{robot_id}/camera/camera_info", cam.on_info, qos_profile_sensor_data),
        ]
        seg = None
        if action in ("drop", "unload"):
            # the segmenter's surface masks (nodes/dynamic_segment.py), subscribed only while this
            # runs; the unload asks it too (close_in, its survey: 2026-12-07)
            seg = pick_ros.SurfaceQuery(lambda text: query_pub.publish(String(data=text)))
            pick["subs"] += [
                node.create_subscription(String, f"/{robot_id}/surface_query/result", seg.on_result, 10),
                node.create_subscription(Image, f"/{robot_id}/camera/surface_seg", seg.on_mask, 10),
            ]
        pick["task"] = task
        abort = pick["abort"]
        base = MoveLog(pick_ros.CmdVelBase(publish_vel, lambda: base_state["st"], abort, odom=lambda: odom_state["o"]))

        said = {"text": "", "boxes": None, "marker": None}

        def report(phase, text, **extra):
            if text:
                said["text"] = text
                log.info(f"pick {phase}: {text}")
            busy = phase in pick_core.PickCore.MOVING_FLAGS or phase in ("HELD", "LOCKED", "PLANNED", "HOVERING", "HOLDING")
            # the packages it has seen and their states, and which marker it is on: the page
            # lists them (operator.js syncPickLine); kept for the final status after the run
            said.update({k: extra[k] for k in ("boxes", "marker") if k in extra})
            if extra.get("state") == "holding" or core_ref and core_ref[0].st["state"] == "holding":
                pick["held"] = core_ref[0].marker_id if core_ref else extra.get("marker")
            pick_status(phase, text, busy=True if pick["thread"] else busy,
                        **{k: v for k, v in extra.items() if k in ("state", "magnet", "boxes", "marker")})

        # configs/arm_board.yaml `pick:` overrides handeye's defaults (PickConfig's fields only),
        # read fresh for every pick: a tuning change there used to need the session restarted
        # (2026-12-11). The startup copy if the file no longer parses.
        fields = {f.name for f in dataclasses.fields(pick_core.PickConfig)}
        pick_yaml = cfg.get("pick") or {}
        try:
            with open(cfg.get("_path", "")) as f_:
                pick_yaml = (yaml.safe_load(f_) or {}).get("pick") or {}
        except (OSError, yaml.YAMLError) as e:
            log.warning(f"arm_board.yaml not re-read ({e}): the pick settings from startup")
        over = {k: v for k, v in pick_yaml.items() if k in fields}
        core_ref = []
        core = pick_core.PickCore(io, cam, pick_ros.MagnetIO(magnet), base, kin, hc, poses,
                                  cfg=pick_core.PickConfig(**over), abort=abort, report=report, seg=seg)
        core_ref.append(core)
        args = dict(pick["args"])

        def back_out(start_pose, most=RETREAT_MAX_M):
            """After a task's pick: drive back to where the pick began (retreat_move). The box is
            already in the basket, so a back-out that can't run is logged, not a failed pick."""
            mv = retreat_move(start_pose, base.pose) or (0.0, 0.0, 0.0)   # commanded moves (MoveLog)
            dx, dy, turn = mv
            if math.hypot(dx, dy) > most:
                return log.warning(f"back-out skipped: {math.hypot(dx, dy):.2f} m is more than the line-up "
                                   "can have moved (odometry jumped?)")
            if dx or dy or turn:
                report("MOVING", f"BACKING OUT to where the pick began: base {dx * 100:+.0f} cm forward, "
                                 f"{dy * 100:+.0f} cm left, then turning {turn:+.0f} deg")
                if not base.move_xy(dx, dy, RETREAT_MPS) or not base.turn(turn, RETREAT_DPS):
                    return log.warning("back-out stopped short (aborted, or the base didn't drive)")
            report("MOVING", f"BACKING OUT {RETREAT_CLEAR_M * 100:.0f} cm more, so Nav2 has room to turn")
            if not base.move_xy(-RETREAT_CLEAR_M, 0.0, RETREAT_MPS):
                log.warning("the clearance back-off stopped short (aborted, or the base didn't drive)")

        def final_approach(goal):
            """A package task's place: the last of the way onto the drop-off waypoint that Nav2
            left (approach_move). Logged and skipped when it can't run: the unload still looks."""
            T = lookup_once("map", f"{robot_id}/base_link")
            if T is None or not all(isinstance(goal.get(k), (int, float)) for k in ("x", "y")):
                return log.warning("final approach skipped: no map -> base_link (not localized?)")
            now = (float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0]))
            target, by_spot = approach_goal(goal, now)
            mv = approach_move(target, now)
            if mv is None:
                return log.info("final approach: already there")
            turn, dx, dy = mv
            if not by_spot and dx < 0:
                log.info(f"final approach: not backing {-dx * 100:.0f} cm away from the table (no table "
                         "spot on the waypoint): only the turn and the sideways part")
                dx = 0.0
            if math.hypot(dx, dy) > APPROACH_MAX_M:
                return log.warning(f"final approach skipped: {math.hypot(dx, dy):.2f} m is more than Nav2 "
                                   "can have stopped short (the pose jumped?)")
            report("MOVING", f"FINAL APPROACH {'beside the table spot' if by_spot else 'onto the drop-off'}: turning {turn:+.0f} deg, then "
                             f"{dx * 100:+.0f} cm forward, {dy * 100:+.0f} cm left")
            if not base.turn(turn, APPROACH_DPS) or not base.move_xy(dx, dy, APPROACH_MPS):
                log.warning("final approach stopped short (aborted, or the base didn't drive)")

        def run():
            result, note = "failed", ""
            try:
                if action == "rest":
                    # Rest releases first, then folds: whatever the magnet holds drops where the
                    # hand is (chosen 2026-11-16 over handeye's refusal). A fresh core hasn't asked
                    # the board yet, hence the poll; and the fold waits for the board to CONFIRM
                    # off, so a magnet that didn't let go is never carried into the folded pose.
                    core.mag.poll()
                    if core.mag.on:
                        if core.mag.set(False) is not False:
                            core.say("magnet did not confirm OFF: not folding with it maybe still holding", 1e9)
                            raise_result = "failed"
                        else:
                            time.sleep(REST_RELEASE_S)   # let the package fall clear first
                            raise_result = None
                    else:
                        raise_result = None
                    result = raise_result or ("rest" if core.go_rest() else ("aborted" if abort.is_set() else "failed"))
                elif action == "basket_check":
                    # the stack's startup look into the basket: the head only, the arm left
                    # where it is; the cargo record follows what it sees (pick_core.basket_survey)
                    io.hold(pick_core.HEAD)
                    core.head_goal = core.head_now()
                    result = "checked" if core.basket_survey() else "failed"
                elif action == "unload":
                    # {"all": true}: every box in the cargo; {"id": N}: that box; neither: any box
                    if isinstance(args.get("approach"), dict):
                        final_approach(args["approach"])
                    core.start()
                    if args.get("all"):
                        result = core.unload_all()
                    else:
                        result = core.unload(None if args.get("id") is None else int(args["id"]))
                elif action in ("sample_look", "sample_touch"):
                    # hand-eye touch samples without handeye's page (it needs the console down,
                    # and the arm let go): LOOK with the arm clear, TOUCH with the magnet flat on
                    # the circle; nothing moves (2026-11-28)
                    core.hold(True)
                    if action == "sample_look":
                        msg, pick["look"] = core.sample_look()
                        result = "saved" if pick["look"] else "failed"
                    elif not pick.get("look"):
                        msg, result = "no look to finish: sample_look first", "failed"
                    else:
                        msg = core.sample_touch(pick["look"], pick_core.CALIBRATION_DIR / "robots" / "sortbots_head"
                                                / "handeye_samples.json")
                        result = "saved" if msg.startswith("sample") else "failed"
                        pick["look"] = None if result == "saved" else pick["look"]
                    core.say(msg, 1e9)
                elif action == "finish":
                    # the arm was driven onto the package by hand: the head stays where it is
                    # (core.start() would turn it), the pick takes it from the arm's pose
                    core.head_goal = core.head_now()
                    result = core.pick_from_here()
                elif action == "drop":
                    pick.pop("chain_start", None)    # a drop ends a run of stayed picks
                    core.start()
                    # the pin in the arm's frame: map -> camera_link once, at the table, then the
                    # head model (the live head TF is made from it too)
                    hp = core.head_now()
                    T = lookup_once("map", f"{robot_id}/camera_link")
                    if T is None:
                        note = "no map -> camera_link transform: is the robot localized?"
                    else:
                        T_ma = pick_ros.arm_in_map(T, hc, hp["head_pan"], hp["head_tilt"])
                        look = pick_ros.pin_in_arm(T_ma, (task["x"], task["y"]), core.look_point()[2])
                        log.info(f"drop {task.get('task_id')}: pin ({task['x']:.2f}, {task['y']:.2f}) in the map "
                                 f"is {[round(float(v), 3) for v in look]} m in the arm's frame")
                        result = core.unload(look=look, want=look[:2], cls=task.get("cls"))
                else:
                    # A pick that follows one that stayed at the table ("stay": true) starts where
                    # that one left the base, and its back-out goes to where THAT one began, where
                    # Nav2 parked: two boxes side by side are one line-up, a slide over and one
                    # back-out, not a back-out and a second approach between them (2026-12-14).
                    chained = pick.pop("chain_start", None)
                    if chained is None:
                        base.pose = start_pose = (0.0, 0.0, 0.0)   # where Nav2 parked it (MoveLog, retreat_move)
                    else:
                        start_pose = chained
                    core.start()
                    # backing out after: the place's base back-off isn't driven forward again first
                    core.backs_out = bool(args.get("return_to_start") and not args.get("stay"))
                    # {"id": N}: that box only (a package task); none: every package in view
                    mid = args.get("id")
                    result = core.auto_pick(marker_id=None if mid is None else int(mid),
                                            place=action != "pick_hold")
                    if result == "placed" and args.get("stay") and not abort.is_set():
                        pick["chain_start"] = start_pose      # the next pick backs out for both
                    elif result == "placed" and args.get("return_to_start") and not abort.is_set():
                        back_out(start_pose, RETREAT_MAX_M * (2 if chained is not None else 1))
                    if action == "pick_hold" and result == "picked":
                        core.say("holding it: drive the arm to the place spot with the pad, then Save place", 1e9)
            except Exception as e:   # the thread must always end in a status, never silently
                note = f"{type(e).__name__}: {e}"
                log.error(f"pick crashed: {note}")
            # The pick's own last words say WHY ("magnet is ON: release before going to rest");
            # a bare "failed" in their place told the operator nothing (2026-11-16).
            drop_result(task, result, note or said["text"] or result)
            pick["held"] = core.marker_id if core.st["state"] == "holding" else None
            pick["result"] = result
            pick_status(result.upper(), note or said["text"] or result, busy=False, result=result,
                        **({"boxes": said["boxes"]} if said["boxes"] else {}),
                        **({"marker": said["marker"]} if said["marker"] is not None else {}))
            pick["done"] = True

        pick["done"] = False
        abort.clear()
        pick["thread"] = threading.Thread(target=run, daemon=True)
        log.info(f"pick: starting {action}")
        pick_status("STARTING", {"rest": "going to rest", "basket_check": "looking in the basket", "unload": "unloading onto the table",
                                 "finish": "taking the package from here",
                                 "drop": "setting the package down on the table"}.get(action, "pick and place"),
                    busy=True)
        pick["thread"].start()

    # -- nav / manipulation mode --------------------------------------------------------------
    from std_srvs.srv import Empty
    pause_cli = node.create_client(Empty, f"/{robot_id}/rtabmap/pause")
    resume_cli = node.create_client(Empty, f"/{robot_id}/rtabmap/resume")
    mode_pub = node.create_publisher(String, f"/{robot_id}/robot_mode", latched)
    mode = {"mode": "nav", "mapping": "unknown", "applied": None, "note": ""}

    def publish_mode():
        mode_pub.publish(String(data=json.dumps({k: mode[k] for k in ("mode", "mapping", "note")})))

    HEAD_NOTE = "head turned: mapping paused until it's back at the nav pose (C)"

    def apply_mode():
        """Make RTAB-Map match the mode, and the head in nav. Re-run at the state rate, so a
        mapping node that restarted, or wasn't up yet when the mode was set, ends up paused or
        running as it should, and mapping resumes as soon as a turned head is back."""
        # with the live head TF a turned head maps correctly: no pause for it
        head_off = mode["mode"] == "nav" and not live["on"] and head.off_nav()
        if mode["note"] in ("", HEAD_NOTE) and mode["note"] != (HEAD_NOTE if head_off else ""):
            mode["note"] = HEAD_NOTE if head_off else ""
            publish_mode()
        want = "paused" if mode["mode"] == "manip" or head_off else "running"
        if mode["applied"] == want:
            return
        cli = pause_cli if want == "paused" else resume_cli
        if not cli.service_is_ready():
            if mode["mapping"] != "unavailable":
                mode["mapping"] = "unavailable"
                publish_mode()
            return
        mode["applied"] = want   # one call in flight at a time; a failure clears it to retry

        def done(fut):
            if fut.exception() is None:
                mode["mapping"] = want
                log.info(f"mapping {want} ({mode['mode']} mode)")
            else:
                mode["applied"] = None
            publish_mode()
        cli.call_async(Empty.Request()).add_done_callback(done)

    def set_mode(m):
        if m not in ("nav", "manip"):
            return
        if m == "nav" and pick["thread"] is not None:
            mode["note"] = "a pick is running: nav mode once it's done (or touch the arm pad to stop it)"
            return publish_mode()
        mode["note"] = ""
        if m == "nav":
            head.looking = False       # nav takes the head back to its pose; mapping waits for it
        if m != mode["mode"]:
            mode["mode"], mode["applied"] = m, None
            log.info(f"{m} mode")
        apply_mode()
        publish_mode()

    node.create_subscription(String, f"/{robot_id}/robot_mode_cmd",
                             lambda msg: set_mode((_json(msg.data) or {}).get("mode")), 10)
    publish_mode()

    # task_manager's half of a package task (task_manager.py, the real robot): a request that
    # carries a task_id is answered on /pick_result once the pick's thread has ended, so the
    # nav mode task_manager asks for next isn't refused as "a pick is running". (result_pub: the
    # one /pick_result publisher, made above with the drop task's.)

    def reply_task(cmd, result):
        if cmd.get("task_id") is not None:
            out = task_result(cmd.get("cmd"), result)
            log.info(f"task {cmd['task_id']}: {cmd.get('cmd')} -> {result} -> pick_result {out}")
            result_pub.publish(String(data=out))

    def on_pick_request(msg):
        cmd = _json(msg.data) or {}
        if cmd.get("cmd") in ("auto", "rest", "pick_hold", "unload", "finish") and estop["on"]:
            reply_task(cmd, "failed")
            return pick_status("FAILED", "e-stop is latched: release it first")
        if cmd.get("cmd") in ("auto", "rest", "pick_hold", "unload", "finish", "sample_look", "sample_touch"):
            set_mode("manip")
            if pick["thread"] is None:
                pick["args"] = cmd
            start_pick(cmd["cmd"])
            if pick["thread"] is None or pick["args"] is not cmd:
                reply_task(cmd, "failed")      # refused (busy, no arm, calibration): say so now
        elif cmd.get("cmd") == "cargo_clear":
            # the basket was emptied (or filled) by hand: forget what the robot thinks it carries
            import pick_core
            pick_core.cargo_attach(cargo_path)
            pick_core.cargo_clear()
            pick_status("IDLE", "forgot what's in the basket: the next pick feels both halves again")
        elif cmd.get("cmd") == "basket_check":
            check_basket()
        elif cmd.get("cmd") == "save_place":
            save_pose("pick_place_pose.json", "place")
        elif cmd.get("cmd") == "save_table":
            save_pose("pick_table_pose.json", "table")
        elif cmd.get("cmd") in ("cancel", "stop", "abort"):
            pick["abort"].set()

    def save_pose(name, what):
        """Where the arm is now becomes the place pose (handeye's pick_place_pose.json) or
        Unload's table pose (pick_table_pose.json), in the repo's calibration copy that
        load_robot reads (commit it to keep it). The next pick loads it fresh."""
        import pick_core
        import pick_ros
        if pick["thread"] is not None:
            return pick_status("BUSY", f"a pick is running: save the {what} pose once it's done", busy=True)
        if arm is None:
            return pick_status("FAILED", "no arm configured")
        now = time.monotonic()
        if head.bus is None:
            head._open(now)
        if head.bus is None:
            return pick_status("FAILED", f"arm board not available: {head.message}")
        try:
            deg = pick_ros.BusArmIO(head.bus, head.cal, arm.cal).read()
        except (OSError, ft.BusError) as e:
            return pick_status("FAILED", f"could not read the arm: {e}")
        path = pick_core.CALIBRATION_DIR / "robots" / "sortbots_head" / name
        rec = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "arm_deg": [round(deg[j], 4) for j in pick_ros.ARM]}
        try:
            path.write_text(json.dumps(rec, indent=1))
        except OSError as e:
            return pick_status("FAILED", f"could not save the {what} pose: {e}")
        pick["robot"] = None          # the next pick reloads the poses
        log.info(f"{what} pose saved: {rec['arm_deg']}")
        pick_status("SAVED", f"{what} pose saved: release the magnet, then Rest", busy=False)

    node.create_subscription(String, f"/{robot_id}/pick_request", on_pick_request, 10)

    def check_basket():
        """Look in the basket and log what's there (pick_core.basket_survey). Mapping pauses
        for it unless the head TF is live: a static mount would put the turned head's frames
        where the nav pose looks. apply_mode resumes it once the look is done."""
        if pick["thread"] is not None or estop["on"]:
            return False
        if not live["on"] and pause_cli.service_is_ready():
            mode["applied"] = "paused"
            pause_cli.call_async(Empty.Request())
        pick["args"] = {"cmd": "basket_check"}
        start_pick("basket_check")
        return pick["thread"] is not None

    # On stack start, once: what does the robot carry? The record (data/cargo_<id>.json) is
    # from the last run, and a basket emptied or filled by hand in between sent a task after
    # a box that was on the table (2026-12-07). The camera comes up after this node, hence
    # the wait; basket_survey waits for a frame on top of that.
    startup = {"at": time.monotonic() + float(cfg.get("basket_check_delay_s", BASKET_CHECK_DELAY_S)),
               "done": not cfg.get("basket_check_at_start", True) or arm is None or magnet is None}

    def startup_check():
        if startup["done"] or time.monotonic() < startup["at"]:
            return
        if pick["thread"] is not None or head.bus is None:
            startup["at"] = time.monotonic() + 5.0   # busy, or the board isn't open yet: soon
            return
        startup["done"] = True
        log.info("startup: looking in the basket")
        check_basket()

    def on_arm_task(msg):
        cmd = _json(msg.data) or {}
        if cmd.get("cmd") == "drop":
            if not all(isinstance(cmd.get(k), (int, float)) for k in ("x", "y")):
                return drop_result(cmd, "failed", "a drop needs x, y (the map pin)")
            if estop["on"]:
                drop_result(cmd, "failed", "e-stop is latched")
                return pick_status("FAILED", "e-stop is latched: release it first")
            set_mode("manip")
            if pick["thread"] is None:
                # its own args, no task_id: pick_finished's reply_task answers pick["args"], and
                # the last pick_request's would get a second, stale answer (2026-12-04). The drop
                # answers by drop_result instead.
                pick["args"] = {"cmd": "drop"}
            start_pick("drop", task=cmd)
        elif cmd.get("cmd") == "cancel":
            running = pick.get("task") if pick["thread"] is not None else None
            if running and running.get("task_id") == cmd.get("task_id"):
                pick["abort"].set()
    node.create_subscription(String, f"/{robot_id}/arm_task", on_arm_task, 10)

    def pick_finished():
        """Back from a pick: drop the camera, and let the pads continue from where the arm and
        head ARE (the pick moved them), so the next pad touch never snaps them back."""
        for sub in pick["subs"]:
            node.destroy_subscription(sub)
        pick["subs"], pick["thread"] = [], None
        reply_task(pick["args"], pick.pop("result", "failed"))
        if head.bus is not None:
            try:
                pos = head._read(head.bus)
                head.pos, head.goal, head.target = pos, dict(pos), dict(pos)
                if arm is not None:
                    q = arm._read_q(head.bus)
                    arm.q, arm.target, arm.engaged = arm._clip(q), arm.kin.pose(arm._clip(q)), True
                    arm.state = "holding"
            except (OSError, ft.BusError):
                pass
    node.create_subscription(JointState, f"/{robot_id}/head_cmd", on_head, 10)
    node.create_subscription(String, f"/{robot_id}/arm_cmd", on_arm, 10)
    head_pub = node.create_publisher(String, f"/{robot_id}/head_state", 10)
    arm_pub = node.create_publisher(String, f"/{robot_id}/arm_state", 10)
    trace_pub = node.create_publisher(String, f"/{robot_id}/pick_trace", 10)

    # -- live head TF ---------------------------------------------------------------------------
    # base_link -> camera_link from the head's angles, so mapping keeps the walls where they are
    # while the head turns. The launch starts no static mount when this is live, so it is ALWAYS
    # published: the nav pose's mount when the head's angle is unknown or the model won't load.
    live = {"on": head_tf == "live", "mount": None, "hc": None, "read_at": -1e9,
            "moved_at": -1e9, "last_deg": None, "T": None, "T_for": None}
    if live["on"]:
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import TransformBroadcaster
        import head_cam
        with open(REPO / "configs" / "sensors" / "d435_real.yaml") as f:
            m = yaml.safe_load(f)["mount"]
        live["mount"] = rpy_matrix(m["xyz"], m["rpy"])
        cam_json = REPO / "configs" / "calibration" / "robots" / "sortbots_head" / "sortbots_head_camera.json"
        try:
            live["hc"] = head_cam.HeadCam.load(cam_json)
        except (OSError, ValueError, KeyError) as e:
            log.warning(f"head_tf live without the head model ({e}): publishing the fixed nav-pose mount")
        tf_bc = TransformBroadcaster(node)
        # The same transform as a plain topic, re-sent when it changes and at 2 Hz: obstacle_cloud
        # follows the head from this instead of a Python TF listener decoding all of /tf.
        mount_pub = node.create_publisher(TransformStamped, f"/{robot_id}/camera_mount", 10)
        live["mount_sent"] = -1e9

        def head_deg_now():
            """Where the head is, in bus degrees: the pick's own reads and goals while it owns the
            board, else the driver's (20 Hz while holding it), else unknown."""
            io = pick.get("io")
            if pick["thread"] is not None and io is not None:
                src = {**io.last, **io.goal}
                if "head_pan" in src and "head_tilt" in src:
                    return {"head_pan": src["head_pan"], "head_tilt": src["head_tilt"]}
            if head.pos and time.monotonic() - head.pos_at <= POSE_STALE_S:
                return head.pos
            return None

        def publish_head_tf():
            cur = head_deg_now()
            key = None if cur is None else (round(float(cur["head_pan"]), 2), round(float(cur["head_tilt"]), 2))
            changed = key != live["T_for"] or live["T"] is None
            if changed:                # the matrix work only when the head's angle moved
                live["T"] = live["mount"] if live["hc"] is None or cur is None else \
                    live_mount(live["mount"], live["hc"], head.nav_deg(), cur)
                live["T_for"] = key
            T = live["T"]
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = f"{robot_id}/base_link", f"{robot_id}/camera_link"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
                (float(v) for v in T[:3, 3])
            q = matrix_quat(T[:3, :3])
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            tf_bc.sendTransform(t)
            now = time.monotonic()
            if changed or now - live["mount_sent"] >= 0.5:
                mount_pub.publish(t)
                live["mount_sent"] = now
        node.create_timer(1.0 / HEAD_TF_HZ, publish_head_tf, clock=steady)
        log.info(f"head_tf live: base_link -> camera_link from the head at {HEAD_TF_HZ:.0f} Hz"
                 f"{'' if live['hc'] else ' (no head model: fixed mount)'}")

        # Visual odometry held still while the head turns and the wheels don't (vo_should_pause).
        from std_srvs.srv import Empty as _Empty
        vo_cli = {"pause": node.create_client(_Empty, f"/{robot_id}/rgbd_odometry/pause_odom"),
                  "resume": node.create_client(_Empty, f"/{robot_id}/rgbd_odometry/resume_odom")}
        vo = {"paused": False, "moved_at": -1e9, "last": None}

        def vo_tick():
            now = time.monotonic()
            cur = head_deg_now()
            if cur is not None:
                c = (float(cur["head_pan"]), float(cur["head_tilt"]))
                if vo["last"] is None:
                    vo["last"] = c
                elif max(abs(c[0] - vo["last"][0]), abs(c[1] - vo["last"][1])) > VO_HEAD_STEP_DEG:
                    vo["moved_at"], vo["last"] = now, c
            want = vo_should_pause(now, vo["moved_at"], (base_state["st"] or {}).get("wheels_raw"))
            if want != vo["paused"]:
                cli = vo_cli["pause" if want else "resume"]
                if not cli.service_is_ready():
                    return
                cli.call_async(_Empty.Request())
                vo["paused"] = want
                log.info("visual odometry " + ("paused: the head is turning, the wheels are still"
                                               if want else "resumed"))
        node.create_timer(1.0 / VO_TICK_HZ, vo_tick, clock=steady)
    # -- package watch while driving to a pickup (task_manager; WATCH_HZ's comment) ----------------
    import types as _types
    watch = {"ids": None, "subs": [], "cam": None, "det": None, "seq": -1, "until": 0.0}
    seen_pub = node.create_publisher(String, f"/{robot_id}/package_seen", 10)
    with open(REPO / "configs" / "sensors" / "d435_real.yaml") as f:
        _m = yaml.safe_load(f)["mount"]
    fixed_mount = rpy_matrix(_m["xyz"], _m["rpy"])

    def watch_stop():
        for sub in watch["subs"]:
            node.destroy_subscription(sub)
        watch.update(ids=None, subs=[], cam=None)

    def on_watch(msg):
        cmd = _json(msg.data) or {}
        if not cmd.get("on"):
            if watch["ids"] is not None:
                log.info("package watch off")
            return watch_stop()
        try:
            ids = {int(i) for i in cmd.get("ids") or []}
        except (TypeError, ValueError):
            return
        if not ids:
            return
        import pick_ros
        if watch["det"] is None:
            import pick_core
            watch["det"] = pick_core.MarkerDetector()
            watch["det"].want = set()     # sightings only: no face fits
        if watch["cam"] is None:
            cam = pick_ros.RosCamera(_types.SimpleNamespace(last={}))
            watch["subs"] = [
                node.create_subscription(Image, f"/{robot_id}/camera/rgb", cam.on_rgb, qos_profile_sensor_data),
                node.create_subscription(Image, f"/{robot_id}/camera/depth", cam.on_depth, qos_profile_sensor_data),
                node.create_subscription(CameraInfo, f"/{robot_id}/camera/camera_info", cam.on_info, qos_profile_sensor_data),
            ]
            watch["cam"] = cam
        watch["ids"], watch["until"] = ids, time.monotonic() + float(cmd.get("timeout_s", 600.0))
        log.info(f"package watch on: boxes {sorted(ids)}")

    def watch_tick():
        if watch["ids"] is None or pick["thread"] is not None:
            return                       # a pick has its own camera and detector
        if time.monotonic() > watch["until"]:
            log.info("package watch timed out")
            return watch_stop()
        fr = watch["cam"].latest()
        if fr is None or fr["stamp"] == watch["seq"]:
            return
        watch["seq"] = fr["stamp"]
        import head_cam
        try:
            found, _, _ = watch["det"].markers(fr["color"], fr["depth"], fr["K"])
        except Exception as e:  # noqa: BLE001 - a bad frame must not kill the node
            return log.warning(f"package watch: {e}", throttle_duration_sec=10.0)
        T = live.get("T") if live.get("on") and live.get("T") is not None else fixed_mount
        for box, mid, pt, size in package_sightings(found, watch["ids"], head_cam.PACKAGE_LOCATORS):
            x, y, z = marker_in_base(pt, T)
            seen_pub.publish(String(data=json.dumps({
                "id": box, "marker": mid, "x": round(x, 3), "y": round(y, 3), "z": round(z, 3),
                "dist": round(math.hypot(x, y), 3), "size_px": round(size, 1)})))

    node.create_subscription(String, f"/{robot_id}/package_watch", on_watch, 10)
    node.create_timer(1.0 / WATCH_HZ, watch_tick, clock=steady)

    last = {"t": time.monotonic(), "head": None, "arm": None}

    def logged(key, what, state, message):
        if state != last[key]:
            text = f"{what} {state}{': ' + message if message else ''}"
            # Two call sites, not one with a chosen severity: rclpy raises "Logger severity
            # cannot be changed between calls" for that, which killed this node (2026-11-16).
            if state in ("busy", "error"):
                log.warning(text)
            else:
                log.info(text)
            last[key] = state

    def on_tick():
        now = time.monotonic()
        dt = min(0.1, now - last["t"])
        last["t"] = now
        if pick["thread"] is not None:
            if pick["done"]:
                pick_finished()
            return                     # the pick owns the arm and head while it runs
        head.tick(now, dt)
        # live head TF wants the head's angle fresher than the state rate's 5 Hz, but only while it
        # moves: a head being slewed to a goal, a head command just in, or the last read changed
        if live["on"] and head.bus is not None and now - live["read_at"] >= 1.0 / HEAD_READ_HZ:
            slewing = head.goal is not None and head.target is not None and head.goal != head.target
            if slewing or now - live["moved_at"] <= HEAD_MOVING_S:
                live["read_at"] = now
                head.poll(now)
                if head.pos != live["last_deg"]:
                    live["moved_at"] = now   # still turning (by hand, or settling): keep reading fast
            live["last_deg"] = dict(head.pos) if head.pos else None
            if slewing:
                live["moved_at"] = now
        if arm is not None:
            if head.bus is None:
                arm.engaged = False
                if now - arm.jog_at <= arm.watchdog_s:
                    arm.state, arm.message = head.state, head.message
            elif not arm.engaged and now - arm.jog_at <= arm.watchdog_s:
                try:
                    arm.engage(head.bus)
                except (OSError, ft.BusError) as e:
                    arm.state, arm.message = "error", f"arm: {e}"
                    arm.jog_at = -1e9   # don't retry every tick; the next press tries again
            if arm.engaged:
                try:
                    arm.tick(head.bus, now, dt)
                except (OSError, ft.BusError) as e:
                    arm.state, arm.message = "error", f"arm write failed: {e}"
            logged("arm", "arm", arm.state, arm.message)
        logged("head", "head", head.state, head.message)

    def publish_trace():
        io = pick.get("io")
        if io is None or arm is None:
            return
        g = {j: round(float(io.goal[j]), 2) for j in ARM_JOINTS if j in io.goal}
        msg = {"phase": (_json(pick["last"].data) or {}).get("phase") if pick["last"] is not None else None,
               "goal_deg": g, "read_deg": {j: round(float(io.last[j]), 2) for j in ARM_JOINTS if j in io.last}}
        if len(g) == len(ARM_JOINTS):
            import numpy as np
            x, y, z, p = (float(v) for v in arm.kin.pose(np.radians([g[j] for j in ARM_JOINTS])))
            msg["pose"] = {"x": round(x, 4), "y": round(y, 4), "z": round(z, 4), "pitch": round(p, 4)}
        trace_pub.publish(String(data=json.dumps(msg)))

    def on_state():
        now = time.monotonic()
        # Latched, and re-sent at 1 Hz too: rosbridge doesn't hand a latched message to a page
        # that subscribes later, so without this the operator view never saw the pick (2026-11-16).
        if now - last.get("pick_pub", 0.0) >= 1.0:
            if pick["last"] is not None:
                last_msg = _json(pick["last"].data) or {}
                # the magnet let go, or a box was forgotten, since: the page shouldn't keep it
                if last_msg.get("cargo") != cargo_now() or last_msg.get("held") != held_now():
                    last_msg.update(cargo=cargo_now(), held=held_now())
                    pick["last"] = String(data=json.dumps(last_msg, default=str))
                pick_pub.publish(pick["last"])
            apply_mode()
            publish_mode()       # latched too, but rosbridge doesn't replay it to a late page
            last["pick_pub"] = now
        if pick["thread"] is not None:
            publish_trace()
            return                     # the pick reads the board itself
        if mode["mode"] == "nav":
            head.hold_nav(now)
        head.poll(now)
        apply_mode()                   # cheap when nothing changed; resumes mapping once the head is back
        head_pub.publish(String(data=json.dumps(head.status())))
        if arm is not None:
            if head.bus is not None:
                arm.poll(head.bus, now)
            st = arm.status(now)
            st["magnet"] = magnet.status() if magnet else None
            if arm_msg["note"]:
                st["note"], arm_msg["note"] = arm_msg["note"], ""
            arm_pub.publish(String(data=json.dumps(st)))

    # Steady clock: these loops must not stretch with use_sim_time (CLAUDE.md).
    node.create_timer(1.0 / CONTROL_HZ, on_tick, clock=steady)
    node.create_timer(1.0 / STATE_HZ, on_state, clock=steady)
    node.create_timer(1.0, startup_check, clock=steady)
    log.info(f"arm_driver: head {head.ids}" + (f", arm {list(arm.ids.values())}" if arm else "")
             + (", magnet" if magnet else "") + f" on {head.port}")

    def shutdown():
        # A running pick holds where it is first; then magnet off, then close the board with
        # everything HOLDING (torque stays on).
        if pick["thread"] is not None:
            pick["abort"].set()
            pick["thread"].join(timeout=3)
        if magnet is not None:
            magnet.close()
        head.release(limp=False)

    def _sig(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _sig)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot-id", default="robot_0")
    p.add_argument("--config", type=Path, default=REPO / "configs" / "arm_board.yaml")
    p.add_argument("--head-tf", choices=("static", "live"), default="static",
                   help="live: publish base_link -> camera_link from the head's angles (the launch "
                        "then starts no static mount); static: the mount is fixed, and a head turned "
                        "in nav pauses mapping")
    args = p.parse_args(argv)
    run_node(args.robot_id, load_config(args.config), head_tf=args.head_tf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
