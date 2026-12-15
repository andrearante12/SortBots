#!/usr/bin/env python3
"""The real robot's omni base on /<id>/cmd_vel: the same Twist the sim's base takes, so the
operator view's drive pad (and later Nav2 and the explorer) drive either platform unchanged.

    python3 nodes/base_driver.py --robot-id robot_0     the node (platform:=real bringup)
    python3 nodes/base_driver.py --stop                 wheels to 0 + torque off, then exit
                                                        (no ROS; run_robot.sh stop runs it)

Kinematics, clamping and the ramp are drive_bridge.py's (configs/drive_base.yaml, the Robot
view's own numbers); the servo bus is nodes/feetech.py, because lerobot isn't in the robot
container. Publishes /<id>/base_status (JSON) so the operator view can say why the base
doesn't move.

Wheel odometry: while it holds the board it reads each wheel's Present_Speed after every
write, runs the kinematics backwards (drive_bridge.wheel_raw_to_body) and integrates, and
publishes /<id>/wheel_odom (nav_msgs/Odometry, frame <id>/wheel_odom). With --odom-tf it
also broadcasts the TF <id>/wheel_odom -> <id>/base_link, which rgbd_odometry then takes
as its motion guess (guess_frame_id, sortbots_rtabmap_robot.launch.py's wheel_odometry),
publishing its own correction as <id>/odom -> <id>/wheel_odom above it. That makes the
tree odom -> wheel_odom -> base_link: Nav2 and everything else still look up
odom -> base_link and get the chain. Without the flag (mapping runs, where the robot may
be carried or pushed with its wheels free) only the topic goes out and rgbd_odometry
keeps odom -> base_link to itself, as before.
- The board is released when idle (below), so a robot pushed by hand while released is
  "standing still" to the wheels; a carried one too. That is why the TF is opt-in.
- When the IMU arrives, an EKF (robot_localization) fusing /<id>/wheel_odom's twist with
  it should own <id>/wheel_odom -> base_link instead: drop --odom-tf, nothing else moves.
- A wheel read that fails (no reply in the bus timeout) keeps the last estimate for that
  tick and is counted in base_status's odom.read_errors; it never stalls the deadman for
  more than one bus timeout per wheel.

Safety, in the order it bites:
- Deadman. The wheels ramp to 0 when no cmd_vel has arrived for `ros.watchdog_s`: the pad
  republishes at 10 Hz while held, so a closed tab or a dropped link stops the robot.
- Speed. Every command is clamped to `ros.speed_level` of drive_base.yaml's speed_levels
  (default 0, the slowest), whatever the publisher asked for: the pad sends the sim's 0.5 m/s.
  Turning is further capped at `ros.max_turn_dps` when set.
- The board is held ONLY while driving. It is opened on the first non-zero command and
  released (wheels 0, torque off) after `ros.idle_release_s` stopped, so the Robot view's
  drive bridge and `handeye pick` can take it the rest of the time. A board some other
  process holds is never opened underneath it; base_status names the holder.
- Stale pad commands. The operator view's pad sends /<id>/cmd_vel_pad (TwistStamped, the
  browser's send time). Its delay is measured against the best delay of the last minute (so
  the laptop's and the Jetson's clocks needn't agree), and a command more than TELEOP_STALE_S
  staler than that is dropped: a rosbridge backlog under load must not replay a second of
  old presses into the wheels (2026-11-19: "the robot reacts late"). A stop always applies.
- E-stop. /<id>/estop (std_msgs/Bool) true latches it HERE, not in the page: the wheels
  brake to 0 at `estop_decel_mps2` and every cmd_vel (pad, Nav2, explorer) is ignored until
  a false arrives. The board stays held while latched, so the wheels hold at 0 (braked)
  instead of being released to roll. base_status carries "estop", so every open page shows it.
- An STS3215 keeps its last speed if this process is SIGKILLed mid-drive. SIGINT/SIGTERM
  release the wheels, and run_robot.sh stop runs `--stop` after its pkill -9 sweep. The
  base's power switch is the e-stop for everything software can't reach.

Which base: configs/robots.yaml's `base_config` for --robot-id (default configs/drive_base.yaml,
the worker's omni base). A config with `type: waveshare_ugv` (the support robot, 2026-12-03)
runs nodes/ugv_base.py's UgvDrive instead of Drive: same topics, same status keys, plus the
board's IMU on /<id>/imu. --robot-id defaults to $SORTBOTS_ROBOT_ID, which scripts/jetson.sh
sets in the robot's container, so run_robot.sh stop's bare `--stop` stops this robot's base.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(REPO / "scripts"))
import feetech  # noqa: E402
from drive_bridge import (WHEELS, body_to_wheel_raw, busy_message, clamp_cmd,  # noqa: E402
                          holders, load_config, ramp, wheel_raw_to_body)

CONTROL_HZ = 50
RESEND_S = 0.2       # Goal_Velocity re-sent this often unchanged: a sync write is never acked
RETRY_OPEN_S = 2.0   # a busy or missing board is retried this often while commands come in
STATUS_HZ = 2.0
PROBE_S = 3.0
# The per-wheel test (/<id>/wheel_test, the operator view's Wheels panel, 2026-12-14: the drive
# went out mid-demo and we had no way to tell which wheel). Ramp to full in this long; the
# load/temperature/current/voltage read this often while the board is held.
WHEEL_TEST_RAMP_S = 0.4
DIAG_S = 0.5
TELEOP_STALE_S = 0.3   # a pad command this much later than the best recent delay is dropped
TELEOP_BASE_S = 60.0   # how long the best delay is remembered (the two clocks' offset)        # not driving: look for the board (plugged in? powered?) this often
ODOM_HZ = 30.0       # /wheel_odom and its TF; rgbd_odometry interpolates the TF per image

ROS_DEFAULTS = {"speed_level": 0, "watchdog_s": 0.5, "idle_release_s": 3.0}


class WheelOdom:
    """Planar dead reckoning from body velocity: midpoint heading, which at 50 Hz is well
    inside what the wheels' own slip will cost."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.vel = (0.0, 0.0, 0.0)

    def step(self, vel, dt):
        vx, vy, w = vel
        mid = self.yaw + 0.5 * w * dt
        c, s = math.cos(mid), math.sin(mid)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        self.vel = (vx, vy, w)


def ros_settings(cfg: dict) -> dict:
    s = {**ROS_DEFAULTS, **(cfg.get("ros") or {})}
    levels = cfg["speed_levels"]
    lvl = max(0, min(len(levels) - 1, int(s["speed_level"])))
    s["max_xy"] = float(levels[lvl]["xy_mps"])
    s["max_w"] = math.radians(float(levels[lvl]["theta_dps"]))
    # A separate turn cap below the level's: the head camera blurs in a fast turn, and
    # blurred frames cost odometry, the map's keyframes and a splat trained on them.
    if s.get("max_turn_dps"):
        s["max_w"] = min(s["max_w"], math.radians(float(s["max_turn_dps"])))
    # The turn's ramp, ros: over the top level's: a turn that starts at full rate jerks the
    # camera, and visual odometry loses the frames of the jerk (cuVSLAM's starved frames on
    # 2026-12-04 were in the turns). The Robot view keeps the top level's, cfg alpha_dps2.
    s["alpha_dps2"] = float(s.get("alpha_dps2") or cfg.get("alpha_dps2", 180))
    s["speed_level"] = lvl
    return s


class TeleopLag:
    """How late the pad's commands arrive, against the best of the last TELEOP_BASE_S. The
    best one stands for the clock offset plus the link's floor, so `stale` is pure backlog."""

    def __init__(self):
        self.window = []          # (arrival time, raw delay)
        self.recent = []          # stale values since the last report
        self.dropped = 0

    def stale(self, now, raw_delay):
        self.window = [(t, d) for t, d in self.window if now - t <= TELEOP_BASE_S]
        self.window.append((now, raw_delay))
        s = raw_delay - min(d for _, d in self.window)
        self.recent.append(s)
        return s

    def report(self):
        """{median_ms, max_ms, n, dropped} since the last report, or None with no commands."""
        if not self.recent:
            return None
        v = sorted(self.recent)
        out = {"median_ms": round(v[len(v) // 2] * 1000), "max_ms": round(v[-1] * 1000),
               "n": len(v), "dropped": self.dropped}
        self.recent, self.dropped = [], 0
        return out


class Drive:
    """Everything but ROS: commands in, wheel frames out. `now` is passed in so tests can
    run it on a fake clock."""

    def __init__(self, cfg: dict, opener=feetech.open_wheels, releaser=feetech.release_wheels,
                 holders_of=holders, prober=feetech.probe):
        self.cfg, self.ros = cfg, ros_settings(cfg)
        self.port = cfg["port"]
        self.ids = [int(cfg["wheels"][w]) for w in WHEELS]
        self.opener, self.releaser, self.holders_of = opener, releaser, holders_of
        self.bus = None
        self.target, self.target_at = (0.0, 0.0, 0.0), -1e9
        self.vel = (0.0, 0.0, 0.0)
        self.measured = (0.0, 0.0, 0.0)   # body velocity from the wheels' Present_Speed
        self.raw, self.sent_at = [0, 0, 0], -1e9
        self.stopped_since = None
        self.next_open = 0.0
        self.state, self.message = "idle", ""
        # What the operator view shows for the board, kept current while nothing drives (probe):
        # unplugged or unpowered used to show only once a drive press failed (2026-11-19).
        self.prober, self.board, self.missing, self.next_probe = prober, "unknown", [], 0.0
        self.estop = False
        self.odom = WheelOdom()
        self.read_errors = 0
        self.test, self.test_at = None, -1e9   # {wheel index: raw}: one wheel driven alone
        self.present = [0, 0, 0]               # each wheel's Present_Speed, raw
        self.diag, self.diag_at = None, -1e9

    def test_max_raw(self):
        """A wheel test turns a wheel no faster than driving straight ahead at the cap does."""
        return max(abs(r) for r in body_to_wheel_raw(self.ros["max_xy"], 0.0, 0.0, self.cfg)) or 1

    def wheel_test(self, wheel, raw, now):
        """Drive one wheel alone at `raw` (Goal_Velocity units), the others held at 0. Like
        cmd_vel it lapses after ros.watchdog_s, so the page re-sends it while held. wheel is
        0..2 (left, back, right) or the servo id; None or a stop clears it."""
        if self.estop:
            return
        if wheel is None:
            self.test, self.test_at = None, now
            return
        w = int(wheel)
        i = w if 0 <= w < len(self.ids) else (self.ids.index(w) if w in self.ids else None)
        if i is None:
            return
        m = self.test_max_raw()
        self.test, self.test_at = {i: int(max(-m, min(m, int(raw))))}, now
        self.target, self.target_at = (0.0, 0.0, 0.0), now   # the two never mix

    def _testing(self, now):
        return self.test is not None and now - self.test_at <= self.ros["watchdog_s"]

    def set_estop(self, on: bool, now: float):
        """Latch (on) or release the e-stop. Latching drops the target at once; tick() brakes."""
        self.estop = bool(on)
        if self.estop:
            self.target, self.target_at = (0.0, 0.0, 0.0), now
            self.state, self.message = "estop", "E-stop: release it in the operator view to drive again"
        elif self.state == "estop":
            self.state, self.message = "idle", ""

    def command(self, x, y, w, now):
        if self.estop:
            return                      # latched: nothing drives until it is released
        if any((x, y, w)):
            self.test = None            # a drive command ends a wheel test
        self.target = clamp_cmd(x, y, w, self.ros["max_xy"], self.ros["max_w"])
        self.target_at = now

    def _wanted(self, now):
        if now - self.target_at > self.ros["watchdog_s"]:
            return (0.0, 0.0, 0.0)
        return self.target

    def tick(self, now, dt):
        self._tick(now, dt)
        # Not holding the board: the wheels are torque-off and nobody is driving them, so
        # the odometry says still (see the module docstring for a robot pushed meanwhile).
        self.odom.step(self.measured if self.bus is not None else (0.0, 0.0, 0.0), dt)

    def _measure(self):
        """Present_Speed of each wheel -> body velocity. retries=0: a missed reply costs one
        bus timeout and the previous estimate, never three."""
        try:
            raw = [self.bus.read(sid, feetech.PRESENT_SPEED, sign_bit=15, retries=0)
                   for sid in self.ids]
        except (OSError, feetech.BusError):
            self.read_errors += 1
            return
        self.present = raw
        self.measured = wheel_raw_to_body(raw, self.cfg)

    def _diagnose(self, now):
        """Load, temperature, current and voltage of each wheel, for the Wheels panel. A wheel
        that doesn't answer reads None (the panel says no reply), it never stops the tick."""
        if now - self.diag_at < DIAG_S:
            return
        self.diag_at = now
        out = []
        for sid in self.ids:
            d = {}
            for key, reg, sign in (("load", feetech.PRESENT_LOAD, 10), ("temp_c", feetech.PRESENT_TEMPERATURE, None),
                                   ("current", feetech.PRESENT_CURRENT, 15), ("volts", feetech.PRESENT_VOLTAGE, None)):
                try:
                    d[key] = self.bus.read(sid, reg, sign_bit=sign, retries=0)
                except (OSError, feetech.BusError):
                    d[key] = None
            if d["load"] is not None:
                d["load"] = round(d["load"] / 10.0, 1)          # % of max torque
            if d["current"] is not None:
                d["current"] = round(d["current"] * 0.0065, 2)  # A
            if d["volts"] is not None:
                d["volts"] = round(d["volts"] / 10.0, 1)
            out.append(d)
        self.diag = out

    def _tick(self, now, dt):
        tgt = self._wanted(now)
        testing = self._testing(now) and not self.estop
        moving_wanted = any(abs(v) > 1e-6 for v in tgt) or (testing and any(self.test.values()))
        if self.estop:
            tgt, moving_wanted = (0.0, 0.0, 0.0), False
        if self.bus is None:
            self.vel = (0.0, 0.0, 0.0)
            if self.estop:
                self.state, self.message = "estop", "E-stop: release it in the operator view to drive again"
                return
            if moving_wanted and now >= self.next_open:
                self._open(now)
            elif not moving_wanted:
                # busy/error describe the last attempt to drive; with no one asking, idle.
                self.state, self.message = "idle", ""
            return
        # The e-stop brakes harder than the drive ramp, but still ramps: a step to 0 on this
        # tall base is the tip-over the ramp exists for.
        a = float(self.cfg.get("estop_decel_mps2" if self.estop else "accel_mps2", 3.0 if self.estop else 1.0)) * dt
        al = math.radians(self.ros["alpha_dps2"] * (3.0 if self.estop else 1.0)) * dt
        if testing or (self.test is not None and any(self.raw)):
            # One wheel alone: ramp each wheel's raw toward the test's (0 for the others, and
            # for all of them once the test lapses), the body ramp held at rest meanwhile.
            step = self.test_max_raw() * dt / WHEEL_TEST_RAMP_S
            want = [(self.test or {}).get(i, 0) if testing else 0 for i in range(len(self.ids))]
            raw = [int(round(ramp(c, w_, step))) for c, w_ in zip(self.raw, want)]
            self.vel = (0.0, 0.0, 0.0)
            if not testing and not any(raw):
                self.test = None
        else:
            self.vel = (ramp(self.vel[0], tgt[0], a), ramp(self.vel[1], tgt[1], a), ramp(self.vel[2], tgt[2], al))
            raw = body_to_wheel_raw(*self.vel, self.cfg)
        if raw != self.raw or now - self.sent_at >= RESEND_S:
            try:
                self.bus.sync_velocity(dict(zip(self.ids, raw)))
            except (OSError, feetech.BusError) as e:
                self._lost(now, f"wheel board write failed: {e}")
                return
            self.raw, self.sent_at = raw, now
        self._measure()
        self._diagnose(now)
        if self.estop:
            # Braking, then holding 0 with the board kept (never released while latched).
            self.stopped_since = None
            self.state, self.message = "estop", "E-stop: release it in the operator view to drive again"
        elif any(raw) or moving_wanted:
            self.stopped_since = None
            self.state, self.message = "driving", ""
        else:
            self.stopped_since = self.stopped_since if self.stopped_since is not None else now
            if now - self.stopped_since >= self.ros["idle_release_s"]:
                self.release()
                self.state, self.message = "idle", ""

    def probe(self, now):
        """Not holding the board: is it there and powered? A board that comes back clears the
        last error by itself, so the page stops saying it's gone without a restart."""
        if self.bus is not None:
            self.board, self.missing = "ok", []
            return
        if now < self.next_probe:
            return
        self.next_probe = now + PROBE_S
        if self.holders_of(self.port):
            self.board = "busy"
            return
        was = self.board
        self.board, self.missing = self.prober(self.port, self.ids)
        if self.board == "ok" and was != "ok" and self.state == "error":
            self.state, self.message = "idle", ""
            self.next_open = now      # back: the next press opens it at once

    def _open(self, now):
        self.next_open = now + RETRY_OPEN_S
        held = self.holders_of(self.port)
        if held:
            self.state, self.message = "busy", busy_message(f"The wheel board {self.port}", held)
            return
        try:
            self.bus = self.opener(self.port, self.ids)
        except (OSError, feetech.BusError) as e:
            self.state, self.message = "error", f"wheel board {self.port}: {e}"
            return
        self.raw, self.sent_at, self.stopped_since = [0, 0, 0], -1e9, None
        self.measured = (0.0, 0.0, 0.0)
        self.state, self.message = "driving", ""

    def _lost(self, now, why):
        bus, self.bus = self.bus, None
        try:
            bus.close()
        except OSError:
            pass
        self.vel = (0.0, 0.0, 0.0)
        self.state, self.message = "error", why
        self.next_open = now + RETRY_OPEN_S

    def release(self):
        if self.bus is None:
            return
        bus, self.bus = self.bus, None
        try:
            self.releaser(bus, self.ids)
        except OSError:
            pass
        self.raw, self.vel = [0, 0, 0], (0.0, 0.0, 0.0)

    def status(self):
        return {"state": self.state, "message": self.message, "port": self.port,
                "board": self.board, "missing": self.missing, "estop": self.estop,
                "max_mps": self.ros["max_xy"], "max_dps": round(math.degrees(self.ros["max_w"])),
                "speed_level": self.ros["speed_level"], "wheels_raw": self.raw,
                # the Wheels panel: which servo is which, what each turns at and reads
                "wheels": {"names": list(WHEELS), "ids": self.ids, "present": self.present if self.bus is not None else [0, 0, 0],
                           "diag": self.diag if self.bus is not None else None, "max_raw": self.test_max_raw(),
                           "test": None if self.test is None else {str(k): v for k, v in self.test.items()}},
                "speed_levels": [[float(l["xy_mps"]), float(l["theta_dps"])] for l in self.cfg["speed_levels"]],

                "odom": {"x": round(self.odom.x, 3), "y": round(self.odom.y, 3),
                         "yaw": round(self.odom.yaw, 3),
                         "vel": [round(v, 3) for v in self.odom.vel],
                         "read_errors": self.read_errors}}


def stop_once(cfg: dict) -> int:
    """`--stop`: zero the wheels if the board is free. A holder is left alone (it is the
    one driving them, and it has its own watchdog)."""
    port = cfg["port"]
    ids = [int(cfg["wheels"][w]) for w in WHEELS]
    if not Path(port).exists():
        print(f"[base_driver] no wheel board at {port}: nothing to stop")
        return 0
    held = holders(port)
    if held:
        print(f"[base_driver] {busy_message('The wheel board', held)} Left alone.")
        return 0
    bus = feetech.Bus(port)
    try:
        bus.open()
        feetech.release_wheels(bus, ids)
    except (OSError, feetech.BusError) as e:
        print(f"[base_driver] could not stop the wheels on {port}: {e}")
        return 1
    print(f"[base_driver] wheels {ids} on {port}: 0, torque off")
    return 0


def is_ugv(cfg: dict) -> bool:
    import ugv_base
    return cfg.get("type") == ugv_base.TYPE


def make_drive(cfg: dict):
    if is_ugv(cfg):
        import ugv_base
        return ugv_base.UgvDrive(cfg)
    return Drive(cfg)


def config_for_robot(robot_id: str, robots_yaml: Path = REPO / "configs" / "robots.yaml") -> Path:
    """The robot's base config: robots.yaml's `base_config` (a repo-relative path), else the
    worker's configs/drive_base.yaml, which is what every robot used before there were two."""
    import yaml
    try:
        roster = yaml.safe_load(robots_yaml.read_text()) or {}
    except (OSError, yaml.YAMLError):
        roster = {}
    for r in roster.get("robots") or []:
        if isinstance(r, dict) and r.get("id") == robot_id and r.get("base_config"):
            return REPO / str(r["base_config"])
    return REPO / "configs" / "drive_base.yaml"


def read_config(path: Path) -> dict:
    """drive_bridge.load_config for the omni base (it checks the wheel ids); the UGV's file
    has no servo ids to check."""
    import yaml
    raw = yaml.safe_load(Path(path).read_text()) or {}
    return raw if is_ugv(raw) else load_config(path)


def run_node(robot_id: str, cfg: dict, odom_tf: bool = False):
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster

    rclpy.init()
    node = rclpy.create_node(f"base_driver_{robot_id}")
    drive = make_drive(cfg)
    log = node.get_logger()
    steady = Clock(clock_type=ClockType.STEADY_TIME)

    def on_cmd(msg):
        drive.command(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

    node.create_subscription(Twist, f"/{robot_id}/cmd_vel", on_cmd, 10)

    def on_estop(msg):
        if bool(msg.data) != drive.estop:
            log.warning(f"e-stop {'LATCHED' if msg.data else 'released'}")
        drive.set_estop(bool(msg.data), time.monotonic())

    from std_msgs.msg import Bool
    node.create_subscription(Bool, f"/{robot_id}/estop", on_estop, 10)

    def on_wheel_test(msg):
        # {"wheel": 0..2 or servo id, "raw": Goal_Velocity} re-sent while held; {"stop": true} ends it
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if not hasattr(drive, "wheel_test") or not isinstance(cmd, dict):
            return
        if cmd.get("stop") or cmd.get("wheel") is None:
            drive.wheel_test(None, 0, time.monotonic())
        elif isinstance(cmd.get("raw"), (int, float)):
            was = drive.test
            drive.wheel_test(cmd["wheel"], cmd["raw"], time.monotonic())
            if drive.test and drive.test != was and (was is None or list(was) != list(drive.test)):
                i = next(iter(drive.test))
                log.info(f"wheel test: {WHEELS[i]} (servo {drive.ids[i]}) alone, raw {drive.test[i]}")

    node.create_subscription(String, f"/{robot_id}/wheel_test", on_wheel_test, 10)

    from geometry_msgs.msg import TwistStamped
    lag = TeleopLag()
    lag_state = {"last": None, "at": 0.0}

    def on_teleop(msg):
        now_wall = time.time()
        sent = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = msg.twist
        stop = not (t.linear.x or t.linear.y or t.angular.z)
        if lag.stale(now_wall, now_wall - sent) > TELEOP_STALE_S and not stop:
            lag.dropped += 1          # backlog: never drive on an old press
            return
        drive.command(t.linear.x, t.linear.y, t.angular.z, time.monotonic())

    # The pad's own topic, stamped; Nav2 and everything else keep plain cmd_vel. Not
    # "cmd_vel_teleop": that is Nav2's own (assisted teleop, a plain Twist), and rosbridge
    # refused every stamped press on it (2026-11-19). Depth 1:
    # if this node falls behind, only the newest command matters.
    node.create_subscription(TwistStamped, f"/{robot_id}/cmd_vel_pad", on_teleop, 1)
    status_pub = node.create_publisher(String, f"/{robot_id}/base_status", 10)
    last = {"t": time.monotonic(), "state": None}

    def on_tick():
        now = time.monotonic()
        drive.tick(now, min(0.1, now - last["t"]))
        last["t"] = now
        if drive.state != last["state"]:
            text = f"base {drive.state}{': ' + drive.message if drive.message else ''}"
            # Two call sites, not one with a chosen severity: rclpy raises "Logger severity
            # cannot be changed between calls" for that, which killed this node (2026-11-16).
            if drive.state in ("busy", "error"):
                log.warning(text)
            else:
                log.info(text)
            last["state"] = drive.state

    def on_status():
        now = time.monotonic()
        if now - lag_state["at"] >= 5.0:
            lag_state["at"] = now
            rep_ = lag.report()
            if rep_ is not None:
                lag_state["last"] = rep_
                log.info(f"pad lag (5 s): median {rep_['median_ms']} ms, max {rep_['max_ms']} ms, "
                         f"{rep_['n']} cmds, {rep_['dropped']} stale dropped")
        was = drive.board
        drive.probe(time.monotonic())
        if drive.board != was:
            log.info(f"wheel board: {drive.board}{' (no reply from ' + str(drive.missing) + ')' if drive.missing else ''}")
        status_pub.publish(String(data=json.dumps({**drive.status(), "teleop_lag": lag_state["last"]})))

    odom_frame, base_frame = f"{robot_id}/wheel_odom", f"{robot_id}/base_link"
    odom_pub = node.create_publisher(Odometry, f"/{robot_id}/wheel_odom", 10)
    tf_pub = TransformBroadcaster(node) if odom_tf else None
    # Unmeasured placeholders for a future EKF (the IMU's): wheel slip on omni rollers is
    # the dominant error, so a few cm/s and a few deg/s, and huge where the base can't move.
    TWIST_COV = [0.0] * 36
    for i, v in enumerate((0.03 ** 2, 0.03 ** 2, 1e3, 1e3, 1e3, 0.08 ** 2)):
        TWIST_COV[i * 7] = v

    def on_odom():
        # Stamped on the node clock (wall time on the robot: use_sim_time is false there),
        # the clock the D435's images carry, so rgbd_odometry can look the guess up per image.
        stamp = node.get_clock().now().to_msg()
        o = drive.odom
        qz, qw = math.sin(o.yaw / 2), math.cos(o.yaw / 2)
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, odom_frame, base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = o.x, o.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = o.vel
        msg.twist.covariance = TWIST_COV
        odom_pub.publish(msg)
        if tf_pub is not None:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, odom_frame, base_frame
            t.transform.translation.x, t.transform.translation.y = o.x, o.y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            tf_pub.sendTransform(t)

    # Steady clock, not the node clock: this loop is the deadman, it must not stretch with
    # use_sim_time (CLAUDE.md, "A ROS timer follows use_sim_time").
    # The UGV board's IMU (Waveshare's firmware: the ICM-20948's DMP, quaternion without the
    # magnetometer, accel in g, gyro in rad/s). In base_link: the board's mounting relative to
    # the body isn't measured yet, so this is the board's axes as they are.
    imu_pub = None
    if is_ugv(cfg):
        from sensor_msgs.msg import Imu
        imu_pub = node.create_publisher(Imu, f"/{robot_id}/imu", 10)

    def on_imu():
        fb = drive._fresh_feedback(time.monotonic())
        if fb is None or not drive.odom.gyro_live:
            return
        m = Imu()
        m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), base_frame
        q = [float(fb.get(k, 0.0) or 0.0) for k in ("q0", "q1", "q2", "q3")]
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = q
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (
            float(fb.get(k, 0.0) or 0.0) for k in ("gx", "gy", "gz"))
        g = 9.80665
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
            float(fb.get(k, 0.0) or 0.0) * g for k in ("ax", "ay", "az"))
        imu_pub.publish(m)

    if imu_pub is not None:
        node.create_timer(1.0 / ODOM_HZ, on_imu, clock=steady)

    node.create_timer(1.0 / CONTROL_HZ, on_tick, clock=steady)
    node.create_timer(1.0 / STATUS_HZ, on_status, clock=steady)
    # Published even while the board is released: rgbd_odometry needs the guess TF for
    # every image, and a TF that stops on idle would read as a lost transform.
    node.create_timer(1.0 / ODOM_HZ, on_odom, clock=steady)
    log.info(f"base_driver: /{robot_id}/cmd_vel -> wheels {drive.ids} on {drive.port}, "
             f"capped at {drive.ros['max_xy']} m/s, {math.degrees(drive.ros['max_w']):.0f} deg/s; "
             f"wheel odometry on /{robot_id}/wheel_odom" + (f", TF {odom_frame} -> {base_frame}" if odom_tf else ""))

    def _sig(*_):
        drive.release()
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _sig)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        drive.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot-id", default=os.environ.get("SORTBOTS_ROBOT_ID") or "robot_0")
    p.add_argument("--config", type=Path, default=None,
                   help="default: configs/robots.yaml's base_config for --robot-id")
    p.add_argument("--stop", action="store_true", help="zero the wheels and exit (no ROS)")
    p.add_argument("--odom-tf", action="store_true",
                   help="also broadcast <id>/wheel_odom -> <id>/base_link (rgbd_odometry's guess)")
    args = p.parse_args(argv)
    cfg = read_config(args.config or config_for_robot(args.robot_id))
    if args.stop:
        if is_ugv(cfg):
            import ugv_base
            return ugv_base.stop_once(cfg)
        return stop_once(cfg)
    run_node(args.robot_id, cfg, odom_tf=args.odom_tf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
