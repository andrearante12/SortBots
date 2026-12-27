#!/usr/bin/env python3
"""The support robot's base: a Waveshare UGV Rover on its ESP32 driver board
(configs/drive_base_ugv.yaml). nodes/base_driver.py runs it in place of the omni base's
Drive when the config's `type` is waveshare_ugv, so /<id>/cmd_vel, the pad, the e-stop,
/<id>/base_status and /<id>/wheel_odom behave the same on both robots.

    python3 nodes/ugv_base.py feedback        one feedback message from the board (no ROS)

The board speaks newline-delimited JSON at 115200 (Waveshare's ugv_base_ros, json_cmd.h):
  {"T":13,"X":m/s,"Z":rad/s}   drive (the firmware splits it into left/right speeds)
  {"T":1,"L":0,"R":0}          wheels to 0
  {"T":136,"cmd":ms}           the firmware's own deadman: motors stop after ms without a command
  {"T":1001,...}               its feedback stream: L/R wheel speed (m/s), odl/odr wheel
                               distance (m), the IMU (q0..q3, ax..az in g, gx..gz in rad/s), v

What differs from the omni base, and why:
- The port is held for the driver's whole life, not just while driving. Opening it resets the
  ESP32 (its auto-reset circuit fires even with RTS/DTR held low, 2026-12-03), which then
  boots for ~3 s; releasing it between drives would cost a reboot per press. Nothing else on
  this robot needs the board.
- Two deadmen: ours (no cmd_vel for ros.watchdog_s and the target goes to 0) and the
  firmware's (no serial command for firmware_heartbeat_ms and it stops the motors), so a
  SIGKILLed driver still stops the robot. We resend at 10 Hz, zeros included, to keep the
  firmware's from tripping while we hold a speed.
- Heading comes from the gyro (yaw_source: imu): six wheels skid in every turn, so
  (right - left) / track overstates a turn badly. The wheels' distance is still the distance.
- No battery state: the board's `v` read 5.2 V on a 3S pack that was charging, and it
  stayed there while the motors drove (2026-12-03), so it isn't the pack voltage. It goes in
  base_status as `board_v` for what it is, never into a BatteryState.
"""
from __future__ import annotations

import json
import math
import os
import select
import sys
import termios
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
from drive_bridge import busy_message, clamp_cmd, holders, ramp  # noqa: E402

TYPE = "waveshare_ugv"
RESEND_S = 0.1           # the drive command, unchanged or not: feeds the firmware's deadman
RETRY_OPEN_S = 2.0       # a missing or busy board is retried this often
FEEDBACK_STALE_S = 1.0   # no T:1001 for this long = the board stopped talking
ODOM_RESET_M = 0.05      # both wheel distances back at exactly 0 from past this = a reboot
STILL_MPS = 0.005        # both wheels slower than this (and no distance) = standing still
GYRO_BIAS_ALPHA = 0.02   # per standing-still sample: ~1 s to learn a bias at the 50 Hz tick
G = 9.80665
STOP_CMD = '{"T":1,"L":0,"R":0}'


def drive_cmd(x: float, w: float) -> str:
    return json.dumps({"T": 13, "X": round(float(x), 4), "Z": round(float(w), 4)},
                      separators=(",", ":"))


def parse_line(line: str) -> dict | None:
    """A JSON object with a "T" from the board, else None (boot log, partial lines)."""
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        msg = json.loads(line)
    except ValueError:
        return None
    return msg if isinstance(msg, dict) and "T" in msg else None


def settings(cfg: dict) -> dict:
    ros = {"speed_level": 0, "watchdog_s": 0.5, **(cfg.get("ros") or {})}
    levels = cfg["speed_levels"]
    lvl = max(0, min(len(levels) - 1, int(ros["speed_level"])))
    ros["speed_level"] = lvl
    ros["max_xy"] = float(levels[lvl]["xy_mps"])
    ros["max_w"] = math.radians(float(levels[lvl]["theta_dps"]))
    return ros


class SerialLink:
    """The board's USB serial port, raw 115200 8N1 by termios (no pyserial in the robot
    container, the same reason nodes/feetech.py does it this way). A reader thread keeps
    only the newest feedback message: stale ones are worth nothing to a 50 Hz loop."""

    def __init__(self, port: str):
        self.port = port
        self.fd = None
        self.feedback: dict | None = None
        self.feedback_at = -1e9
        self.started = False        # the firmware printed "UGV started." (end of its boot)
        self.error = ""
        self._stop = threading.Event()
        self._thread = None

    def open(self):
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0                                                  # iflag
            attrs[1] = 0                                                  # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL       # cflag (no HUPCL)
            attrs[3] = 0                                                  # lflag
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except termios.error:
            os.close(fd)
            raise
        self.fd = fd
        self._stop.clear()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self):
        buf = b""
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([self.fd], [], [], 0.2)
                if not ready:
                    continue
                chunk = os.read(self.fd, 4096)
            except (OSError, ValueError) as e:      # unplugged, or closed under us
                self.error = str(e)
                return
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            buf = buf[-4096:]
            for raw in lines:
                text = raw.decode(errors="replace")
                if "UGV started" in text:
                    self.started = True
                msg = parse_line(text)
                if msg is not None and msg.get("T") == 1001:
                    self.feedback, self.feedback_at = msg, time.monotonic()

    def write_line(self, line: str):
        os.write(self.fd, (line + "\n").encode())

    def close(self):
        self._stop.set()
        fd, self.fd = self.fd, None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)


class DiffOdom:
    """Planar dead reckoning for a skid-steer base from the board's cumulative wheel
    distances, heading from the gyro when it is live. Same x/y/yaw/vel surface as
    base_driver.WheelOdom, so /wheel_odom and base_status don't care which base it is."""

    def __init__(self, track_width: float, yaw_source: str = "imu", imu_sign: float = 1.0,
                 forward_sign: float = 1.0):
        self.track = float(track_width)
        # -1 when the robot's front is the board's back (configs/drive_base_ugv.yaml
        # forward_sign): distance and speed flip; a turn is the same turn either way.
        self.fwd = -1.0 if float(forward_sign) < 0 else 1.0
        self.yaw_source, self.imu_sign = yaw_source, float(imu_sign)
        self.x = self.y = self.yaw = 0.0
        self.vel = (0.0, 0.0, 0.0)
        self._last = None          # (odl, odr) of the previous feedback
        self.gyro_live = False
        # The gyro's z reading while standing still. The firmware calibrates at boot, yet the
        # live board still read ~0.004 rad/s at rest, a heading creep of ~17 deg a minute
        # (2026-12-04). Learned while the wheels say still; subtracted while moving.
        self.gyro_bias = 0.0

    def rebase(self):
        """The next feedback is a new baseline (the port was reopened: the board rebooted)."""
        self._last = None

    def step(self, fb: dict | None, dt: float):
        if fb is None:
            self.vel = (0.0, 0.0, 0.0)
            return
        try:
            odl, odr = float(fb["odl"]), float(fb["odr"])
            vl, vr = float(fb.get("L", 0.0)), float(fb.get("R", 0.0))
            gz = float(fb.get("gz", 0.0))
        except (KeyError, TypeError, ValueError):
            return
        # An all-zero IMU is the firmware built without the DMP (the 2026-12-03 bug), not a
        # robot standing perfectly still: a live gyro always shows a little noise.
        self.gyro_live = any(float(fb.get(k, 0.0) or 0.0) != 0.0 for k in ("gx", "gy", "gz", "az"))
        last, self._last = self._last, (odl, odr)
        # A rebooted board counts from exactly 0.0 again. Not "the distance went down":
        # driving backwards does that.
        rebooted = (last is not None and odl == 0.0 and odr == 0.0
                    and max(abs(last[0]), abs(last[1])) > ODOM_RESET_M)
        if last is None or rebooted:
            dl = dr = 0.0
        else:
            dl, dr = odl - last[0], odr - last[1]
        ds = self.fwd * 0.5 * (dl + dr)
        still = abs(vl) < STILL_MPS and abs(vr) < STILL_MPS and dl == 0.0 and dr == 0.0
        if self.yaw_source == "imu" and self.gyro_live and still:
            # Standing still: the gyro's reading is its bias, and the heading doesn't move.
            # (A robot turned by hand with its wheels free is "still" too; so it is to the wheels.)
            self.gyro_bias += GYRO_BIAS_ALPHA * (gz - self.gyro_bias)
            w = dyaw = 0.0
        elif self.yaw_source == "imu" and self.gyro_live:
            w = self.imu_sign * (gz - self.gyro_bias)
            dyaw = w * dt
        else:
            dyaw = (dr - dl) / self.track
            w = (vr - vl) / self.track
        mid = self.yaw + 0.5 * dyaw
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.vel = (self.fwd * 0.5 * (vl + vr), 0.0, w)


class UgvDrive:
    """Commands in, the board's JSON out. `now` is passed in so tests run on a fake clock;
    `link_factory` and `holders_of` let them run without a board."""

    def __init__(self, cfg: dict, link_factory=SerialLink, holders_of=holders):
        self.cfg, self.ros = cfg, settings(cfg)
        self.port = cfg["port"]
        self.ids = ["left", "right"]
        self.link_factory, self.holders_of = link_factory, holders_of
        self.link = None
        self.opened_at = 0.0
        self.configured = False
        self.next_open = 0.0
        self.target, self.target_at = (0.0, 0.0, 0.0), -1e9
        self.vel = (0.0, 0.0)        # (x m/s, w rad/s) as last sent
        self.sent, self.sent_at = None, -1e9
        self.state, self.message = "idle", ""
        self.board, self.missing = "unknown", []
        self.estop = False
        self.odom = DiffOdom(cfg.get("track_width_m", 0.172), cfg.get("yaw_source", "imu"),
                             cfg.get("imu_yaw_sign", 1), cfg.get("forward_sign", 1))
        self.fwd = self.odom.fwd
        self.read_errors = 0

    # -- the same surface as base_driver.Drive -------------------------------------------

    def set_estop(self, on: bool, now: float):
        self.estop = bool(on)
        if self.estop:
            self.target, self.target_at = (0.0, 0.0, 0.0), now
            self.state, self.message = "estop", "E-stop: release it in the operator view to drive again"
        elif self.state == "estop":
            self.state, self.message = "idle", ""

    def command(self, x, y, w, now):
        if self.estop:
            return
        # Skid steer: no sideways. Dropped, not mixed into the turn: a pad's strafe arrow
        # must not spin the robot.
        x, _, w = clamp_cmd(x, 0.0, w, self.ros["max_xy"], self.ros["max_w"])
        self.target, self.target_at = (x, 0.0, w), now

    def tick(self, now: float, dt: float):
        self._tick(now, dt)
        fb = self._fresh_feedback(now)
        self.odom.step(fb, dt)

    def probe(self, now: float):
        """Board health for base_status, from the feedback stream (no extra traffic)."""
        if self.link is None:
            self.board = "missing" if not Path(self.port).exists() else self.board
            return
        if not self.configured:
            self.board = "booting"
        else:
            self.board = "ok" if self._fresh_feedback(now) is not None else "silent"

    def release(self):
        """Wheels to 0 and the port closed: shutdown only (see the module docstring)."""
        link, self.link = self.link, None
        if link is None:
            return
        try:
            link.write_line(STOP_CMD)
        except OSError:
            pass
        link.close()
        self.vel, self.configured = (0.0, 0.0), False

    def status(self) -> dict:
        fb = self.link.feedback if self.link is not None else None
        imu = None
        if fb is not None:
            imu = {k: round(float(fb.get(k, 0.0) or 0.0), 4)
                   for k in ("q0", "q1", "q2", "q3", "ax", "ay", "az", "gx", "gy", "gz")}
        return {"state": self.state, "message": self.message, "port": self.port,
                "board": self.board, "missing": self.missing, "estop": self.estop,
                "type": TYPE,
                "max_mps": self.ros["max_xy"], "max_dps": round(math.degrees(self.ros["max_w"])),
                "speed_level": self.ros["speed_level"],
                # The operator view's pad drives at these (its L1-L3), so each robot's buttons
                # mean that robot's speeds, not the worker's (2026-12-06).
                "speed_levels": [[float(l["xy_mps"]), float(l["theta_dps"])] for l in self.cfg["speed_levels"]],
                "wheels_mps": [round(float(fb.get("L", 0.0)), 3), round(float(fb.get("R", 0.0)), 3)]
                if fb else [0.0, 0.0],
                "imu": imu, "imu_live": self.odom.gyro_live,
                "board_v": round(float(fb.get("v", 0.0)), 2) if fb else None,
                "odom": {"x": round(self.odom.x, 3), "y": round(self.odom.y, 3),
                         "yaw": round(self.odom.yaw, 3),
                         "vel": [round(v, 3) for v in self.odom.vel],
                         "yaw_source": "imu" if (self.odom.yaw_source == "imu" and self.odom.gyro_live)
                         else "wheels",
                         "gyro_bias": round(self.odom.gyro_bias, 5),
                         "read_errors": self.read_errors}}

    # -- internals -------------------------------------------------------------------------

    def _fresh_feedback(self, now: float) -> dict | None:
        link = self.link
        if link is None or link.feedback is None:
            return None
        return link.feedback if now - link.feedback_at <= FEEDBACK_STALE_S else None

    def _open(self, now: float):
        self.next_open = now + RETRY_OPEN_S
        if not Path(self.port).exists():
            self.board, self.state = "missing", "error"
            self.message = f"no driver board at {self.port}: is its USB cable in, and the rover on?"
            return
        held = self.holders_of(self.port)
        if held:
            self.state, self.message = "busy", busy_message(f"The driver board {self.port}", held)
            return
        link = self.link_factory(self.port)
        try:
            link.open()
        except OSError as e:
            self.state, self.message = "error", f"driver board {self.port}: {e}"
            return
        self.link, self.opened_at, self.configured = link, now, False
        self.odom.rebase()
        self.board, self.state, self.message = "booting", "booting", "driver board starting (~3 s)"

    def _lost(self, now: float, why: str):
        link, self.link = self.link, None
        if link is not None:
            link.close()
        self.vel, self.configured = (0.0, 0.0), False
        self.state, self.message = "error", why
        self.next_open = now + RETRY_OPEN_S

    def _send(self, line: str, now: float) -> bool:
        try:
            self.link.write_line(line)
        except OSError as e:
            self._lost(now, f"driver board write failed: {e}")
            return False
        return True

    def _tick(self, now: float, dt: float):
        if self.link is None:
            if now >= self.next_open:
                self._open(now)
            return
        if self.link.error:
            self._lost(now, f"driver board {self.port}: {self.link.error}")
            return
        if not self.configured:
            # Its boot ends with "UGV started."; the first feedback means the same if this
            # open didn't reset it after all.
            if self.link.started or self.link.feedback is not None:
                ms = int(self.cfg.get("firmware_heartbeat_ms", 500))
                if not (self._send(json.dumps({"T": 136, "cmd": ms}, separators=(",", ":")), now)
                        and self._send('{"T":143,"cmd":0}', now)):   # no echo of our commands
                    return
                self.configured = True
                self.state, self.message = "idle", ""
            elif now - self.opened_at > float(self.cfg.get("boot_timeout_s", 15)):
                self._lost(now, f"no reply from the driver board on {self.port} in "
                                f"{self.cfg.get('boot_timeout_s', 15)} s: is the rover's power on?")
            return

        stale = now - self.target_at > self.ros["watchdog_s"]
        tx, _, tw = (0.0, 0.0, 0.0) if (stale or self.estop) else self.target
        hard = self.estop
        a = float(self.cfg.get("estop_decel_mps2" if hard else "accel_mps2", 2.5 if hard else 0.8)) * dt
        al = math.radians(float(self.cfg.get("alpha_dps2", 180)) * (3.0 if hard else 1.0)) * dt
        self.vel = (ramp(self.vel[0], tx, a), ramp(self.vel[1], tw, al))
        # self.vel is in the robot's frame; the board's X is along its own front.
        line = drive_cmd(self.fwd * self.vel[0], self.vel[1])
        if line != self.sent or now - self.sent_at >= RESEND_S:
            if not self._send(line, now):
                return
            self.sent, self.sent_at = line, now
        if self.estop:
            self.state, self.message = "estop", "E-stop: release it in the operator view to drive again"
        elif any(abs(v) > 1e-6 for v in self.vel) or (not stale and any(abs(v) > 1e-6 for v in self.target)):
            self.state, self.message = "driving", ""
        else:
            self.state, self.message = "idle", ""


def stop_once(cfg: dict) -> int:
    """`base_driver.py --stop` for this base: opening the port resets the ESP32, and a
    reset board's wheels are stopped, so this is a stop even before the explicit 0."""
    port = cfg["port"]
    if not Path(port).exists():
        print(f"[base_driver] no driver board at {port}: nothing to stop")
        return 0
    held = holders(port)
    if held:
        print(f"[base_driver] {busy_message('The driver board', held)} Left alone.")
        return 0
    link = SerialLink(port)
    try:
        link.open()
        link.write_line(STOP_CMD)
    except OSError as e:
        print(f"[base_driver] could not stop the wheels on {port}: {e}")
        return 1
    finally:
        link.close()
    print(f"[base_driver] driver board on {port}: reset, wheels 0")
    return 0


def main(argv=None) -> int:
    import argparse
    import yaml
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=["feedback"])
    p.add_argument("--config", type=Path, default=REPO / "configs" / "drive_base_ugv.yaml")
    args = p.parse_args(argv)
    cfg = yaml.safe_load(args.config.read_text())
    link = SerialLink(cfg["port"])
    link.open()
    try:
        end = time.monotonic() + float(cfg.get("boot_timeout_s", 15))
        while time.monotonic() < end and link.feedback is None:
            time.sleep(0.1)
        if link.feedback is None:
            print(f"no feedback from {cfg['port']} in {cfg.get('boot_timeout_s', 15)} s")
            return 1
        print(json.dumps(link.feedback))
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
