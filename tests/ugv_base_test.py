"""nodes/ugv_base.py's UgvDrive (the support robot's Waveshare base) on a fake clock and a
fake board link: cmd_vel -> the board's JSON, the deadmen, the e-stop, boot, and the
skid-steer odometry. No ROS, no hardware."""
import json
import math
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "scripts"))
import base_driver as bd  # noqa: E402
import ugv_base as ub  # noqa: E402

CFG = yaml.safe_load((REPO / "configs" / "drive_base_ugv.yaml").read_text())
DT = 0.02


class FakeLink:
    """The board: records every line written; `boot()` is its "UGV started."."""

    def __init__(self, port):
        self.port, self.lines, self.closed, self.error = port, [], False, ""
        self.started, self.feedback, self.feedback_at = False, None, -1e9
        self.fail = False

    def open(self):
        pass

    def write_line(self, line):
        if self.fail:
            raise OSError("device disconnected")
        self.lines.append(line)

    def close(self):
        self.closed = True

    def boot(self):
        self.started = True

    def feed(self, now, **kw):
        fb = {"T": 1001, "L": 0, "R": 0, "odl": 0, "odr": 0, "gz": 0, "az": 0, "v": 5.2, **kw}
        self.feedback, self.feedback_at = fb, now


def make(tmp_path, **cfg):
    port = tmp_path / "ttyACM0"
    port.write_text("")
    links = []

    def factory(p):
        links.append(FakeLink(p))
        return links[-1]
    # forward_sign 1 unless a test says otherwise: the repo's config flips it for this rover,
    # and these tests are about the drive logic, not which end is the front.
    d = ub.UgvDrive({**CFG, "forward_sign": 1, "port": str(port), **cfg}, link_factory=factory,
                    holders_of=lambda p: [])
    return d, links


def booted(tmp_path, **cfg):
    d, links = make(tmp_path, **cfg)
    d.tick(0.0, DT)                    # opens the port
    links[0].boot()
    d.tick(0.02, DT)                   # configures it
    return d, links[0]


def drives(link):
    return [json.loads(l) for l in link.lines if json.loads(l).get("T") == 13]


def test_repo_config_is_the_ugv_type():
    assert bd.is_ugv(CFG)
    assert isinstance(bd.make_drive({**CFG, "port": "/nonexistent"}), ub.UgvDrive)


def test_robots_yaml_names_each_robots_base():
    assert bd.config_for_robot("robot_1").name == "drive_base_ugv.yaml"
    assert bd.config_for_robot("robot_0").name == "drive_base.yaml"
    assert bd.config_for_robot("no_such_robot").name == "drive_base.yaml"


def test_opens_at_once_and_configures_the_firmware_after_boot(tmp_path):
    d, links = make(tmp_path)
    d.tick(0.0, DT)
    assert len(links) == 1 and d.state == "booting" and links[0].lines == []
    links[0].boot()
    d.tick(0.02, DT)
    assert links[0].lines[:2] == ['{"T":136,"cmd":500}', '{"T":143,"cmd":0}']
    assert d.configured and d.state == "idle"


def test_silent_board_is_an_error_and_retried(tmp_path):
    d, links = make(tmp_path)
    d.tick(0.0, DT)
    d.tick(CFG["boot_timeout_s"] + 0.1, DT)
    assert d.state == "error" and "no reply" in d.message and links[0].closed
    d.tick(CFG["boot_timeout_s"] + 0.1 + ub.RETRY_OPEN_S, DT)
    assert len(links) == 2


def test_missing_board_says_so(tmp_path):
    d = ub.UgvDrive({**CFG, "port": str(tmp_path / "nope")}, link_factory=FakeLink,
                    holders_of=lambda p: [])
    d.tick(0.0, DT)
    assert d.state == "error" and d.board == "missing"


def test_busy_board_is_never_opened_underneath_its_holder(tmp_path):
    port = tmp_path / "ttyACM0"
    port.write_text("")
    d = ub.UgvDrive({**CFG, "port": str(port)}, link_factory=FakeLink,
                    holders_of=lambda p: [(42, "python3 web.py")])
    d.tick(0.0, DT)
    assert d.state == "busy" and d.link is None and "42" in d.message


def test_command_ramps_to_the_clamped_speed_and_drops_strafe(tmp_path):
    d, link = booted(tmp_path)
    t = 0.02
    for _ in range(100):
        t += DT
        d.command(5.0, 3.0, 0.0, t)       # far over the cap, plus a strafe
        d.tick(t, DT)
    last = drives(link)[-1]
    assert last["X"] == d.ros["max_xy"] and last["Z"] == 0.0
    assert d.state == "driving"


def test_turn_sign_and_cap(tmp_path):
    d, link = booted(tmp_path)
    t = 0.02
    for _ in range(100):
        t += DT
        d.command(0.0, 0.0, 10.0, t)
        d.tick(t, DT)
    assert drives(link)[-1]["Z"] == round(d.ros["max_w"], 4)


def test_deadman_ramps_to_zero_and_keeps_feeding_the_firmware(tmp_path):
    d, link = booted(tmp_path)
    t = 0.02
    for _ in range(60):
        t += DT
        d.command(0.2, 0.0, 0.0, t)
        d.tick(t, DT)
    for _ in range(100):                  # nobody publishes any more
        t += DT
        d.tick(t, DT)
    tail = drives(link)[-3:]
    assert all(m["X"] == 0.0 and m["Z"] == 0.0 for m in tail)
    # zeros keep going out at RESEND_S, so the firmware's own deadman never has to fire
    n = len(link.lines)
    d.tick(t + ub.RESEND_S + 0.01, DT)
    assert len(link.lines) == n + 1
    assert d.state == "idle"


def test_estop_brakes_and_ignores_commands_until_released(tmp_path):
    d, link = booted(tmp_path)
    t = 0.02
    for _ in range(60):
        t += DT
        d.command(0.2, 0.0, 0.0, t)
        d.tick(t, DT)
    d.set_estop(True, t)
    for _ in range(50):
        t += DT
        d.command(0.3, 0.0, 0.0, t)       # ignored while latched
        d.tick(t, DT)
    assert drives(link)[-1]["X"] == 0.0 and d.state == "estop"
    d.set_estop(False, t)
    for _ in range(10):
        t += DT
        d.command(0.1, 0.0, 0.0, t)
        d.tick(t, DT)
    assert drives(link)[-1]["X"] > 0.0


def test_write_failure_drops_the_link_and_reopens(tmp_path):
    d, links = make(tmp_path)
    d.tick(0.0, DT)
    links[0].boot()
    d.tick(0.02, DT)
    links[0].fail = True
    d.command(0.1, 0.0, 0.0, 0.04)
    d.tick(0.04, DT)
    assert d.state == "error" and d.link is None
    d.tick(0.04 + ub.RETRY_OPEN_S, DT)
    assert len(links) == 2


def test_release_stops_the_wheels_and_closes(tmp_path):
    d, link = booted(tmp_path)
    d.release()
    assert link.lines[-1] == ub.STOP_CMD and link.closed and d.link is None


def test_odometry_distance_from_wheels_heading_from_the_live_gyro():
    o = ub.DiffOdom(0.172, "imu", 1.0)
    o.step({"odl": 0.0, "odr": 0.0, "gz": 0.0, "az": 1.0}, 0.02)        # baseline
    # 1 m straight, the gyro reading a 0.5 rad/s turn for 1 s: the wheels' (r - l) says 0
    for i in range(1, 51):
        o.step({"odl": i * 0.02, "odr": i * 0.02, "L": 1.0, "R": 1.0, "gz": 0.5, "az": 1.0}, 0.02)
    assert o.gyro_live and abs(o.yaw - 0.5) < 1e-6
    # 1 m of arc at a 2 m radius: the chord, 2R sin(theta/2)
    assert abs(math.hypot(o.x, o.y) - 4.0 * math.sin(0.25)) < 1e-3


def test_odometry_falls_back_to_wheels_when_the_imu_reads_zeros():
    o = ub.DiffOdom(0.2, "imu", 1.0)
    o.step({"odl": 0.0, "odr": 0.0}, 0.02)
    o.step({"odl": -0.1, "odr": 0.1}, 0.02)        # spin in place: 0.2 m difference / 0.2 m
    assert not o.gyro_live and abs(o.yaw - 1.0) < 1e-9 and abs(o.x) < 1e-9


def test_odometry_survives_a_board_reboot():
    o = ub.DiffOdom(0.172, "wheels")
    o.step({"odl": 0.0, "odr": 0.0}, 0.02)
    o.step({"odl": 2.0, "odr": 2.0}, 0.02)
    x = o.x
    o.step({"odl": 0.0, "odr": 0.0}, 0.02)          # rebooted: counts from 0 again
    o.step({"odl": 0.1, "odr": 0.1}, 0.02)
    assert abs(o.x - (x + 0.1)) < 1e-9


def test_status_has_the_shared_keys_and_no_battery(tmp_path):
    d, link = booted(tmp_path)
    link.feed(0.03, L=0.1, R=0.1, gz=0.001, az=1.0)
    d.tick(0.04, DT)
    d.probe(0.04)
    s = d.status()
    for k in ("state", "message", "port", "board", "estop", "max_mps", "max_dps", "speed_level", "odom"):
        assert k in s
    assert s["type"] == "waveshare_ugv" and s["board"] == "ok" and s["imu_live"]
    assert s["board_v"] == 5.2 and "battery" not in s


def test_parse_line_skips_boot_text():
    assert ub.parse_line("ets Jul 29 2019 12:21:46") is None
    assert ub.parse_line('{"T":1001,"L":0}') == {"T": 1001, "L": 0}
    assert ub.parse_line('{"T":10') is None
    assert ub.parse_line('{"no_type":1}') is None


def test_gyro_bias_is_learned_standing_still_and_subtracted_moving():
    o = ub.DiffOdom(0.172, "imu", 1.0)
    for _ in range(500):                                  # 10 s still, gyro reading its bias
        o.step({"odl": 0.0, "odr": 0.0, "L": 0.0, "R": 0.0, "gz": 0.004, "az": 1.0}, 0.02)
    assert o.yaw == 0.0                                   # no creep while still
    assert abs(o.gyro_bias - 0.004) < 1e-4
    for i in range(1, 51):                                # 1 s straight: gyro still reads the bias
        o.step({"odl": i * 0.01, "odr": i * 0.01, "L": 0.5, "R": 0.5, "gz": 0.004, "az": 1.0}, 0.02)
    assert abs(o.yaw) < 1e-4


def test_forward_sign_flips_drive_and_distance_not_turns(tmp_path):
    d, link = booted(tmp_path, forward_sign=-1)
    t = 0.02
    for _ in range(100):
        t += DT
        d.command(0.2, 0.0, 0.5, t)
        d.tick(t, DT)
    last = drives(link)[-1]
    assert last["X"] == -0.2 and last["Z"] == 0.5          # board backwards = robot forwards
    o = ub.DiffOdom(0.172, "wheels", 1.0, forward_sign=-1)
    o.step({"odl": 0.0, "odr": 0.0}, 0.02)
    o.step({"odl": -0.1, "odr": -0.1, "L": -0.5, "R": -0.5}, 0.02)
    assert o.x == pytest.approx(0.1) and o.vel[0] == pytest.approx(0.5) and o.yaw == 0.0
