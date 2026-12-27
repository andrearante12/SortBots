"""nodes/base_driver.py's Drive: cmd_vel -> wheel frames on a fake clock and a fake bus.
No ROS, no hardware."""
import math

import pytest
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "scripts"))
import base_driver as bd  # noqa: E402
import feetech  # noqa: E402
from drive_bridge import body_to_wheel_raw, load_config  # noqa: E402

CFG = load_config()
DT = 1.0 / bd.CONTROL_HZ


class FakeBus:
    """An ideal wheel: Present_Speed reads back the last Goal_Velocity. `read_fail` makes
    reads time out (a servo that stopped answering) while writes still go out."""

    def __init__(self):
        self.frames, self.closed, self.fail, self.read_fail = [], False, False, False

    def sync_velocity(self, raw_by_id):
        if self.fail:
            raise OSError("device disconnected")
        self.frames.append(dict(raw_by_id))

    # The Wheels panel's registers (_diagnose): an idle, cool servo on a 12 V supply.
    DIAG = {feetech.PRESENT_LOAD: 0, feetech.PRESENT_TEMPERATURE: 30,
            feetech.PRESENT_CURRENT: 0, feetech.PRESENT_VOLTAGE: 120}

    def read(self, sid, reg, sign_bit=None, retries=2):
        assert reg == feetech.PRESENT_SPEED and sign_bit == 15 or reg in self.DIAG
        if self.read_fail:
            raise feetech.BusError(f"servo {sid}: no reply")
        if reg in self.DIAG:
            return self.DIAG[reg]
        return self.frames[-1][sid] if self.frames else 0

    def close(self):
        self.closed = True


def make(cfg=CFG, held=()):
    st = {"opened": 0, "released": 0, "bus": None}

    def opener(port, ids):
        st["opened"] += 1
        st["bus"] = FakeBus()
        return st["bus"]

    def releaser(bus, ids):
        st["released"] += 1
        bus.frames.append(dict.fromkeys(ids, 0))
        bus.close()

    d = bd.Drive(cfg, opener=opener, releaser=releaser, holders_of=lambda port: list(held))
    return d, st


def run(d, t0, seconds, cmd=None):
    t = t0
    for _ in range(int(round(seconds / DT))):
        if cmd is not None:
            d.command(*cmd, t)
        d.tick(t, DT)
        t += DT
    return t


def test_board_is_opened_only_when_driving_and_released_when_idle():
    d, st = make()
    t = run(d, 0.0, 1.0)                     # nothing asked: never opened
    assert st["opened"] == 0 and d.state == "idle"
    t = run(d, t, 1.0, cmd=(0.5, 0, 0))      # pad held
    assert st["opened"] == 1 and d.state == "driving"
    t = run(d, t, d.ros["idle_release_s"] + 1.0)  # let go: ramps down, then releases
    assert st["released"] == 1 and d.bus is None and d.state == "idle"


def test_commands_clamped_to_ros_speed_level():
    d, st = make()
    run(d, 0.0, 2.0, cmd=(1.0, 0.0, 3.0))    # past every level, so both are clamped
    assert math.isclose(d.vel[0], d.ros["max_xy"]) and math.isclose(d.vel[2], d.ros["max_w"])
    assert d.ros["max_xy"] == CFG["speed_levels"][CFG["ros"]["speed_level"]]["xy_mps"]
    assert st["bus"].frames[-1] == dict(zip(d.ids, body_to_wheel_raw(*d.vel, CFG)))


def test_deadman_stops_without_commands():
    d, st = make()
    t = run(d, 0.0, 1.0, cmd=(0.1, 0, 0))
    assert any(st["bus"].frames[-1].values())
    t = run(d, t, d.ros["watchdog_s"] + 0.5)  # link dropped: no more cmd_vel
    assert d.vel == (0.0, 0.0, 0.0)
    assert not any(st["bus"].frames[-1].values())


def test_ramp_limits_acceleration():
    d, st = make()
    run(d, 0.0, 2 * DT, cmd=(0.1, 0, 0))
    assert 0 < d.vel[0] <= CFG["accel_mps2"] * 2 * DT + 1e-9


def test_busy_board_is_never_opened_and_holder_named():
    d, st = make(held=[(4242, "python3 scripts/drive_bridge.py serve")])
    run(d, 0.0, 1.0, cmd=(0.1, 0, 0))
    assert st["opened"] == 0 and d.state == "busy" and "4242" in d.message
    run(d, 1.0, d.ros["watchdog_s"] + 0.2)    # nobody asking any more: back to idle
    assert d.state == "idle"


def test_lost_board_stops_and_retries():
    d, st = make()
    t = run(d, 0.0, 0.5, cmd=(0.1, 0, 0))
    st["bus"].fail = True
    t = run(d, t, 0.1, cmd=(0.1, 0, 0))
    assert d.state == "error" and d.bus is None and d.vel == (0.0, 0.0, 0.0)
    t = run(d, t, bd.RETRY_OPEN_S + 0.1, cmd=(0.1, 0, 0))
    assert st["opened"] == 2 and d.state == "driving"


def test_garbage_command_is_zero():
    d, st = make()
    run(d, 0.0, 0.5, cmd=(float("nan"), "x", None))
    assert st["opened"] == 0


def test_release_on_shutdown_zeroes_and_frees():
    d, st = make()
    run(d, 0.0, 0.5, cmd=(0.1, 0, 0))
    bus = st["bus"]
    d.release()
    assert bus.closed and not any(bus.frames[-1].values())


def test_stop_once_without_board(tmp_path, capsys):
    cfg = {**CFG, "port": str(tmp_path / "nope")}
    assert bd.stop_once(cfg) == 0
    assert "nothing to stop" in capsys.readouterr().out


def test_probe_reports_the_board_and_a_returning_board_clears_the_error():
    seq = iter([("no_usb", [7, 8, 9]), ("no_power", [7, 8, 9]), ("ok", [])])
    d = bd.Drive(CFG, opener=lambda port, ids: FakeBus(), releaser=lambda bus, ids: None,
                 holders_of=lambda port: [], prober=lambda port, ids: next(seq))
    d.state, d.message = "error", "wheel board gone"
    d.probe(0.0)
    assert d.status()["board"] == "no_usb" and d.state == "error"
    d.probe(1.0)                                         # not due yet: no second probe
    assert d.board == "no_usb"
    d.probe(bd.PROBE_S)
    assert d.board == "no_power" and d.missing == [7, 8, 9]
    d.probe(2 * bd.PROBE_S)
    assert d.board == "ok" and d.state == "idle" and d.message == ""
    d.command(0.2, 0, 0, 2 * bd.PROBE_S)
    d.tick(2 * bd.PROBE_S, DT)                           # the next press drives at once
    assert d.state == "driving"


def test_probe_leaves_a_held_board_alone():
    calls = []
    d = bd.Drive(CFG, opener=lambda port, ids: FakeBus(), releaser=lambda bus, ids: None,
                 holders_of=lambda port: [(42, "handeye")], prober=lambda *a: calls.append(a))
    d.probe(0.0)
    assert d.board == "busy" and not calls


def test_estop_brakes_ignores_commands_and_holds_until_released():
    d, st = make()
    t = run(d, 0.0, 1.0, cmd=(0.3, 0, 0))                # driving
    assert d.state == "driving" and any(st["bus"].frames[-1].values())
    d.set_estop(True, t)
    t = run(d, t, 0.2, cmd=(0.3, 0, 0))                  # the pad keeps pushing: ignored
    assert d.state == "estop" and not any(st["bus"].frames[-1].values())
    assert d.vel == (0.0, 0.0, 0.0)
    t = run(d, t, d.ros["idle_release_s"] + 1.0)         # latched: held braked, never released
    assert st["released"] == 0 and d.bus is not None and d.status()["estop"] is True
    d.set_estop(False, t)
    t = run(d, t, 0.5, cmd=(0.2, 0, 0))                  # released: drives again
    assert d.state == "driving" and any(st["bus"].frames[-1].values())


def test_estop_brakes_harder_than_the_drive_ramp():
    d, st = make()
    t = run(d, 0.0, 1.0, cmd=(0.3, 0, 0))
    d.set_estop(True, t)
    d.tick(t, DT)
    one_tick = 0.3 - d.vel[0]
    assert one_tick == pytest.approx(CFG.get("estop_decel_mps2", 3.0) * DT, rel=1e-3)
    assert one_tick > CFG["accel_mps2"] * DT


def test_estop_without_the_board_never_opens_it():
    d, st = make()
    d.set_estop(True, 0.0)
    run(d, 0.0, 1.0, cmd=(0.3, 0, 0))
    assert st["opened"] == 0 and d.state == "estop"


def test_teleop_lag_is_measured_against_the_best_recent_delay():
    lag = bd.TeleopLag()
    # The laptop's clock is 2.0 s behind: every raw delay carries it, and none of it counts.
    for i in range(10):
        assert lag.stale(100.0 + i * 0.1, 2.0 + 0.01) == pytest.approx(0.0)
    assert lag.stale(101.5, 2.01 + 0.5) == pytest.approx(0.5)   # a backlogged command
    assert lag.stale(101.6, 2.01 + 0.5) > bd.TELEOP_STALE_S
    rep_ = lag.report()
    assert rep_["n"] == 12 and rep_["max_ms"] == 500 and lag.report() is None


def test_teleop_lag_forgets_an_old_best_delay():
    lag = bd.TeleopLag()
    lag.stale(0.0, 1.0)                                   # an old, very short delay
    assert lag.stale(bd.TELEOP_BASE_S + 1.0, 1.3) == pytest.approx(0.0)   # long gone: new baseline


def test_wheel_odometry_follows_the_wheels():
    """Straight ahead at 0.1 m/s (L1, the ros cap's floor) for 2 s, then stop: the
    odometry has the distance the RAMPED velocity covered, ahead and not sideways."""
    cfg = dict(CFG, ros=dict(CFG["ros"], speed_level=0))
    d, _ = make(cfg)
    t = run(d, 0.0, 2.0, cmd=(0.1, 0.0, 0.0))
    run(d, t, 1.0, cmd=(0.0, 0.0, 0.0))             # an explicit stop, not the deadman
    ramp_loss = 0.1 ** 2 / (2 * cfg["accel_mps2"])   # the 0.05 s spent getting to speed
    assert abs(d.odom.x - (0.2 - ramp_loss)) < 0.01
    assert abs(d.odom.y) < 1e-3 and abs(d.odom.yaw) < 1e-3
    assert d.odom.vel == (0.0, 0.0, 0.0) or max(map(abs, d.odom.vel)) < 1e-6


def test_wheel_odometry_turns_and_arcs():
    """A quarter turn in place, then forward: the second leg is along the new heading.
    The turn ramps up and down (alpha_dps2), so it lands within a few degrees, not on 90."""
    cfg = dict(CFG, ros=dict(CFG["ros"], speed_level=1, max_turn_dps=0))  # odometry, not the cap
    d, _ = make(cfg)
    w = math.radians(30)
    t = run(d, 0.0, (math.pi / 2) / w, cmd=(0.0, 0.0, w))
    t = run(d, t, 0.5, cmd=(0.0, 0.0, 0.0))         # stop (still holding the board)
    yaw = d.odom.yaw
    assert abs(yaw - math.pi / 2) < math.radians(3)
    x0, y0 = d.odom.x, d.odom.y
    run(d, t, 1.0, cmd=(0.1, 0.0, 0.0))
    dx, dy = d.odom.x - x0, d.odom.y - y0
    assert abs(math.atan2(dy, dx) - yaw) < math.radians(2) and math.hypot(dx, dy) > 0.08


def test_wheel_odometry_holds_through_missed_reads_and_counts_them():
    d, st = make()
    t = run(d, 0.0, 0.5, cmd=(0.1, 0.0, 0.0))
    v = d.measured
    st["bus"].read_fail = True
    t = run(d, t, 0.2, cmd=(0.1, 0.0, 0.0))
    assert d.measured == v and d.read_errors == int(round(0.2 / DT))
    assert d.state == "driving"                     # a read miss never stops the base


def test_wheel_odometry_is_still_while_released():
    d, st = make()
    t = run(d, 0.0, 0.5, cmd=(0.1, 0.0, 0.0))
    t = run(d, t, CFG["ros"]["idle_release_s"] + 1.0)
    assert d.bus is None
    x = d.odom.x
    run(d, t, 1.0)
    assert d.odom.x == x and d.odom.vel == (0.0, 0.0, 0.0)


def test_turn_cap_below_the_speed_level():
    import math
    cfg = {"speed_levels": [{"xy_mps": 0.1, "theta_dps": 30}, {"xy_mps": 0.3, "theta_dps": 90}],
           "ros": {"speed_level": 1, "max_turn_dps": 20}}
    s = bd.ros_settings(cfg)
    assert math.isclose(math.degrees(s["max_w"]), 20) and s["max_xy"] == 0.3
    cfg["ros"]["max_turn_dps"] = 0
    assert math.isclose(math.degrees(bd.ros_settings(cfg)["max_w"]), 90)


def test_ros_turn_ramp_overrides_the_robot_views():
    cfg = {"speed_levels": [{"xy_mps": 0.3, "theta_dps": 90}], "alpha_dps2": 180,
           "ros": {"speed_level": 0, "alpha_dps2": 60}}
    assert bd.ros_settings(cfg)["alpha_dps2"] == 60
    del cfg["ros"]["alpha_dps2"]
    assert bd.ros_settings(cfg)["alpha_dps2"] == 180


def test_a_turn_ramps_up_at_the_ros_alpha():
    cfg = dict(CFG, ros=dict(CFG["ros"], speed_level=2, max_turn_dps=20, alpha_dps2=60))
    d, _ = make(cfg)
    run(d, 0.0, 0.1, cmd=(0.0, 0.0, math.radians(20)))
    # 0.1 s at 60 deg/s^2 is at most 6 deg/s: still ramping, nowhere near the 20 deg/s cap
    assert 0 < math.degrees(d.vel[2]) <= 6.0 + 1e-6
    run(d, 0.1, 0.4, cmd=(0.0, 0.0, math.radians(20)))
    assert math.isclose(math.degrees(d.vel[2]), 20, abs_tol=1e-6)
