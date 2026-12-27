"""Offline tests for webui/session.py's sim/real platform split (no ROS).

The Scenarios tab is a remote process launcher on 0.0.0.0, so the rules worth
pinning are the containment ones: a real-robot scenario may only use
run_robot.sh's small flag set, and a console never starts another platform's
scenario.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "webui"))

import session as sm  # noqa: E402


def _validate(tmp_path, raw):
    path = tmp_path / f"{raw['name']}.yaml"
    return sm._validate(path, raw)


def test_platform_defaults_to_sim(tmp_path):
    s = _validate(tmp_path, {"name": "x", "run": {"scene": "primitive"}})
    assert s["platform"] == "sim"
    assert sm.launcher_argv(s, s["run"])[0].endswith("scripts/run_demo.sh")


def test_real_scenario_uses_run_robot_and_only_its_flags(tmp_path):
    s = _validate(tmp_path, {"name": "r", "platform": "real",
                             "run": {"robot_id": "robot_0", "resume": True}})
    argv = sm.launcher_argv(s, s["run"])
    assert argv[0].endswith("scripts/run_robot.sh")
    # nav + tasks on, odometry on the GPU; the people filter is off by default (session.py,
    # 2026-11-30 and the launch form 2026-12-08), so no --dynamic-seg
    assert argv[1:] == ["--robot-id", "robot_0", "--resume", "--slam-role", "all",
                        "--nav", "--odometry", "cuvslam",
                        "--keep-console"]   # nav + tasks on, odometry on the GPU; dynamic_seg off
                                            # by default since 33ac7c1 (stale tracks masked walls)
    # Defaults come from the real table: no sim keys leak into `run`.
    assert set(s["run"]) == set(sm.REAL_RUN_FLAGS)


def test_real_slam_role_is_validated(tmp_path):
    s = _validate(tmp_path, {"name": "r", "platform": "real", "run": {"slam_role": "robot"}})
    assert "--slam-role" in sm.launcher_argv(s, s["run"])
    with pytest.raises(sm.ScenarioError, match="slam-role"):
        _validate(tmp_path, {"name": "r", "platform": "real", "run": {"slam_role": "cloud"}})


@pytest.mark.parametrize("key,value", [("scene", "nvidia"), ("robots", 1),
                                       ("headless", True), ("explore", True)])
def test_real_scenario_rejects_sim_only_keys(tmp_path, key, value):
    with pytest.raises(sm.ScenarioError, match="platform 'real'"):
        _validate(tmp_path, {"name": "r", "platform": "real", "run": {key: value}})


def test_real_scenario_rejects_sim_only_override(tmp_path):
    with pytest.raises(sm.ScenarioError, match="overrides"):
        _validate(tmp_path, {"name": "r", "platform": "real", "overrides": ["headless"]})


def test_unknown_platform_rejected(tmp_path):
    with pytest.raises(sm.ScenarioError, match="platform"):
        _validate(tmp_path, {"name": "x", "platform": "mars"})


def test_every_committed_scenario_names_a_valid_platform():
    for s in sm.load_scenarios():
        assert s["status"] != "invalid", s.get("error")
        assert s["platform"] in sm.PLATFORMS


def test_console_refuses_other_platforms_scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(sm, "SESSIONS_DIR", tmp_path)
    monkeypatch.setattr(sm, "CURRENT_POINTER", tmp_path / "current.json")
    sim_console = sm.SessionManager("sim")
    with pytest.raises(sm.ScenarioError, match="platform 'real'"):
        sim_console.start("real_map_fresh")
    real_console = sm.SessionManager("real")
    with pytest.raises(sm.ScenarioError, match="platform 'sim'"):
        real_console.start("explore_fresh")
    # Refused before anything was spawned or written.
    assert not any(tmp_path.iterdir())


def test_detect_platform_env_override(monkeypatch):
    monkeypatch.setenv("SORTBOTS_PLATFORM", "real")
    assert sm.detect_platform() == "real"
    monkeypatch.setenv("SORTBOTS_PLATFORM", "bogus")
    with pytest.raises(ValueError):
        sm.detect_platform()


def test_dynamic_seg_and_policy_flags():
    assert sm.build_argv({"dynamic_seg": "model", "seg_policy": "strict"}, "sim") == [
        "--dynamic-seg", "model", "--seg-policy", "strict"]
    assert sm.build_argv({"dynamic_seg": "off", "seg_policy": "open"}, "sim") == []
    assert sm.build_argv({"dynamic_seg": "model"}, "real") == ["--dynamic-seg", "model"]
    with pytest.raises(sm.ScenarioError, match="expected one of"):
        sm.build_argv({"dynamic_seg": "oracle"}, "real")   # no simulator on hardware
    with pytest.raises(sm.ScenarioError, match="expected one of"):
        sm.build_argv({"seg_policy": "lenient"}, "sim")


def test_recon_source_flag():
    assert sm.build_argv({"recon_source": "octomap"}, "sim") == ["--recon-source", "octomap"]
    assert sm.build_argv({"recon_source": "cloud_map"}, "real") == []
    with pytest.raises(sm.ScenarioError, match="expected one of"):
        sm.build_argv({"recon_source": "splat"}, "sim")


def test_real_fleet_tasks_starts_the_auction_without_task_manager(tmp_path):
    """The real robot runs no task_manager, which also kept fleet_tasks off:
    on the gateway's board but never bidding (2026-11-14)."""
    on = _validate(tmp_path, {"name": "r", "platform": "real", "run": {"fleet_tasks": True}})
    off = _validate(tmp_path, {"name": "r", "platform": "real", "run": {}})
    assert "--fleet-tasks" in sm.build_argv(on["run"], "real")
    assert "--fleet-tasks" not in sm.build_argv(off["run"], "real")


def test_real_fleet_demo_drives_its_tasks(tmp_path):
    """The demo's robot must drive what it wins: --nav brings task_manager, and
    fleet_tasks with it. The first version (fleet_tasks alone) never moved."""
    import yaml
    from pathlib import Path
    spec = yaml.safe_load((Path(__file__).resolve().parents[1]
                           / "configs/scenarios/real_fleet_demo.yaml").read_text())
    argv = sm.build_argv(_validate(tmp_path, spec)["run"], "real")
    assert "--nav" in argv and "--localize" in argv


def test_real_nav_flag_reaches_run_robot():
    # Nav2 + the explorer + task_manager on the robot (run_robot.sh --nav): on by default since
    # 2026-11-20 (a queued task waited forever without it); nav: false turns it off.
    import session as sm
    assert "--nav" in sm.build_argv(dict(sm.REAL_RUN_DEFAULTS), "real")
    assert "--nav" in sm.build_argv(sm.config_to_run({"map": "new"}, "real"), "real")   # the launch form's runs too
    assert "--nav" not in sm.build_argv({**sm.REAL_RUN_DEFAULTS, "nav": False}, "real")


def test_real_runs_default_to_gpu_odometry_and_no_people_filter():
    # Odometry on the GPU (2026-12-02). dynamic_seg off again (2026-12-08): it masked monitors
    # and walls as "person" while driving. The launch form's runs and presets alike.
    import session as sm
    for run in (dict(sm.REAL_RUN_DEFAULTS), sm.config_to_run({"map": "new"}, "real")):
        argv = sm.build_argv(run, "real")
        assert "--dynamic-seg" not in argv
        assert argv[argv.index("--odometry") + 1] == "cuvslam"


def test_launch_form_sets_every_robot_stack_switch():
    # The form's Robot stack settings (2026-12-08) reach the launcher, through the same allowlist.
    import session as sm
    cfg = {"map": "new", "nav": False, "lean": True, "dynamic_seg": "model", "odometry": "rtabmap",
           "camera_fps": "30", "slam_role": "robot", "fleet_tasks": True}
    argv = sm.build_argv(sm.config_to_run(cfg, "real"), "real")
    assert "--nav" not in argv and "--lean" in argv and "--fleet-tasks" in argv
    assert argv[argv.index("--dynamic-seg") + 1] == "model"
    assert argv[argv.index("--camera-fps") + 1] == "30"
    assert argv[argv.index("--slam-role") + 1] == "robot"
    assert "--odometry" not in argv  # rtabmap is the launcher's own default
    assert sm.run_to_config(sm.config_to_run(cfg, "real"), "real")["config"] == {
        **cfg, "mode": "extend", "waypoints": "map", "bag": False}
    off = sm.build_argv({**sm.REAL_RUN_DEFAULTS, "dynamic_seg": "off", "odometry": "rtabmap"}, "real")
    assert "--dynamic-seg" not in off and "--odometry" not in off
    assert sm.RUN_DEFAULTS["dynamic_seg"] == "off"   # the sim keeps it opt-in


def test_real_odometry_flag():
    # rtabmap is the stock value: no flag, so every existing real run's argv is unchanged
    assert sm.build_argv({"odometry": "rtabmap"}, "real") == []
    assert sm.build_argv({"odometry": "cuvslam"}, "real") == ["--odometry", "cuvslam"]
    with pytest.raises(sm.ScenarioError):
        sm.build_argv({"odometry": "orb"}, "real")


@pytest.mark.parametrize("platform, script, extra", [
    ("real", "scripts/recording.py record --output", "--session-dir"),
    ("sim", "scripts/record_explore_bag.sh --output", None),
])
def test_record_bag_runs_the_full_recording_on_the_robot(tmp_path, monkeypatch, platform, script, extra):
    started = []

    class FakePopen:
        def __init__(self, argv, **kw):
            started.append(argv)
            self.pid = 1

    monkeypatch.setattr(sm.subprocess, "Popen", FakePopen)
    mgr = sm.SessionManager(platform)
    sub = "recording" if platform == "real" else "bag"
    mgr._session = {"platform": platform, "dir": str(tmp_path), "run": {"robot_id": "robot_0"},
                    "bag_dir": str(tmp_path / sub)}
    mgr._start_bag()
    cmd = started[0][-1]
    assert script in cmd and str(tmp_path / sub) in cmd
    assert (extra in cmd) if extra else ("recording.py" not in cmd)


def test_real_camera_fps_flag():
    # 15 is d435_real.yaml's own rate: no flag, so every older scenario's argv is unchanged
    assert sm.build_argv({"camera_fps": "15"}, "real") == []
    assert sm.build_argv({"camera_fps": "30"}, "real") == ["--camera-fps", "30"]
    assert sm.build_argv({"camera_fps": 30}, "real") == ["--camera-fps", "30"]   # bare YAML int
    with pytest.raises(sm.ScenarioError):
        sm.build_argv({"camera_fps": "60"}, "real")
    assert "--camera-fps" not in sm.build_argv(sm.REAL_RUN_DEFAULTS, "real")


def test_the_recording_scenario_records_with_nothing_else_on():
    sc = sm.get_scenario("real_map_record")
    argv = sm.launcher_argv(sc, sc["run"])
    assert "--camera-fps" not in argv      # 15: 30 fps outran the SD card (2026-12-07)
    assert "--nav" not in argv and "--dynamic-seg" not in argv
    assert sc["capture"]["bag"] is True


def test_speed_plan_is_a_sim_switch():
    assert sm.build_argv({"speed_plan": True}, "sim") == ["--speed-plan"]
    assert sm.build_argv({"speed_plan": False}, "sim") == []
    assert sm.build_argv({"speed_plan": True}, "real") == []   # not wired into run_robot.sh yet
