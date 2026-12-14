"""The second real robot (2026-12-03): the support UGV beside the worker XLeRobot, each on its
own Jetson. Which robot a console is (webui/session.py console_robot), the role a real
scenario needs, the camera-less run flags, and the consoles menu's roles. Offline, no ROS."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "webui"))

import serve  # noqa: E402
import session as sm  # noqa: E402

ROSTER = """
default: robot_0
robots:
  - id: robot_0
    role: worker
    hosts: [jetson-orin]
    spawn: {real: [0, 0, 0], nvidia: [1, 2, 0]}
  - id: robot_1
    role: support
    hosts: [orin3, ugv-orin]
    autostart: real_support_drive
    spawn: {real: [0, 0, 0]}
  - id: robot_2
    spawn: {nvidia: [3, 4, 0]}
"""


@pytest.fixture
def roster(tmp_path):
    p = tmp_path / "robots.yaml"
    p.write_text(ROSTER)
    return p


def test_console_robot_by_host(roster):
    r = sm.console_robot(roster, {"SORTBOTS_HOST": "orin3"})
    assert r == {"id": "robot_1", "role": "support", "autostart": "real_support_drive"}
    assert sm.console_robot(roster, {"SORTBOTS_HOST": "jetson-orin"})["id"] == "robot_0"


def test_console_robot_env_id_wins_over_host(roster):
    assert sm.console_robot(roster, {"SORTBOTS_HOST": "orin3", "SORTBOTS_ROBOT_ID": "robot_0"})["id"] == "robot_0"


def test_unknown_host_is_the_worker_as_before(roster):
    r = sm.console_robot(roster, {"SORTBOTS_HOST": "someone-elses-jetson"})
    assert r["id"] == "robot_0" and r["role"] == "worker" and r["autostart"] is None


def test_a_sim_only_robot_is_never_a_real_console(roster):
    assert sm.console_robot(roster, {"SORTBOTS_ROBOT_ID": "robot_2"})["id"] == "robot_0"


def test_repo_roster_names_every_real_robot():
    env = {"SORTBOTS_HOST": "orin3"}
    assert sm.console_robot(env=env)["id"] == "robot_1"
    assert sm.console_robot(env=env)["role"] == "support"
    assert sm.console_robot(env={"SORTBOTS_HOST": "jetson-orin"})["role"] == "worker"
    worker2 = sm.console_robot(env={"SORTBOTS_HOST": "worker2"})
    assert worker2["id"] == "robot_2" and worker2["role"] == "worker"


def _validate(tmp_path, raw):
    return sm._validate(tmp_path / f"{raw['name']}.yaml", raw)


SUPPORT_RUN = {"sensors": "none", "nav": False, "dynamic_seg": "off", "odometry": "rtabmap"}


def test_color_is_a_support_sensor_too(tmp_path):
    s = _validate(tmp_path, {"name": "s", "platform": "real", "role": "support",
                             "run": {**SUPPORT_RUN, "sensors": "color"}})
    argv = sm.launcher_argv(s, s["run"])
    assert argv[argv.index("--sensors") + 1] == "color" and "--nav" not in argv
    with pytest.raises(sm.ScenarioError, match="doesn't fit role"):
        _validate(tmp_path, {"name": "s", "platform": "real", "role": "worker",
                             "run": {**SUPPORT_RUN, "sensors": "color"}})


def test_support_scenario_argv_is_the_camera_less_stack(tmp_path):
    s = _validate(tmp_path, {"name": "s", "platform": "real", "role": "support",
                             "run": {**SUPPORT_RUN, "fleet": True, "fleet_tasks": True}})
    argv = sm.launcher_argv(s, s["run"])
    assert argv[0].endswith("scripts/run_robot.sh")
    assert "--sensors" in argv and argv[argv.index("--sensors") + 1] == "none"
    assert "--fleet" in argv and "--fleet-tasks" in argv
    for camera_flag in ("--nav", "--dynamic-seg", "--odometry", "--localize", "--resume"):
        assert camera_flag not in argv
    assert s["role"] == "support"


def test_worker_scenarios_keep_their_argv():
    # The stock value of the new keys emits nothing: every existing real scenario's launch is unchanged.
    assert sm.build_argv({"sensors": "camera", "fleet": False}, "real") == []


@pytest.mark.parametrize("raw,match", [
    ({"role": "support", "run": {**SUPPORT_RUN, "nav": True}}, "nav, localize and resume"),
    ({"role": "support", "run": {**SUPPORT_RUN, "sensors": "color", "localize": True}}, "no depth camera"),
    ({"role": "support", "run": {"nav": False}}, "doesn't fit role"),
    ({"role": "worker", "run": SUPPORT_RUN}, "doesn't fit role"),
    ({"role": "helper", "run": SUPPORT_RUN}, "role: expected"),
])
def test_role_and_sensors_must_agree(tmp_path, raw, match):
    with pytest.raises(sm.ScenarioError, match=match):
        _validate(tmp_path, {"name": "s", "platform": "real", **raw})


def test_role_is_real_only(tmp_path):
    with pytest.raises(sm.ScenarioError, match="only real scenarios"):
        _validate(tmp_path, {"name": "s", "role": "worker", "run": {"scene": "primitive"}})


def test_committed_support_scenarios():
    by_name = {s["name"]: s for s in sm.load_scenarios()}
    for name in ("real_support_drive", "real_support_comms"):
        s = by_name[name]
        assert s["status"] == "ready" and s["role"] == "support" and s["run"]["sensors"] == "color"
    assert by_name["real_map_fresh"]["role"] == "worker"
    assert by_name["explore_fresh"]["role"] is None


def test_real_console_refuses_the_other_roles_scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(sm, "SESSIONS_DIR", tmp_path)
    monkeypatch.setattr(sm, "CURRENT_POINTER", tmp_path / "current.json")
    monkeypatch.setenv("SORTBOTS_HOST", "orin3")
    monkeypatch.delenv("SORTBOTS_ROBOT_ID", raising=False)
    with pytest.raises(sm.ScenarioError, match="worker robot.*robot_1, a support"):
        sm.SessionManager("real").start("real_map_fresh")
    with pytest.raises(sm.ScenarioError, match="no camera"):
        sm.SessionManager("real").start(config={"map": "new"})
    assert not any(tmp_path.iterdir())


def test_consoles_carry_a_role_for_real_ones(tmp_path):
    p = tmp_path / "consoles.yaml"
    p.write_text(
        "consoles:\n"
        "  - {name: w, url: 'http://w:8081/', platform: real}\n"
        "  - {name: s, url: 'http://s:8081/', platform: real, role: support}\n"
        "  - {name: x, url: 'http://x:8081/', platform: real, role: boss}\n"
        "  - {name: sim, url: 'http://y:8081/', platform: sim, role: support}\n")
    assert [c.get("role") for c in serve._load_consoles(p)] == ["worker", "support", "worker", None]


def test_repo_consoles_list_the_support_robot():
    real = [c for c in serve._load_consoles() if c["platform"] == "real"]
    assert {c["role"] for c in real} == {"worker", "support"}


def test_webui_launch_video_follows_the_consoles_robot(monkeypatch, tmp_path):
    pytest.importorskip("launch.actions")   # ROS 2 launch; the repo's own launch/ dir shadows a bare "launch"
    import importlib.util
    spec = importlib.util.spec_from_file_location("webui_launch", REPO / "launch" / "sortbots_webui.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.delenv("SORTBOTS_ROBOT_ID", raising=False)
    monkeypatch.setenv("SORTBOTS_PLATFORM", "real")
    monkeypatch.setenv("SORTBOTS_HOST", "orin3")          # the UGV: support, with its CSI camera
    assert mod._video_settings() == (True, "/robot_1/camera/rgb")
    monkeypatch.setenv("SORTBOTS_HOST", "jetson-orin")
    assert mod._video_settings() == (True, "/robot_0/camera/rgb")
    monkeypatch.setenv("SORTBOTS_PLATFORM", "sim")
    assert mod._video_settings() == (True, "/robot_0/camera/rgb")
    # A support robot without a camera serves no video (the watchdog would only ever fail).
    roster = tmp_path / "robots.yaml"
    roster.write_text(ROSTER)
    monkeypatch.setattr(mod, "REPO_ROOT", str(tmp_path))
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs" / "robots.yaml").write_text(ROSTER)
    monkeypatch.setenv("SORTBOTS_PLATFORM", "real")
    monkeypatch.setenv("SORTBOTS_HOST", "orin3")
    assert mod._video_settings() == (False, "")


def test_mono_map_needs_the_colour_camera(tmp_path):
    s = _validate(tmp_path, {"name": "s", "platform": "real", "role": "support",
                             "run": {**SUPPORT_RUN, "sensors": "color", "mono_map": True}})
    assert "--mono-map" in sm.launcher_argv(s, s["run"])
    with pytest.raises(sm.ScenarioError, match="needs sensors: color"):
        _validate(tmp_path, {"name": "s", "platform": "real", "role": "support",
                             "run": {**SUPPORT_RUN, "mono_map": True}})
    # Off by default: no existing scenario's argv changes.
    assert sm.build_argv({"mono_map": False}, "real") == []


def test_committed_mono_map_scenario():
    s = {x["name"]: x for x in sm.load_scenarios()}["real_support_map"]
    assert s["status"] == "ready" and s["role"] == "support"
    assert s["run"]["mono_map"] is True and s["run"]["sensors"] == "color" and s["run"]["nav"] is False
