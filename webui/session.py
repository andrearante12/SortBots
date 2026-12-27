#!/usr/bin/env python3
"""Scenario loading and sim-session supervision for the dashboard.

Imported by `webui/serve.py` (which exposes it over HTTP when started with
`--control`); also runnable standalone for offline checks:

    python3 webui/session.py --list
    python3 webui/session.py --print-argv explore_resume
    python3 webui/session.py --print-argv explore_fresh --set headless=false

Pure stdlib + PyYAML, deliberately no rclpy: this module has to run in a
ROS-free environment, because `scripts/run_demo.sh` hard-refuses to start when
AMENT_PREFIX_PATH is set (and Isaac's activate_isaac.sh does the same).

WHAT THIS DOES NOT DO: it does not supervise ROS nodes itself. It shells out to
`scripts/run_demo.sh` (or, on the robot's Jetson, `scripts/run_robot.sh` — see
PLATFORMS below), which is already the project's process manager, and adds
exactly three things on top — a named preset (configs/scenarios/*.yaml), a
readable phase for the UI, and a per-run directory to collect the log.

SECURITY. serve.py binds 0.0.0.0 and is reachable from any tailnet device, so
with --control it is a remote process launcher. The containment is here:
scenario names resolve by allowlist against configs/scenarios/, and every
element of the argv handed to Popen comes from the fixed RUN_FLAGS table below,
built from typed and range-checked values. No free-text string from a request
ever reaches a shell, and Popen is always called with a list and shell=False.
Tailscale ACLs remain the actual perimeter; this is not an authenticated API.

WHY run_demo.sh EXITING IS NOT THE SESSION ENDING: run_demo.sh setsid's both
Isaac and the ROS bringup and then returns, so the process we spawn lives for
~30 seconds and exits 0 on success. Session liveness is therefore a property of
the *pipeline* (see pipeline_alive()), not of our child's pid. That is also
what lets a session survive serve.py restarting — see SessionManager._adopt().
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent

# The saved-map library's schema and listing. Deliberately ROS-free too, so
# importing it here keeps this module runnable in the same bare environment.
sys.path.insert(0, str(REPO_ROOT / "scripts"))
import maps_lib  # noqa: E402
# World layouts (configs/worlds/) — pure python + PyYAML like maps_lib, so the
# allowlist below can check a `world:` name against what actually parses.
sys.path.insert(0, str(REPO_ROOT))
from simtest import world as world_lib  # noqa: E402

SCENARIO_DIR = REPO_ROOT / "configs" / "scenarios"
# Overridable so operator_test.mjs can run against an empty dir instead of
# whatever a previous real console session left in the repo's own data/.
SESSIONS_DIR = Path(os.environ["SORTBOTS_SESSIONS_DIR"]) if os.environ.get("SORTBOTS_SESSIONS_DIR") \
    else REPO_ROOT / "data" / "sessions"
CURRENT_POINTER = SESSIONS_DIR / "current.json"
RUN_DEMO = REPO_ROOT / "scripts" / "run_demo.sh"
RUN_ROBOT = REPO_ROOT / "scripts" / "run_robot.sh"
RECORD_BAG = REPO_ROOT / "scripts" / "record_explore_bag.sh"
# A real run's "record bag" is the full recording instead: raw RGB-D and every topic, the
# graph's parameters and QoS, system load and the machine's specs (scripts/recording.py),
# so the run can be worked on offline. The sim keeps the lean explore bag: Isaac's camera
# topics at sim length would be tens of GB, and its runs are reproducible anyway.
RECORDING = REPO_ROOT / "scripts" / "recording.py"
MAPS_SH = REPO_ROOT / "scripts" / "maps.sh"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
# Stands in for `bash` wherever ROS gets sourced: plain bash with ROS on the
# host, the same bash inside the jazzy distrobox without it (Ubuntu 26.04).
# It relays SIGINT into the box, which _stop_bag's killpg depends on.
ROS_BASH = str(REPO_ROOT / "scripts" / "ros_bash.sh")

# Same prepend run_demo.sh and sortbots_webui.launch.py use: conda's init hook
# puts its bin dirs at the front of PATH even after `conda deactivate`, and
# ros2/rosbridge scripts with `#!/usr/bin/env python3` shebangs then grab the
# wrong interpreter (rclpy's compiled extension is built for the system 3.12).
SYSTEM_PATH = "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

MAX_LOG_CHUNK = 64 * 1024


# ---------------------------------------------------------------------------
# Platforms. `sim` is the desktop (Isaac Sim, scripts/run_demo.sh); `real` is
# the robot's Jetson (RealSense + RTAB-Map inside docker/jetson's container,
# scripts/run_robot.sh). A console serves exactly one platform, and every
# scenario names the one it belongs to — so the same dashboard runs on both,
# and a desktop can never be asked to start a real-robot scenario or vice versa.
# ---------------------------------------------------------------------------

PLATFORMS = ("sim", "real")

LAUNCHERS = {"sim": RUN_DEMO, "real": RUN_ROBOT}


def detect_platform() -> str:
    """SORTBOTS_PLATFORM if set, else `real` on a Jetson, else `sim`.

    The env var is not optional inside docker/jetson's container:
    /etc/nv_tegra_release lives on the L4T host and isn't visible in there,
    which is why scripts/jetson.sh sets SORTBOTS_PLATFORM=real explicitly.
    """
    env = os.environ.get("SORTBOTS_PLATFORM")
    if env:
        if env not in PLATFORMS:
            raise ValueError(f"SORTBOTS_PLATFORM must be one of {PLATFORMS}, got {env!r}")
        return env
    return "real" if Path("/etc/nv_tegra_release").exists() else "sim"


# ---------------------------------------------------------------------------
# Which robot this console is. Since there are two real robots (2026-12-03: the worker
# XLeRobot and the support UGV, each on its own Jetson), a robot's console serves only its
# own robot and only the scenarios for its role. configs/robots.yaml says which robot a host
# is (`hosts:`); scripts/jetson.sh passes the host's name in as SORTBOTS_HOST, because the
# container's own hostname is the container's. SORTBOTS_ROBOT_ID on the host wins.
# ---------------------------------------------------------------------------

ROLES = ("worker", "support")
ROBOTS_YAML = REPO_ROOT / "configs" / "robots.yaml"


def console_robot(roster_path: Path | None = None, env=None) -> dict:
    """{"id", "role", "autostart"} for this real console's robot. Falls back to the first
    robot with a `real` spawn (robot_0, the worker): a Jetson nobody has named keeps doing
    what the only real robot did before there were two."""
    env = os.environ if env is None else env
    try:
        raw = yaml.safe_load((roster_path or ROBOTS_YAML).read_text()) or {}
    except (OSError, yaml.YAMLError):
        raw = {}
    real = [r for r in raw.get("robots") or []
            if isinstance(r, dict) and "real" in (r.get("spawn") or {})]
    want, host = env.get("SORTBOTS_ROBOT_ID"), env.get("SORTBOTS_HOST")
    pick = next((r for r in real if want and r.get("id") == want), None)
    if pick is None and host:
        pick = next((r for r in real if host in (r.get("hosts") or [])), None)
    if pick is None:
        pick = real[0] if real else {"id": want or "robot_0"}
    role = pick.get("role", "worker")
    return {"id": pick["id"], "role": role if role in ROLES else "worker",
            "autostart": pick.get("autostart")}


# How much of a failed run's log failure_reason reads: the launchers' ERROR lines come at the
# end, and a stack that got far enough to log megabytes didn't fail on a missing device.
REASON_TAIL_BYTES = 16384
REASON_MAX_CHARS = 300


def failure_reason(log_path: Path) -> str | None:
    """A failed run's first `ERROR:` line in the log's tail (failure_reason_text). None when the
    log has none or can't be read."""
    try:
        with open(log_path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - REASON_TAIL_BYTES))
            return failure_reason_text(f.read().decode("utf-8", "replace"))
    except OSError:
        return None


def failure_reason_text(text: str) -> str | None:
    """The first `ERROR:` line in a log's text, with its indented continuation lines joined on
    (run_robot.sh wraps its messages: "ERROR: no RealSense D435 ... check the cable, and that" /
    "       the container was started by ..."). The hub uses it on a console's log tail too,
    for consoles older than the `reason` field."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if not line.startswith("ERROR:"):
            continue
        parts = [line[len("ERROR:"):].strip()]
        for more in lines[i + 1:]:
            if not more.startswith((" ", "\t")) or not more.strip():
                break
            parts.append(more.strip())
        joined = " ".join(x for x in parts if x)
        return joined[:REASON_MAX_CHARS] if joined else None
    return None


class ScenarioError(ValueError):
    """A scenario file, or a requested override, is not valid."""


class SessionConflict(RuntimeError):
    """A session is already running and force was not requested."""


# ---------------------------------------------------------------------------
# run: key -> argv. The ONLY place a config value becomes a command-line
# argument. Every builder validates; anything not listed here is rejected at
# load time rather than being forwarded to the shell.
# ---------------------------------------------------------------------------

def _choice(flag: str, choices: set[str]):
    def build(value):
        if value not in choices:
            raise ScenarioError(f"{flag}: expected one of {sorted(choices)}, got {value!r}")
        return [flag, str(value)]
    return build


def _int_range(flag: str, lo: int, hi: int):
    def build(value):
        try:
            n = int(value)
        except (TypeError, ValueError):
            raise ScenarioError(f"{flag}: expected an integer, got {value!r}") from None
        if not lo <= n <= hi:
            raise ScenarioError(f"{flag}: expected {lo}..{hi}, got {n}")
        return [flag, str(n)]
    return build


def _omit_at(default, build):
    """Wrap a builder so the stock value emits no flag at all — keeps the
    logged run_demo.sh argv of every pre-existing scenario unchanged."""
    def wrapped(value):
        argv = build(value)
        return [] if argv[1:] == [str(default)] else argv
    return wrapped


def _pattern(flag: str, rx: re.Pattern):
    def build(value):
        if not isinstance(value, str) or not rx.match(value):
            raise ScenarioError(f"{flag}: {value!r} does not match {rx.pattern}")
        return [flag, value]
    return build


def _switch(flag: str, when: bool):
    """Emit a bare flag when the value equals `when`, nothing otherwise.

    Covers both polarities: teleop=true -> --teleop, but chase_cam=false ->
    --no-chase-cam (and headless=false -> --no-headless).
    """
    def build(value):
        if not isinstance(value, bool):
            raise ScenarioError(f"{flag}: expected a boolean, got {value!r}")
        return [flag] if value is when else []
    return build


def _chase_cam_robots(flag: str):
    """How many robots get a cosmetic chase cam (first N in roster order).

    None/omitted -> run_demo.sh / spawn_warehouse default (every spawned
    robot). 0 is valid and equivalent to chase_cam:false / --no-chase-cam,
    but kept as its own flag so a fleet scenario can say "1" without
    fighting the boolean. Accepts int or digit-string (CLI --set).
    """
    def build(value):
        if value is None:
            return []
        # bool is a subclass of int; reject true/false before int().
        if isinstance(value, bool):
            raise ScenarioError(f"{flag}: expected an int, got {value!r}")
        try:
            n = int(value)
        except (TypeError, ValueError):
            raise ScenarioError(f"{flag}: expected an int, got {value!r}") from None
        if n < 0 or n > _MAX_ROBOTS:
            raise ScenarioError(f"{flag}: {n} out of range 0..{_MAX_ROBOTS}")
        return [flag, str(n)]
    return build


def _map_path(flag: str):
    def build(value):
        if value in (None, ""):
            return []  # run_demo.sh's own default: ~/.ros/sortbots_<robot_id>.db
        if not isinstance(value, str):
            raise ScenarioError(f"{flag}: expected a path string, got {value!r}")
        # A bare library name (`map: warehouse`) is the portable spelling — a
        # preset written by the dashboard must not bake /home/<user>/... into
        # a committed file. NAME_RX has no `/` or `.`, so it can't traverse.
        if maps_lib.NAME_RX.match(value):
            value = str(library_db_path(value))
        resolved = Path(os.path.expanduser(value)).resolve()
        # maps_lib.MAPS_DIR by reference, not a literal `REPO_ROOT/"maps"`: it
        # honours SORTBOTS_MAPS_DIR, which is how operator_test.mjs points the
        # whole chain at a temp dir outside the repo (and outside $HOME).
        allowed = (Path.home().resolve(), (REPO_ROOT / "data").resolve(),
                   maps_lib.MAPS_DIR.resolve())
        if not any(resolved == root or root in resolved.parents for root in allowed):
            raise ScenarioError(
                f"{flag}: {resolved} is outside $HOME, {REPO_ROOT / 'data'} "
                f"and {maps_lib.MAPS_DIR}"
            )
        return [flag, str(resolved)]
    return build


def _world_name(flag: str):
    """A configs/worlds/ layout, by name only. None/"" omits the flag.

    Loaded (not just name-matched) here, so a scenario naming a world that
    doesn't parse lists as `invalid` with the reason instead of failing after
    Isaac's startup. NAME_RX has no `/` or `.`, so it can't traverse.
    """
    def build(value):
        if value in (None, "", "none"):
            return []
        try:
            world_lib.load(value)
        except world_lib.WorldError as e:
            raise ScenarioError(f"{flag}: {e}") from None
        return [flag, value]
    return build


def _check_world_scene(run: dict) -> None:
    """A world is laid out for specific scenes; the NVIDIA warehouse's aisles
    don't exist in the primitive scene."""
    name = run.get("world")
    if name in (None, "", "none"):
        return
    try:
        scenes = world_lib.load(name)["scenes"]
    except world_lib.WorldError as e:
        raise ScenarioError(f"world: {e}") from None
    if run.get("scene", "nvidia") not in scenes:
        raise ScenarioError(
            f"world {name!r} is laid out for scene(s) {scenes}, not {run.get('scene')!r}")


def _robot_ids(flag: str):
    """Comma-separated robot ids, e.g. `robot_0,robot_1`. Empty/None omits
    the flag entirely — run_demo.sh then derives it from --robots against
    configs/robots.yaml's own order, same as it does when this key is left
    out of a scenario's `run:` block.
    """
    rx = re.compile(r"^[A-Za-z0-9_]+(,[A-Za-z0-9_]+)*$")

    def build(value):
        if value in (None, ""):
            return []
        if not isinstance(value, str) or not rx.match(value):
            raise ScenarioError(f"{flag}: {value!r} does not match {rx.pattern}")
        return [flag, value]
    return build


def _roster_size() -> int:
    with open(REPO_ROOT / "configs" / "robots.yaml") as f:
        return len(yaml.safe_load(f)["robots"])


# Declaration order is argv order — keep it stable so logged commands are
# comparable between runs.
_MAX_ROBOTS = _roster_size()

RUN_FLAGS = {
    "scene": _choice("--scene", {"nvidia", "primitive"}),
    "robots": _int_range("--robots", 1, _MAX_ROBOTS),
    "robot_id": _pattern("--robot-id", re.compile(r"^[A-Za-z0-9_]+$")),
    "robot_ids": _robot_ids("--robot-ids"),
    "headless": _switch("--no-headless", when=False),
    "chase_cam": _switch("--no-chase-cam", when=False),
    "chase_cam_robots": _chase_cam_robots("--chase-cam-robots"),
    # Render-cost knobs (spawn_warehouse.py --help). Capped at 4: past that
    # /clock, odom and TF drop below Nav2's 20 Hz controller in sim time.
    "render_every": _omit_at(1, _int_range("--render-every", 1, 4)),
    "lite_render": _switch("--lite-render", when=True),
    "half_res_cams": _switch("--half-res-cams", when=True),
    "teleop": _switch("--teleop", when=True),
    "localize": _switch("--localize", when=True),
    "resume": _switch("--resume", when=True),
    "explore": _switch("--explore", when=True),
    "map": _map_path("--map"),
    "world": _world_name("--world"),
    # What the magnet pick controller aims at (nodes/magnet_pick.py): `camera` is the
    # head camera's plate detections, `oracle` the simulator's ground truth (a sim-only
    # diagnostic that separates perception failures from dock/arm ones). Stock value
    # emits no flag, so every existing scenario's argv is unchanged.
    "perception": _omit_at("camera", _choice("--perception", {"camera", "oracle"})),
    # Keep movers out of the map (nodes/dynamic_segment.py + the depth filter):
    # `model` is the open-vocab detector + SAM, `oracle` Isaac's instance
    # segmentation of the world's actors (an extra annotator per camera).
    # Stock values emit no flag, like perception.
    "dynamic_seg": _omit_at("off", _choice("--dynamic-seg", {"off", "model", "oracle"})),
    "seg_policy": _omit_at("open", _choice("--seg-policy", {"open", "strict"})),
    # 3D reconstruction from RTAB-Map's OctoMap, which clears space seen through,
    # instead of the ever-growing cloud_map (nodes/recon_cloud_relay.py).
    "recon_source": _omit_at("cloud_map", _choice("--recon-source", {"cloud_map", "octomap"})),
    # Robots tell each other about the movers they see (nodes/track_share.py,
    # issue #62). On by default; false is the control arm of the tests that
    # measure what sharing buys (configs/tests/blind_corner_share.yaml).
    "share_tracks": _switch("--no-share-tracks", when=False),
    # nodes/speed_planner.py: cap Nav2's speed for where tracked movers are
    # predicted to be. Off emits no flag.
    "speed_plan": _switch("--speed-plan", when=True),
}

RUN_DEFAULTS = {
    "scene": "nvidia",
    "robots": 1,
    "robot_id": "robot_0",
    "robot_ids": None,
    "headless": True,
    "chase_cam": True,
    "chase_cam_robots": None,
    "render_every": 1,
    "lite_render": False,
    "half_res_cams": False,
    "teleop": False,
    "localize": False,
    "resume": False,
    "explore": False,
    "map": None,
    "world": None,
    "perception": "camera",
    "dynamic_seg": "off",
    "seg_policy": "open",
    "recon_source": "cloud_map",
    "share_tracks": True,
    "speed_plan": False,
}


# The real robot's launcher takes a much smaller surface: there is no scene to
# pick, no fleet to spawn, no window or chase cam to render. Sim-only keys are
# REJECTED on a `platform: real` scenario rather than ignored, for the same
# reason unknown keys are — the file should say exactly what will run.
REAL_RUN_FLAGS = {
    "robot_id": RUN_FLAGS["robot_id"],
    "localize": RUN_FLAGS["localize"],
    "resume": RUN_FLAGS["resume"],
    "map": RUN_FLAGS["map"],
    # all = map on the Jetson; robot = map on the workstation from the robot's
    # keyframe stream (tasks/slam_offload.md@6501799). Real-only: sim has no Jetson.
    "slam_role": _choice("--slam-role", {"all", "robot"}),
    # No oracle on hardware: there is no simulator to ask.
    "dynamic_seg": _omit_at("off", _choice("--dynamic-seg", {"off", "model", "query"})),
    "seg_policy": RUN_FLAGS["seg_policy"],
    "recon_source": RUN_FLAGS["recon_source"],
    # Nav2 + the explorer (run_robot.sh --nav): the Explore button on the real robot.
    "nav": _switch("--nav", when=True),
    # What tracks the camera: rtabmap = rgbd_odometry on the CPU, cuvslam = the Jetson's GPU
    # (nodes/gpu_odometry.py + the host's scripts/cuvslam_server.py, jetson.sh vo start).
    "odometry": _omit_at("rtabmap", _choice("--odometry", {"rtabmap", "cuvslam"})),
    # The D435's frame rate (configs/sensors/d435_real.yaml is 15, cut for CPU with Nav2 up).
    # 30 halves the turn between frames for odometry and loop matching, and doubles the bag:
    # the recording scenario (real_map_record) asks for it with nav and the segmenter off.
    # YAML reads a bare 30 as an int, the launch form sends "30": both are the same rate.
    "camera_fps": _omit_at("15", lambda v, b=_choice("--camera-fps", {"15", "30"}): b(str(v))),
    # The fleet auction without --nav (scripts/run_robot.sh --fleet-tasks): the robot
    # bids and the gateway's board shows it win; nothing drives the task. --nav runs
    # fleet_tasks anyway, beside task_manager.
    "fleet_tasks": _switch("--fleet-tasks", when=True),
    # The CPU to SLAM (run_robot.sh --lean): no page-only nodes, no task_manager. Mapping runs.
    "lean": _switch("--lean", when=True),
    # camera = the D435 stack (RTAB-Map, obstacles, Nav2 if asked); none = the support
    # robot's depth-less one (launch/sortbots_support.launch.py): base driver, wheel
    # odometry as the pose, IMU, fleet link; color = that plus its CSI colour camera on
    # /<id>/camera/rgb (nodes/csi_camera.py, 2026-12-04). run_robot.sh rejects nav/localize
    # without the D435.
    "sensors": _omit_at("camera", _choice("--sensors", {"camera", "color", "none"})),
    # The mesh heartbeat (nodes/fleet_radio.py) without the auction: a robot other robots
    # can see, for comms tests. --fleet-tasks brings it anyway.
    "fleet": _switch("--fleet", when=True),
    # The support robot's monocular mapping prototype (sensors: color only): estimated depth
    # from its colour camera (nodes/mono_depth.py) into RTAB-Map, motion from the wheels.
    "mono_map": _switch("--mono-map", when=True),
}

# dynamic_seg on by default on the robot (2026-11-20): every run, the launch form's included,
# keeps people out of the map. Needs the host's model server (scripts/jetson.sh seg start,
# which `jetson.sh console` runs too); a run that says dynamic_seg: off skips it.
# seg_policy stays open (the newest mask, up to 0.3 s old: ~85% of a walking person blanked,
# measured live 2026-11-20). strict was tried the same day and stalled mapping: each depth frame
# waits for its own mask, so depth_static came ~1 s late, at 1.5 Hz under the Orin's load, and
# RTAB-Map's approx sync (queue 10, ~0.7 s of rgb) never paired it: "Did not receive data since
# 5 seconds". strict needs a longer sync queue and CPU headroom first.
# nav on by default too (2026-11-20): Nav2, the explorer (not autostarted) and task_manager, so
# click-to-go and queued tasks just work; a task queued on a run without it waited forever. It's
# real CPU on the Orin next to RTAB-Map: a run that says nav: false leaves it off.
# dynamic_seg OFF by default again (2026-11-30): with it on, the Orin ran at load 15-18 on 6
# cores (467% of 600% CPU), and Nav2 starved: the control loop missed its rate, the collision
# monitor stopped the base on a late obstacle cloud, the controller "failed to make progress"
# and the BT ran recoveries on a robot with a good path. Off: load ~11, 413%. Nav2 doesn't use
# it (its obstacles are obstacle_cloud's); what it buys is people kept out of the map. A run
# that says dynamic_seg: model still turns it on (real_map_dynseg).
# dynamic_seg ON again, with odometry on the GPU (2026-12-02): rgbd_odometry was 46% of a core
# against gpu_odometry's ~18% (node + host server) on the same frames (docs/real-robot.md, GPU
# odometry), the CPU the detector needs. Benched on a rendered drive only, with the camera
# unplugged: the launch form's Odometry -> CPU is the previous setup if it doesn't
# hold up on the D435. run_robot.sh falls back to rgbd_odometry when the host's cuvslam server
# is down, so a missing server costs the GPU, not the odometry.
# dynamic_seg OFF by default again (2026-12-08): live in real_explore it took the load from 5 to
# 12 and, while driving, masked monitors and walls as "person" with 0 detections (stale tracks
# kept alive by motion/conflict blobs), deleting static structure from SLAM's depth. Fixed in
# nodes/seg_tracks.py (class_confirm_s) but not yet checked on a bag; on again once it is. The
# launch form's People filter turns it on per run.
REAL_RUN_DEFAULTS = {key: RUN_DEFAULTS.get(key) for key in REAL_RUN_FLAGS} | {
    "slam_role": "all", "nav": True, "dynamic_seg": "off", "odometry": "cuvslam", "fleet_tasks": False,
    "sensors": "camera", "fleet": False, "mono_map": False, "camera_fps": "15", "lean": False}

PLATFORM_FLAGS = {"sim": RUN_FLAGS, "real": REAL_RUN_FLAGS}

# `run:` keys that the SESSION acts on rather than the launcher: build_argv
# never sees them (it only walks PLATFORM_FLAGS), but they are validated and
# stored with the run like any other key, so a preset can carry them.
#   waypoints: map  = load the library map's own waypoints (if it has any)
#              keep = leave the dashboard's working set as it is
#              none = start with no waypoints
#   demo: true      = once every robot is up, the operator view runs the task
#                     demo (configs/demo_tasks.yaml) by itself
WAYPOINT_POLICIES = ("map", "keep", "none")
SESSION_KEYS = {"waypoints", "demo"}


def library_db_path(name: str) -> Path:
    """maps/<name>/map.db for a library entry, by name only."""
    if not maps_lib.NAME_RX.match(str(name)):
        raise ScenarioError(f"map: {name!r} is not a library map name")
    return maps_lib.MAPS_DIR / name / "map.db"


def _check_session_keys(run: dict) -> None:
    if not isinstance(run.get("demo", False), bool):
        raise ScenarioError(f"demo: expected true or false, got {run['demo']!r}")
    if run.get("waypoints", "map") not in WAYPOINT_POLICIES:
        raise ScenarioError(
            f"waypoints: expected one of {list(WAYPOINT_POLICIES)}, got {run['waypoints']!r}")
PLATFORM_DEFAULTS = {"sim": RUN_DEFAULTS, "real": REAL_RUN_DEFAULTS}


def build_argv(run: dict, platform: str = "sim") -> list[str]:
    """Turn a validated `run:` mapping into the platform launcher's arguments."""
    run = dict(run)
    # chase_cam and chase_cam_robots both resolve to run_demo.sh's single
    # CHASE_CAM_ARGS variable, where the LAST flag on the line wins. RUN_FLAGS
    # order emits --no-chase-cam first, so a scenario carrying chase_cam:false
    # AND a chase_cam_robots count silently got its chase cams back — the
    # count overwrote the "off". Let the boolean be authoritative instead:
    # off means off, whatever the count says. This is what lets a scenario
    # keep "how many when enabled" alongside an off-by-default toggle.
    if run.get("chase_cam") is False:
        run.pop("chase_cam_robots", None)
    argv: list[str] = []
    for key, builder in PLATFORM_FLAGS[platform].items():
        if key in run:
            argv.extend(builder(run[key]))
    return argv


def launcher_argv(scenario: dict, run: dict) -> list[str]:
    """The full command a scenario starts: launcher + flags + --keep-console."""
    platform = scenario["platform"]
    return [str(LAUNCHERS[platform]), *build_argv(run, platform), "--keep-console"]


# ---------------------------------------------------------------------------
# Scenario files
# ---------------------------------------------------------------------------

VALID_STATUS = {"ready", "planned"}


def _validate(path: Path, raw: dict) -> dict:
    if not isinstance(raw, dict):
        raise ScenarioError("file must contain a YAML mapping")

    name = raw.get("name")
    if name != path.stem:
        raise ScenarioError(f"name: {name!r} must equal the filename stem {path.stem!r}")

    status = raw.get("status", "ready")
    if status not in VALID_STATUS:
        raise ScenarioError(f"status: expected one of {sorted(VALID_STATUS)}, got {status!r}")

    platform = raw.get("platform", "sim")
    if platform not in PLATFORMS:
        raise ScenarioError(f"platform: expected one of {list(PLATFORMS)}, got {platform!r}")
    flags = PLATFORM_FLAGS[platform]

    run = raw.get("run") or {}
    if not isinstance(run, dict):
        raise ScenarioError("run: must be a mapping")
    unknown = sorted(set(run) - set(flags) - SESSION_KEYS)
    if unknown:
        raise ScenarioError(
            f"run: unknown key(s) {unknown} for platform {platform!r} — "
            f"allowed: {sorted(set(flags) | SESSION_KEYS)}")
    # SESSION_KEYS are not defaulted in: absent means the default policy
    # (run.get("waypoints", "map")), and `run` stays exactly the launcher's
    # keys for any preset that doesn't use them.
    merged = {**PLATFORM_DEFAULTS[platform], **run}
    build_argv(merged, platform)  # type/range check now, not at launch time
    _check_session_keys(merged)
    _check_world_scene(merged)
    if merged["localize"] and merged["resume"]:
        raise ScenarioError("run: localize and resume are mutually exclusive")

    overrides = raw.get("overrides") or []
    if not isinstance(overrides, list):
        raise ScenarioError("overrides: must be a list of run keys")
    bad = sorted(set(overrides) - set(flags))
    if bad:
        raise ScenarioError(f"overrides: unknown run key(s) {bad}")

    capture = raw.get("capture") or {}
    if not isinstance(capture, dict) or not isinstance(capture.get("bag", False), bool):
        raise ScenarioError("capture: must be a mapping with a boolean `bag`")

    # Which real robots may run it (console_robot's role). Every real scenario before the
    # support robot was the worker's, so that is the default.
    role = raw.get("role", "worker")
    if role not in ROLES:
        raise ScenarioError(f"role: expected one of {list(ROLES)}, got {role!r}")
    if platform != "real" and "role" in raw:
        raise ScenarioError("role: only real scenarios have one (it picks the robot)")
    if platform == "real":
        depth_less = merged.get("sensors") in ("none", "color")
        if depth_less and (merged.get("nav") or merged["localize"] or merged["resume"]):
            raise ScenarioError(f"run: sensors: {merged.get('sensors')} has no depth camera, so no "
                                "map or Nav2 — nav, localize and resume must be false")
        if merged.get("mono_map") and merged.get("sensors") != "color":
            raise ScenarioError("run: mono_map maps from the colour camera: it needs sensors: color")
        if depth_less != (role == "support"):
            # Not a rule of nature, just today's robots: the worker has the D435 and the
            # support robot doesn't. Caught here so a card can't offer what can't run.
            raise ScenarioError(f"run: sensors: {merged.get('sensors')} doesn't fit role: {role} "
                                "(the support robot has no depth camera yet; the worker has one)")

    return {
        "name": name,
        "title": raw.get("title") or name,
        "description": (raw.get("description") or "").strip(),
        "status": status,
        "platform": platform,
        "role": role if platform == "real" else None,
        "origin": raw.get("origin") or "file",
        "run": merged,
        "overrides": list(overrides),
        "capture": {"bag": bool(capture.get("bag", False))},
    }


def load_scenarios() -> list[dict]:
    """Parse configs/scenarios/*.yaml.

    A file that fails validation is returned with status "invalid" and an
    `error` string rather than being dropped — a silently missing scenario is
    much harder to debug than a card that says why it won't load.
    """
    return [_load_one(path) for path in sorted(SCENARIO_DIR.glob("*.yaml"))]


def _load_one(path: Path) -> dict:
    """One scenario file, validated: or the `invalid` card that says why not."""
    try:
        with open(path) as f:
            return _validate(path, yaml.safe_load(f))
    except (ScenarioError, yaml.YAMLError, OSError) as exc:
        return {
            "name": path.stem,
            "title": path.stem,
            "description": "",
            "status": "invalid",
            "platform": None,
            "run": {},
            "overrides": [],
            "capture": {"bag": False},
            "error": f"{path.name}: {exc}",
        }


def get_scenario(name: str) -> dict:
    # A scenario's name must equal its file's stem (_validate enforces it), so the one
    # wanted can be read directly. Scanning every file here made resolving a single
    # test case cost a parse of ALL the scenarios, and listing the Tests tab quadratic
    # in the number of tests (0.9 s for a dozen, pure-python YAML).
    if isinstance(name, str) and re.fullmatch(r"[A-Za-z0-9_-]+", name):
        path = SCENARIO_DIR / f"{name}.yaml"
        if path.is_file():
            return _load_one(path)
    raise ScenarioError(f"no such scenario: {name!r}")


def apply_overrides(scenario: dict, overrides: dict | None) -> dict:
    """Merge request-supplied overrides over the scenario's `run:` defaults.

    Only keys the scenario itself lists under `overrides:` are accepted, and
    each value is coerced to the type of the scenario's own default — so a
    request can change a documented knob but can never introduce a new one.
    """
    run = dict(scenario["run"])
    if not overrides:
        return run
    allowed = set(scenario["overrides"])
    for key, value in overrides.items():
        if key not in allowed:
            raise ScenarioError(f"override {key!r} is not offered by scenario {scenario['name']!r}")
        # Coerce from the scenario's own typed default when present, else the
        # RUN_DEFAULTS type. chase_cam_robots defaults to None in RUN_DEFAULTS
        # but scenarios that expose it set an int — use that so CLI --set
        # strings and form values become ints before build_argv.
        default = run[key] if key in run else PLATFORM_DEFAULTS[scenario["platform"]][key]
        if isinstance(default, bool):
            if isinstance(value, str):
                value = value.lower() == "true"
            run[key] = bool(value)
        elif isinstance(default, int) and not isinstance(default, bool):
            run[key] = int(value)
        else:
            run[key] = value
    build_argv(run, scenario["platform"])  # re-validate the merged result
    _check_world_scene(run)
    if run["localize"] and run["resume"]:
        raise ScenarioError("localize and resume are mutually exclusive")
    return run


# ---------------------------------------------------------------------------
# Launch form: settings <-> run
# ---------------------------------------------------------------------------
#
# The Scenarios tab's form speaks in SETTINGS (environment, map, mode, robots,
# waypoints, ...), never in paths or flags. config_to_run is the one place
# those become a `run:` mapping, which then goes through exactly the same
# build_argv allowlist as a preset file — so the form widens what is easy to
# ask for, not what can be launched.
#
#   map:  "new"     -> empty map (no --resume/--localize, no --map)
#         "working" -> the working DB ~/.ros/sortbots_<id>.db
#         <name>    -> a library entry, by name only (never a path)
#   mode: "extend"  -> --resume   (keep mapping)
#         "readonly"-> --localize (Mem/IncrementalMemory=false)

CONFIG_SIM_KEYS = {"scene", "robots", "map", "mode", "explore", "waypoints",
                   "headless", "chase_cam", "chase_cam_robots", "teleop", "bag", "demo",
                   "render_every", "lite_render", "half_res_cams", "world"}
# The robot stack's switches (2026-12-08): the launch form turns each on or off. Same names as the
# run keys, and the same allowlist (REAL_RUN_FLAGS via build_argv) checks the values. The form
# shows the switches the robot's own console lists, so a robot with other switches shows others.
REAL_STACK_KEYS = ("nav", "dynamic_seg", "lean", "odometry", "camera_fps", "slam_role", "fleet_tasks")
REAL_STACK_BOOLS = {"nav", "lean", "fleet_tasks"}
CONFIG_REAL_KEYS = {"map", "mode", "waypoints", "bag", "demo", *REAL_STACK_KEYS}
CONFIG_KEYS = {"sim": CONFIG_SIM_KEYS, "real": CONFIG_REAL_KEYS}
CONFIG_DEFAULTS = {
    "scene": "nvidia", "robots": 1, "map": "new", "mode": "extend",
    "explore": True, "waypoints": "map", "headless": True, "chase_cam": False,
    "chase_cam_robots": 1, "teleop": False, "bag": False, "demo": False,
    "render_every": 1, "lite_render": False, "half_res_cams": False, "world": "none",
} | {k: REAL_RUN_DEFAULTS[k] for k in REAL_STACK_KEYS}
MODES = ("extend", "readonly")


def working_db_path(robot_id: str = "robot_0") -> Path:
    # Same default run_demo.sh/run_robot.sh use when no --map is given.
    return Path.home() / ".ros" / f"sortbots_{robot_id}.db"


def _as_bool(value) -> bool:
    if isinstance(value, str):
        return value.lower() in ("true", "1", "yes", "on")
    return bool(value)


def config_to_run(config: dict, platform: str = "sim") -> dict:
    """Form settings -> a validated `run:` mapping (raises ScenarioError)."""
    if platform not in PLATFORMS:
        raise ScenarioError(f"unknown platform {platform!r}")
    if not isinstance(config, dict):
        raise ScenarioError("config must be an object")
    unknown = sorted(set(config) - CONFIG_KEYS[platform])
    if unknown:
        raise ScenarioError(
            f"unknown setting(s) {unknown} for platform {platform!r} — "
            f"allowed: {sorted(CONFIG_KEYS[platform])}")
    cfg = {k: v for k, v in CONFIG_DEFAULTS.items() if k in CONFIG_KEYS[platform]}
    cfg.update(config)

    run = dict(PLATFORM_DEFAULTS[platform])
    mode = cfg["mode"]
    if mode not in MODES:
        raise ScenarioError(f"mode: expected one of {list(MODES)}, got {mode!r}")
    where = str(cfg["map"])
    if where == "new":
        run.update(resume=False, localize=False, map=None)
    else:
        run.update(resume=mode == "extend", localize=mode == "readonly")
        if where == "working":
            run["map"] = None
            db = working_db_path(run.get("robot_id") or "robot_0")
            if not db.exists():
                raise ScenarioError(
                    f"no working map yet ({db}) — pick a saved map or start a new one")
        else:
            try:
                manifest = maps_lib.read_manifest(where)
            except maps_lib.MapError as exc:
                raise ScenarioError(f"map: {exc}") from None
            if manifest.get("db_state") != "complete":
                raise ScenarioError(
                    f"map {where!r} can't be loaded: pose graph is {manifest.get('db_state')}")
            run["map"] = str(library_db_path(where))

    if platform == "sim":
        run["scene"] = cfg["scene"]
        run["robots"] = int(cfg["robots"])
        run["explore"] = _as_bool(cfg["explore"])
        run["headless"] = _as_bool(cfg["headless"])
        run["chase_cam"] = _as_bool(cfg["chase_cam"])
        run["teleop"] = _as_bool(cfg["teleop"])
        # Range-checked by build_argv below (1..4), like every other key.
        run["render_every"] = cfg["render_every"]
        run["lite_render"] = _as_bool(cfg["lite_render"])
        run["half_res_cams"] = _as_bool(cfg["half_res_cams"])
        if run["chase_cam"]:
            run["chase_cam_robots"] = int(cfg["chase_cam_robots"])
        run["world"] = None if cfg["world"] in (None, "", "none") else str(cfg["world"])
        _check_world_scene(run)
    else:
        for k in REAL_STACK_KEYS:
            run[k] = _as_bool(cfg[k]) if k in REAL_STACK_BOOLS else str(cfg[k])
    run["waypoints"] = cfg["waypoints"]
    if _as_bool(cfg["demo"]):
        run["demo"] = True  # absent otherwise, like every preset that doesn't use it
    _check_session_keys(run)
    build_argv(run, platform)  # the allowlist: type, range, choice, path containment
    return run


def run_to_config(run: dict, platform: str = "sim", bag: bool = False) -> dict:
    """A preset's `run:` -> form settings, for Quick start.

    Returns {"config": {...}} or {"config": None, "reason": "..."} when the
    run can't be expressed in the form (a map path outside the library, say)
    — the form says so rather than silently launching something else.
    """
    cfg = {}
    m = run.get("map")
    if m:
        name = maps_lib.map_name_for_path(m) if "/" in str(m) else str(m)
        if not name:
            return {"config": None, "reason": f"map {m} is not in the maps/ library"}
        cfg["map"] = name
    else:
        cfg["map"] = "working" if (run.get("resume") or run.get("localize")) else "new"
    if cfg["map"] != "new" and not (run.get("resume") or run.get("localize")):
        return {"config": None, "reason": "loads a map without --resume or --localize"}
    cfg["mode"] = "readonly" if run.get("localize") else "extend"
    cfg["waypoints"] = run.get("waypoints", "map")
    cfg["bag"] = bool(bag)
    if run.get("demo"):
        cfg["demo"] = True
    if platform == "sim":
        cfg["scene"] = run.get("scene", "nvidia")
        cfg["robots"] = int(run.get("robots") or 1)
        for key in ("explore", "headless", "chase_cam", "teleop", "lite_render",
                    "half_res_cams"):
            cfg[key] = bool(run.get(key, RUN_DEFAULTS[key]))
        cfg["render_every"] = int(run.get("render_every") or 1)
        cfg["chase_cam_robots"] = int(run.get("chase_cam_robots") or 1)
        cfg["world"] = run.get("world") or "none"
    else:
        for k in REAL_STACK_KEYS:
            v = run.get(k, REAL_RUN_DEFAULTS[k])
            cfg[k] = bool(v) if k in REAL_STACK_BOOLS else str(v)
    return {"config": cfg}


def describe_config(cfg: dict, platform: str = "sim") -> str:
    """One-line human summary, shown under the form and in the session pane."""
    full = {**CONFIG_DEFAULTS, **cfg}
    where = {"new": "new map", "working": "working map"}.get(full["map"], full["map"])
    bits = []
    if platform == "sim":
        bits.append({"nvidia": "NVIDIA warehouse", "primitive": "primitive scene"}.get(
            full["scene"], full["scene"]))
        n = int(full["robots"])
        bits.append(f"{n} robot{'s' if n != 1 else ''}")
    bits.append(where if full["map"] == "new"
                else f"{where} ({'read-only' if full['mode'] == 'readonly' else 'extend'})")
    if platform == "sim":
        bits.append("exploring from start" if _as_bool(full["explore"]) else "explorer idle")
        # Render-cost knobs change what the run costs, not what it does —
        # only worth a word when they're off their stock values.
        if int(full["render_every"]) != 1:
            bits.append(f"render every {int(full['render_every'])}")
        if _as_bool(full["lite_render"]):
            bits.append("lite render")
        if _as_bool(full["half_res_cams"]):
            bits.append("half-res cameras")
        if full.get("world") not in (None, "", "none"):
            bits.append(f"world: {full['world']}")
    # Waypoints are an Advanced setting: only mention a non-default choice
    # (the default is the map's own set: a saved map's, none for a new map,
    # the current set for the working map — see _apply_waypoint_policy).
    default_wp = {"new": "none", "working": "keep"}.get(full["map"], "map")
    # "map" on a new/working map IS that default (a preset that never says).
    if full["waypoints"] not in (default_wp, "map"):
        bits.append({"map": "map's waypoints", "keep": "current waypoints",
                     "none": "no waypoints"}[full["waypoints"]])
    if platform == "real":
        bits.append("navigation" if _as_bool(full["nav"]) else "no navigation")
        seg = str(full["dynamic_seg"])
        if seg != "off":
            bits.append({"model": "people filter", "query": "table finder"}.get(seg, seg))
        if _as_bool(full["lean"]):
            bits.append("lean")
        if str(full["odometry"]) == "rtabmap":
            bits.append("CPU odometry")
        if str(full["camera_fps"]) != "15":
            bits.append(f"camera {full['camera_fps']} fps")
        if str(full["slam_role"]) == "robot":
            bits.append("SLAM on the workstation")
        if _as_bool(full["fleet_tasks"]):
            bits.append("fleet auction")
    if _as_bool(full["demo"]):
        bits.append("runs the task demo")
    return " · ".join(bits)


def preview_config(config: dict, platform: str = "sim") -> dict:
    """What a form config would launch, without launching it."""
    run = config_to_run(config, platform)
    argv = [str(LAUNCHERS[platform]), *build_argv(run, platform), "--keep-console"]
    return {"argv": argv, "command": shlex.join(argv),
            "summary": describe_config(config, platform)}


def write_preset(name: str, config: dict, platform: str = "sim", *, title: str | None = None,
                 description: str | None = None, overwrite: bool = False) -> dict:
    """Save a form config as configs/scenarios/<name>.yaml (a Quick start entry).

    Validated by the SAME _validate a hand-written file goes through, on a
    temp file, before it replaces anything. Only presets the dashboard wrote
    (origin: dashboard) can be overwritten — a hand-written preset carries
    comments and intent that a form round-trip would silently discard.
    """
    if not maps_lib.NAME_RX.match(str(name)):
        raise ScenarioError(f"preset name {name!r} must match {maps_lib.NAME_RX.pattern}")
    run = config_to_run(config, platform)
    # Portable: a library map is stored by name, never as /home/<user>/... .
    if run.get("map"):
        run["map"] = maps_lib.map_name_for_path(run["map"]) or run["map"]
    run = {k: v for k, v in run.items() if v is not None}
    path = SCENARIO_DIR / f"{name}.yaml"
    if path.exists():
        existing = yaml.safe_load(path.read_text()) or {}
        if existing.get("origin") != "dashboard":
            raise ScenarioError(f"{path.name} is a hand-written preset — pick another name")
        if not overwrite:
            raise ScenarioError(f"a preset named {name!r} already exists")
    doc = {
        "name": name,
        "title": (title or name).strip()[:120],
        "description": (description or describe_config(config, platform)).strip()[:1000],
        "status": "ready",
        "platform": platform,
        "origin": "dashboard",
        "run": run,
        "overrides": [],
        "capture": {"bag": _as_bool(config.get("bag", False))},
    }
    header = ("# Saved from the dashboard's launch form (origin: dashboard).\n"
              "# A Quick start preset: picking it fills the form in. See\n"
              "# configs/scenarios/explore_fresh.yaml for the schema.\n")
    tmp = path.with_suffix(".yaml.tmp")
    tmp.write_text(header + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True, width=100))
    try:
        _validate(path, yaml.safe_load(tmp.read_text()))
        tmp.replace(path)
    finally:
        if tmp.exists():
            tmp.unlink()
    return get_scenario(name)


# ---------------------------------------------------------------------------
# Environment + liveness
# ---------------------------------------------------------------------------

_ROS_ENV_KEYS = (
    "AMENT_PREFIX_PATH", "AMENT_CURRENT_PREFIX", "ROS_DISTRO", "ROS_VERSION",
    "ROS_PYTHON_VERSION", "RMW_IMPLEMENTATION", "LD_LIBRARY_PATH", "PYTHONPATH",
    "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH",
)


def _domain() -> int:
    """The caller's ROS_DOMAIN_ID (default 0), validated before it reaches a shell."""
    try:
        return max(0, min(232, int(os.environ.get("ROS_DOMAIN_ID", "0"))))
    except ValueError:
        return 0


def clean_env() -> dict:
    """A ROS-free environment for spawning run_demo.sh.

    run_demo.sh exits 1 if AMENT_PREFIX_PATH is set, and activate_isaac.sh does
    the same, because Isaac's venv and system ROS 2 must never share a shell.
    scripts/run_console.sh already starts serve.py from a clean shell, so this
    is belt-and-braces — it keeps the control API working even when serve.py
    was started some other way (e.g. from a ros2 launch).
    """
    env = {
        k: v for k, v in os.environ.items()
        if k not in _ROS_ENV_KEYS and not k.startswith(("AMENT_", "COLCON_"))
    }
    env["PATH"] = SYSTEM_PATH + ":" + env.get("PATH", "")
    return env


def save_map_blocking(name: str, *, robot_id: str = "robot_0",
                      title: str | None = None, description: str | None = None,
                      timeout: float = 300.0) -> dict:
    """Run `scripts/maps.sh save NAME` and return its resulting manifest.

    Blocking on purpose: the caller is serve.py's POST handler, and the answer
    the dashboard needs ("did the pose graph make it in, or is it pending?") is
    only knowable once the save has finished.

    maps.sh needs system ROS 2 SOURCED — the exact opposite of run_demo.sh,
    which exits 1 when AMENT_PREFIX_PATH is set. clean_env() strips ROS for
    run_demo.sh's sake, so re-source it inside a dedicated `bash -c`, and
    prepend SYSTEM_PATH so `ros2` and map_saver_cli don't get conda's python3.

    CONTAINMENT: same story as build_argv's. `name` and `robot_id` are matched
    against maps_lib.NAME_RX / a fixed pattern BEFORE they are interpolated,
    and every interpolated value is shlex.quote'd; free text (title,
    description) never reaches the shell unquoted. SORTBOTS_MAPS_DIR passes
    through clean_env(), which is what lets a test point this at a temp dir.
    """
    if not maps_lib.NAME_RX.match(str(name)):
        raise maps_lib.MapError(
            f"map name {name!r} does not match {maps_lib.NAME_RX.pattern}")
    if not re.match(r"^[A-Za-z0-9_]+$", str(robot_id)):
        raise maps_lib.MapError(f"robot_id {robot_id!r} is not a bare identifier")

    extra = ""
    if title:
        extra += f" --title {shlex.quote(str(title))}"
    if description:
        extra += f" --description {shlex.quote(str(description))}"

    cmd = (
        f"source {shlex.quote(ROS_SETUP)}; "
        f"export PATH={shlex.quote(SYSTEM_PATH)}:\"$PATH\"; "
        f"export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID={_domain()}; "
        f"exec {shlex.quote(str(MAPS_SH))} save {shlex.quote(name)} "
        f"--robot-id {shlex.quote(robot_id)}{extra}"
    )
    try:
        proc = subprocess.run(
            [ROS_BASH, "-c", cmd], cwd=str(REPO_ROOT), env=clean_env(),
            capture_output=True, text=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired as e:
        raise maps_lib.MapError(f"maps.sh save timed out after {timeout:.0f}s") from e

    # Exit 5 is maps.sh's "saved, but db_state is pending" — a partial success
    # the UI reports rather than an error (see its header's exit-code table).
    if proc.returncode not in (0, 5):
        detail = (proc.stderr or proc.stdout or "").strip().splitlines()
        raise maps_lib.MapError(
            f"maps.sh save exited {proc.returncode}: "
            f"{detail[-1] if detail else 'no output'}"
        )
    manifest = maps_lib.read_manifest(name)
    manifest["log"] = (proc.stdout or "") + (proc.stderr or "")
    return manifest


def _ros_service_call(service: str, srv_type: str, request: str, *,
                      timeout: float = 60.0) -> str:
    """`ros2 service call` in a dedicated sourced subshell; returns its stdout.

    Same shape as save_map_blocking's shell (system ROS 2 re-sourced because
    clean_env() strips it, SYSTEM_PATH prepended so ros2 doesn't get conda's
    python3). Callers pass only strings they built from validated pieces.
    """
    cmd = (
        f"source {shlex.quote(ROS_SETUP)}; "
        f"export PATH={shlex.quote(SYSTEM_PATH)}:\"$PATH\"; "
        f"export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID={_domain()}; "
        f"exec ros2 service call {shlex.quote(service)} {shlex.quote(srv_type)} "
        f"{shlex.quote(request)}"
    )
    try:
        proc = subprocess.run(
            [ROS_BASH, "-c", cmd], cwd=str(REPO_ROOT), env=clean_env(),
            capture_output=True, text=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired as e:
        raise maps_lib.MapError(f"{service} timed out after {timeout:.0f}s") from e
    out = (proc.stdout or "") + (proc.stderr or "")
    if proc.returncode != 0 or "response" not in out.lower():
        tail = out.strip().splitlines()
        raise maps_lib.MapError(
            f"{service} failed: {tail[-1] if tail else 'no output'} "
            f"(is the stack up?)")
    return out


def _publish_recon_reset(rid: str) -> None:
    """Tell recon_cloud_relay/merge to drop their cached cloud (see their docs).

    RTAB-Map publishes nothing for an emptied map, so the dashboard's 3D view
    would otherwise keep the pre-clear cloud indefinitely.
    """
    cmd = (
        f"source {shlex.quote(ROS_SETUP)}; "
        f"export PATH={shlex.quote(SYSTEM_PATH)}:\"$PATH\"; "
        f"export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID={_domain()}; "
        f"exec ros2 topic pub --once -w 1 /{rid}/recon_reset std_msgs/msg/String "
        f"{shlex.quote('{data: clear}')}"
    )
    try:
        proc = subprocess.run([ROS_BASH, "-c", cmd], cwd=str(REPO_ROOT), env=clean_env(),
                              capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired as e:
        raise maps_lib.MapError("recon_reset timed out (is recon_cloud_relay up?)") from e
    if proc.returncode != 0:
        raise maps_lib.MapError(
            f"recon_reset failed: {(proc.stderr or proc.stdout).strip()[-120:]}")


def _check_robot_id(robot_id) -> str:
    if not re.match(r"^[A-Za-z0-9_]+$", str(robot_id)):
        raise maps_lib.MapError(f"robot_id {robot_id!r} is not a bare identifier")
    return str(robot_id)


def clear_map_blocking(robot_id: str = "robot_0") -> dict:
    """Wipe the live RTAB-Map graph and restart odometry from the origin.

    rtabmap/reset drops the working memory (and the on-disk db it is writing);
    reset_odom is paired with it because visual odometry keeps its own local
    map and would otherwise keep reporting a pose in the OLD map's frame, so
    the fresh graph would start at wherever the robot had drifted to.
    """
    rid = _check_robot_id(robot_id)
    _ros_service_call(f"/{rid}/rtabmap/reset", "std_srvs/srv/Empty", "{}")
    _ros_service_call(f"/{rid}/rgbd_odometry/reset_odom", "std_srvs/srv/Empty", "{}")
    _publish_recon_reset(rid)
    return {"cleared": True, "robot_id": rid}


# What set_map_mode_blocking last put each robot's RTAB-Map in, keyed (session_id, robot_id):
# RTAB-Map has no service that reports it, and a new session starts in its scenario's mode.
_MAP_MODE: dict[tuple, str] = {}
MAP_MODES = {"localize": "set_mode_localization", "mapping": "set_mode_mapping"}


def set_map_mode_blocking(mode: str, robot_id: str = "robot_0", session_id=None) -> dict:
    """Switch the running RTAB-Map between mapping (the graph grows; a loaded map is extended)
    and localization only (the map is used as it is, never changed), live, through RTAB-Map's
    own set_mode_* services: no restart, unlike a localize scenario."""
    if mode not in MAP_MODES:
        raise maps_lib.MapError(f"mode must be one of {sorted(MAP_MODES)}")
    rid = _check_robot_id(robot_id)
    _ros_service_call(f"/{rid}/rtabmap/{MAP_MODES[mode]}", "std_srvs/srv/Empty", "{}")
    _MAP_MODE[(session_id, rid)] = mode
    return {"mode": mode, "robot_id": rid}


def map_mode(robot_id: str = "robot_0", session_id=None):
    """The mode set_map_mode_blocking set in this session, or None (the scenario's own)."""
    return _MAP_MODE.get((session_id, str(robot_id)))


def load_map_blocking(name: str, robot_id: str = "robot_0") -> dict:
    """Swap the running RTAB-Map onto a COPY of a library entry's database.

    Never the library file itself: RTAB-Map opens its sqlite read-write even
    when it is not learning, so pointing it at maps/<name>/map.db would dirty
    a tracked git-lfs object (the same reason run_demo.sh copies on use — see
    scripts/_map_db.sh). The copy lands next to the live db in ~/.ros, under a
    name no scenario run uses, and is replaced on every load.
    """
    if not maps_lib.NAME_RX.match(str(name)):
        raise maps_lib.MapError(
            f"map name {name!r} does not match {maps_lib.NAME_RX.pattern}")
    rid = _check_robot_id(robot_id)
    manifest = maps_lib.read_manifest(name)
    src = maps_lib.db_path(name, manifest)
    if not src.exists():
        raise maps_lib.MapError(f"map {name!r} has no pose-graph db yet (grid-only save)")
    if maps_lib.is_lfs_pointer(src):
        raise maps_lib.MapError(
            f"{src} is an unfetched git-lfs pointer — run `git lfs pull` first")
    dst = Path.home() / ".ros" / f"sortbots_{rid}_loaded.db"
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        dst.unlink()
    maps_lib.copy_db(src, dst, vacuum=False)
    # Odometry first, so the new graph is not seeded with a stale pose.
    _ros_service_call(f"/{rid}/rgbd_odometry/reset_odom", "std_srvs/srv/Empty", "{}")
    _publish_recon_reset(rid)  # drop the old cloud now; the loaded map's replaces it
    _ros_service_call(
        f"/{rid}/rtabmap/load_database", "rtabmap_msgs/srv/LoadDatabase",
        f"{{database_path: '{dst}', clear: false}}", timeout=180.0)
    n = maps_lib.restore_waypoints(name, detect_platform())
    return {"loaded": name, "robot_id": rid, "db": str(dst), "waypoints": n}


# sortbots_support.launch.py: the support robot's camera-less stack (run_robot.sh --sensors none).
_PIPELINE_PATTERNS = ("spawn_warehouse.py", "sortbots_bringup.launch.py", "sortbots_support.launch.py")


MEM_GUARD_REPORT = Path("/tmp/sortbots_mem_guard.json")


def mem_guard_reason(since: float) -> str | None:
    """Why scripts/mem_guard.py stopped the run, if it did and since `since`."""
    try:
        report = json.loads(MEM_GUARD_REPORT.read_text())
    except (OSError, ValueError):
        return None
    if not isinstance(report, dict) or report.get("stopped_at", 0) < since:
        return None
    top = ", ".join(f"{k} {mb} MB" for k, mb in (report.get("top") or [])[:3])
    return f"stopped by the memory guard: {report.get('reason')}" + (f" (largest: {top})" if top else "")


def pipeline_alive() -> bool:
    """Is a sim pipeline up right now?

    Checked by process pattern rather than by pid: run_demo.sh setsid's its
    children and exits, so we never hold a handle on the things that matter.
    """
    for pattern in _PIPELINE_PATTERNS:
        found = subprocess.run(
            ["pgrep", "-f", "--", pattern],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        if found.returncode == 0:
            return True
    return False


# ---------------------------------------------------------------------------
# Phases, parsed from the launcher's own console output
# ---------------------------------------------------------------------------
# These strings live in scripts/run_demo.sh and scripts/run_robot.sh, which
# both carry a comment pointing back here. A real-robot run has no sim phases,
# so it goes idle -> ros_starting -> ros_ready -> running; _advance() only
# ever moves forward, so skipping phases is fine. Failure patterns are checked
# first so an error line can't be swallowed by a progress match on the same line.

PHASE_PATTERNS = [
    (re.compile(r"Isaac Sim failed to start|^ERROR:", re.M), "failed"),
    (re.compile(r"demo is UP|robot is UP"), "running"),
    (re.compile(r"ROS 2 stack up"), "ros_ready"),
    (re.compile(r"launching RTAB-Map"), "ros_starting"),
    (re.compile(r"Isaac Sim is up and publishing|sim not confirmed ready"), "sim_ready"),
    (re.compile(r"waiting for the warehouse to load"), "sim_loading"),
    (re.compile(r"launching Isaac Sim"), "sim_starting"),
]

PHASE_ORDER = [
    "idle", "sim_starting", "sim_loading", "sim_ready",
    "ros_starting", "ros_ready", "running",
]

PHASE_LABELS = {
    "idle": "idle",
    "sim_starting": "starting Isaac Sim",
    "sim_loading": "loading the warehouse",
    "sim_ready": "sim publishing",
    "ros_starting": "starting the ROS 2 stack",
    "ros_ready": "ROS 2 stack up",
    "running": "running",
    "failed": "failed",
}


def phase_for_line(line: str) -> str | None:
    for rx, phase in PHASE_PATTERNS:
        if rx.search(line):
            return phase
    return None


# ---------------------------------------------------------------------------
# Session supervision
# ---------------------------------------------------------------------------

class SessionManager:
    """Owns at most one pipeline session at a time, for one platform."""

    def __init__(self, platform: str = "sim") -> None:
        if platform not in PLATFORMS:
            raise ValueError(f"platform must be one of {PLATFORMS}, got {platform!r}")
        self.platform = platform
        self._lock = threading.RLock()
        self._session: dict | None = None
        self._proc: subprocess.Popen | None = None
        self._bag_proc: subprocess.Popen | None = None
        self._alive_cache = (0.0, False)
        self._adopt()
        self._migrate_legacy_waypoints()

    # -- public API --------------------------------------------------------

    def status(self) -> dict:
        with self._lock:
            if self._session is None:
                return {"state": "idle", "phase": "idle", "phase_label": "idle",
                        "scenario": None, "session_id": None}
            session = dict(self._session)
            # A pipeline can die without us: Isaac crashing, someone running
            # `run_demo.sh stop` in a terminal, an OOM kill. Reflect that
            # rather than showing a session that stopped minutes ago as live.
            if session["state"] == "running" and not self._pipeline_alive_cached():
                self._session["state"] = "exited"
                self._session["error"] = self._session.get("error") or \
                    mem_guard_reason(session["started_at"]) or \
                    "pipeline is no longer running (stopped outside the dashboard?)"
                self._persist()
                session = dict(self._session)
            session["phase_label"] = PHASE_LABELS.get(session["phase"], session["phase"])
            # What "Save & finish" should default to: the library map this run
            # was started from, and whether the run can change it at all
            # (localize = read-only, so only its waypoints are worth saving).
            run = session.get("run") or {}
            session["map_name"] = maps_lib.map_name_for_path(run["map"]) if run.get("map") else None
            # Sessions started before the launch form (or adopted across a
            # console restart) carry no config: derive one from the run.
            if not session.get("config") and run:
                session["config"] = run_to_config(
                    run, session.get("platform", "sim"),
                    bool(session.get("capture_bag"))).get("config")
            if session.get("config"):
                session["summary"] = describe_config(session["config"], session.get("platform", "sim"))
            session["read_only"] = bool(run.get("localize"))
            # Freeze the clock once the session ends, or a finished run keeps
            # reporting an ever-growing runtime for as long as the console lives.
            end = session.get("stopped_at") or time.time()
            session["elapsed_s"] = round(end - session["started_at"], 1)
            return session

    def start(self, name: str | None = None, overrides: dict | None = None,
              force: bool = False, config: dict | None = None) -> dict:
        """Start a preset by `name` (+ overrides), or a launch-form `config`."""
        with self._lock:
            if self.is_busy():
                if not force:
                    raise SessionConflict(
                        f"session {self._session['session_id']} is {self._session['state']}"
                    )
                self._stop_blocking()

            if config is not None:
                # The launch form: settings -> run through config_to_run, which
                # ends in the same build_argv allowlist a preset does.
                run = config_to_run(config, self.platform)
                scenario = {"name": "custom", "title": describe_config(config, self.platform),
                            "status": "ready", "platform": self.platform,
                            "capture": {"bag": _as_bool(config.get("bag", False))}}
                name = "custom"
            else:
                scenario = get_scenario(name)
            if scenario["status"] != "ready":
                raise ScenarioError(
                    f"scenario {name!r} has status {scenario['status']!r} and cannot be started"
                )
            # serve.py already hides other platforms' scenarios, but the API
            # takes a name — a desktop must never try to run_robot.sh, nor a
            # Jetson try to boot Isaac.
            if scenario["platform"] != self.platform:
                raise ScenarioError(
                    f"scenario {name!r} is for platform {scenario['platform']!r}; "
                    f"this console runs {self.platform!r}"
                )
            if self.platform == "real" and config is None:
                mine = console_robot()
                if scenario.get("role", "worker") != mine["role"]:
                    raise ScenarioError(
                        f"scenario {name!r} is for a {scenario.get('role', 'worker')} robot; "
                        f"this console is {mine['id']}, a {mine['role']}")
            if config is None:
                run = apply_overrides(scenario, overrides)
            if self.platform == "real" and config is not None and console_robot()["role"] == "support" \
                    and run.get("sensors", "camera") == "camera":
                # The launch form builds the worker's camera stack; the support robot has none.
                raise ScenarioError("the launch form starts the camera stack, and this robot has no "
                                    "camera: start one of its scenarios instead")
            if self.platform == "real":
                # The robot this console runs on, whatever the file or form said: a scenario
                # written for robot_0 must not start robot_0's topics on robot_1's Jetson.
                run = {**run, "robot_id": console_robot()["id"]}
            argv = launcher_argv(scenario, run)
            self._apply_waypoint_policy(run)

            session_id = f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}_{name}"
            session_dir = SESSIONS_DIR / session_id
            session_dir.mkdir(parents=True, exist_ok=True)
            log_path = session_dir / "console.log"

            self._session = {
                "session_id": session_id,
                "scenario": name,
                "title": scenario["title"],
                "dir": str(session_dir),
                "log": str(log_path),
                "argv": argv,
                "platform": scenario["platform"],
                "run": run,
                # What the launch form would show for this run — set for presets
                # too, so the session pane can describe any run the same way.
                "config": config if config is not None else
                          run_to_config(run, scenario["platform"],
                                        scenario["capture"]["bag"]).get("config"),
                "state": "starting",
                "phase": "idle",
                "started_at": time.time(),
                "started_at_iso": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "exit_code": None,
                "error": None,
                "capture_bag": scenario["capture"]["bag"],
                "bag_dir": (str(session_dir / ("recording" if scenario["platform"] == "real" else "bag"))
                            if scenario["capture"]["bag"] else None),
            }

            log_fh = open(log_path, "wb")
            try:
                log_fh.write(f"$ {shlex.join(argv)}\n".encode())
                log_fh.flush()
                # start_new_session so a serve.py restart never takes the
                # launcher (or its children) down with it.
                self._proc = subprocess.Popen(
                    argv, cwd=str(REPO_ROOT), env=clean_env(),
                    stdout=log_fh, stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL, start_new_session=True,
                )
            finally:
                log_fh.close()

            self._session["pid"] = self._proc.pid
            self._persist()
            threading.Thread(target=self._watch, args=(self._proc, log_path),
                             daemon=True).start()
            return self.status()

    def stop(self) -> dict:
        """Ask for teardown; returns immediately with state "stopping".

        run_demo.sh stop sleeps ~3s between its SIGINT and SIGKILL sweeps, and
        finalizing a bag adds more, so this runs on a thread rather than
        holding an HTTP request open for the duration. The UI polls /api/session.
        """
        with self._lock:
            if self._session is None:
                return self.status()
            self._session["state"] = "stopping"
            self._persist()
            threading.Thread(target=self._stop_blocking, daemon=True).start()
            return self.status()

    def _apply_waypoint_policy(self, run: dict, policy: str | None = None) -> None:
        """run["waypoints"]: map = the run's own map's set: a library map's
        (empty if it carries none, same as the dashboard's Load button), an
        empty one for a new map, the current one for the working map (the db
        the last run left, whose pins those are); keep = the current pins,
        carried over but no longer written through to the map they came from;
        none = start empty."""
        policy = policy or run.get("waypoints", "map")
        lib_map = maps_lib.map_name_for_path(run["map"]) if run.get("map") else None
        is_new = not lib_map and not (run.get("resume") or run.get("localize"))
        tagged = maps_lib.working_waypoints_owner(self.platform)[0]
        legacy = None if tagged else self._legacy_waypoint_owner()
        if policy == "none":
            maps_lib.use_map_waypoints(self.platform, None, legacy)
        elif policy == "keep":
            maps_lib.detach_working_waypoints(self.platform)
        elif lib_map or is_new:
            # A new map used to fall through here and keep the previous map's
            # pins, which then showed (and saved) in an unrelated frame.
            maps_lib.use_map_waypoints(self.platform, lib_map, legacy)
        elif not tagged:
            # Working map with a pre-tag file: attach a copy to the map it was
            # most likely made on, and keep the pins as this db's own.
            maps_lib.retire_working_waypoints(self.platform, legacy)
            maps_lib.detach_working_waypoints(self.platform)

    def _legacy_waypoint_owner(self) -> str | None:
        """Best guess at which saved map an untagged (pre-tag) working set was
        made on: the library map of the latest session on this platform that
        ran on one. Only a guess, so retire_working_waypoints never lets it
        overwrite a map's existing waypoints.json."""
        best = (0.0, None)
        for f in SESSIONS_DIR.glob("*/session.json"):
            try:
                s = json.loads(f.read_text())
            except (OSError, ValueError):
                continue
            if not isinstance(s, dict) or s.get("platform", "sim") != self.platform:
                continue
            m = (s.get("run") or {}).get("map")
            name = maps_lib.map_name_for_path(m) if m else None
            started = s.get("started_at") or 0.0
            if name and isinstance(started, (int, float)) and started > best[0]:
                best = (float(started), name)
        return best[1]

    def _migrate_legacy_waypoints(self) -> None:
        """A console restarted onto a LIVE run with a pre-tag working set: give
        the pins to the map they were made on and the run its own set now,
        before a save could copy them into the wrong map. Only with a live
        session: a console that runs nothing (the fleet hub) keeps its file."""
        if self._session is None or self._session.get("state") != "running":
            return
        if maps_lib.working_waypoints_owner(self.platform)[0]:
            return
        if not maps_lib.read_working_waypoints(self.platform):
            return
        run = self._session.get("run") or {}
        # "map" whatever the run asked for: a run started with `keep` before
        # this fix is exactly the one carrying another map's pins.
        try:
            self._apply_waypoint_policy(run, policy="map")
        except (maps_lib.MapError, OSError) as exc:
            print(f"[session] waypoint migration skipped: {exc}", file=sys.stderr)

    def finish(self, name: str, robot_id: str = "robot_0") -> dict:
        """Save the run into maps/<name>, then stop it — the dashboard's
        "Save & finish", and the same sequence as `sim_ctl.sh stop --save-map`.

        Asynchronous like stop(): the two saves copy a multi-hundred-MB sqlite
        file, so the work runs on a thread and progress is published as
        session["finish"] = {map, step, error} for the UI's existing poll.
        """
        if not maps_lib.NAME_RX.match(str(name)):
            raise maps_lib.MapError(
                f"map name {name!r} does not match {maps_lib.NAME_RX.pattern}")
        rid = _check_robot_id(robot_id)
        with self._lock:
            if self._session is None or self._session["state"] != "running":
                raise SessionConflict("no running session to finish")
            fin = self._session.get("finish")
            if fin and fin.get("step") not in ("done", "failed"):
                raise SessionConflict(f"already finishing into {fin['map']!r}")
            run = self._session.get("run") or {}
            loaded = maps_lib.map_name_for_path(run["map"]) if run.get("map") else None
            # A localize run can't have changed its map: re-copying an
            # unchanged 800 MB database would only cost time. Its waypoints
            # are the one thing worth saving — but only back INTO the map it
            # loaded; saving under a new name is a real (full) save.
            waypoints_only = bool(run.get("localize")) and loaded == name
            self._session["finish"] = {"map": name, "step": "saving",
                                       "waypoints_only": waypoints_only}
            self._persist()
        threading.Thread(target=self._finish_blocking,
                         args=(name, rid, waypoints_only), daemon=True).start()
        return self.status()

    def _finish_step(self, step: str, error: str | None = None) -> None:
        with self._lock:
            if self._session is None or "finish" not in self._session:
                return
            self._session["finish"]["step"] = step
            if error:
                self._session["finish"]["error"] = error
            self._persist()

    def _finish_blocking(self, name: str, rid: str, waypoints_only: bool) -> None:
        try:
            if waypoints_only:
                self._finish_step("saving waypoints")
                maps_lib.snapshot_waypoints(name, self.platform)
            else:
                # Grid first, while /map is still being published. A failure
                # here aborts WITHOUT stopping: the run is the only copy of
                # the exploration, and tearing it down would throw it away.
                self._finish_step("saving map (grid)")
                save_map_blocking(name, robot_id=rid)
            self._finish_step("stopping")
            self._stop_blocking()
            if not waypoints_only:
                # Stack down: maps.sh now copies the closed pose graph safely.
                self._finish_step("saving pose graph")
                manifest = save_map_blocking(name, robot_id=rid)
                if manifest.get("db_state") != "complete":
                    raise maps_lib.MapError(
                        f"pose graph is {manifest.get('db_state')} — "
                        f"run: scripts/maps.sh save {name}")
            self._finish_step("done")
        except (maps_lib.MapError, OSError) as exc:
            self._finish_step("failed", str(exc))

    def is_busy(self) -> bool:
        with self._lock:
            if self._session is None:
                return False
            return self._session["state"] in ("starting", "running", "stopping")

    def log_tail(self, offset: int | None, limit: int = MAX_LOG_CHUNK) -> dict:
        """Incremental read of the console log by byte offset.

        offset=None (or a negative value) means "the tail" — the UI uses that
        on first load so opening the tab mid-run doesn't dump the whole log.
        """
        with self._lock:
            session = self._session
        if session is None:
            return {"offset": 0, "size": 0, "text": ""}
        path = Path(session["log"])
        if not path.exists():
            return {"offset": 0, "size": 0, "text": ""}
        size = path.stat().st_size
        limit = max(1, min(int(limit), MAX_LOG_CHUNK))
        if offset is None or offset < 0:
            start = max(0, size - limit)
        elif offset > size:
            start = 0  # log was replaced under us (new session)
        else:
            start = offset
        with open(path, "rb") as fh:
            fh.seek(start)
            data = fh.read(limit)
        return {
            "offset": start + len(data),
            "size": size,
            "text": data.decode("utf-8", "replace"),
        }

    # -- internals ---------------------------------------------------------

    def _pipeline_alive_cached(self) -> bool:
        # status() is polled once a second per open tab; pgrep twice per poll
        # per tab is silly. 2s of staleness is invisible in the UI.
        now = time.monotonic()
        stamp, value = self._alive_cache
        if now - stamp < 2.0:
            return value
        value = pipeline_alive()
        self._alive_cache = (now, value)
        return value

    def _advance(self, phase: str) -> None:
        """Move the phase forward only — never backward."""
        current = self._session["phase"]
        if phase == "failed":
            self._session["phase"] = "failed"
            return
        if current == "failed":
            return
        if PHASE_ORDER.index(phase) > PHASE_ORDER.index(current):
            self._session["phase"] = phase

    def _watch(self, proc: subprocess.Popen, log_path: Path) -> None:
        """Tail the launcher's output for phase transitions, then reap it."""
        with open(log_path, "rb") as fh:
            while True:
                line = fh.readline()
                if line:
                    self._consume(line.decode("utf-8", "replace"))
                    continue
                code = proc.poll()
                if code is None:
                    time.sleep(0.25)
                    continue
                for rest in fh.read().decode("utf-8", "replace").splitlines():
                    self._consume(rest)
                self._finish(proc, code)
                return

    def _consume(self, line: str) -> None:
        phase = phase_for_line(line)
        if phase is None:
            return
        with self._lock:
            if self._session is None or self._proc is None:
                return
            before = self._session["phase"]
            self._advance(phase)
            if self._session["phase"] != before:
                self._persist()
                if self._session["phase"] == "running" and self._session["capture_bag"]:
                    self._start_bag()

    def _finish(self, proc: subprocess.Popen, code: int) -> None:
        with self._lock:
            if self._session is None or self._proc is not proc:
                return  # superseded by a newer session
            self._session["exit_code"] = code
            if self._session["state"] == "stopping":
                pass  # _stop_blocking owns the final state
            elif code == 0 and self._session["phase"] == "running":
                # The expected success path: run_demo.sh printed its banner and
                # returned, leaving the setsid'd pipeline up.
                self._session["state"] = "running"
            else:
                self._session["state"] = "failed"
                self._session["phase"] = "failed"
                self._session["error"] = (
                    f"{Path(self._session['argv'][0]).name} exited {code} — see the log above"
                )
                # The launcher's own words, for a page with no log open: the hub's robot card
                # (2026-12-08) said only "exited 1" for a robot whose D435 wasn't plugged in.
                self._session["reason"] = failure_reason(Path(self._session["log"]))
            self._persist()

    def _start_bag(self) -> None:
        """Record scripts/record_explore_bag.sh alongside the session log.

        Needs ROS 2 sourced (it shells out to `ros2 bag record`), which is
        exactly why it goes through `bash -c "source ...; exec ..."` from a
        clean env rather than inheriting ours.
        """
        session = self._session
        if session.get("platform") == "real":
            record = (f"exec python3 {shlex.quote(str(RECORDING))} record "
                      f"--output {shlex.quote(session['bag_dir'])} "
                      f"--robot-id {shlex.quote(session['run']['robot_id'])} "
                      f"--session-dir {shlex.quote(session['dir'])}")
        else:
            record = f"exec {shlex.quote(str(RECORD_BAG))} --output {shlex.quote(session['bag_dir'])}"
        cmd = (
            f"source {shlex.quote(ROS_SETUP)}; "
            f"export PATH={shlex.quote(SYSTEM_PATH)}:\"$PATH\"; "
            f"export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID={_domain()}; "
            f"{record}"
        )
        env = clean_env()
        env["ROBOT_ID"] = session["run"]["robot_id"]
        log_fh = open(Path(session["dir"]) / "bag.log", "wb")
        try:
            self._bag_proc = subprocess.Popen(
                [ROS_BASH, "-c", cmd], cwd=str(REPO_ROOT), env=env,
                stdout=log_fh, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, start_new_session=True,
            )
        finally:
            log_fh.close()

    def _stop_bag(self) -> subprocess.Popen | None:
        """SIGINT the recorder; returns it for _wait_bag, which runs outside the lock."""
        proc = self._bag_proc
        self._bag_proc = None
        if proc is None or proc.poll() is not None:
            return None
        # SIGINT, not SIGTERM: rosbag2 only closes and indexes the file on a
        # clean interrupt. Signal the group because it runs under `bash -c`.
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except (ProcessLookupError, PermissionError):
            return None
        return proc

    @staticmethod
    def _wait_bag(proc: subprocess.Popen | None, timeout: float) -> None:
        if proc is None:
            return
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc.kill()

    def _stop_blocking(self) -> None:
        with self._lock:
            if self._session is None:
                return
            session_dir = Path(self._session["dir"])
            # A session adopted from before platforms existed has no key: it
            # can only have been a sim run.
            launcher = LAUNCHERS[self._session.get("platform", "sim")]
            self._session["state"] = "stopping"
            self._persist()
            bag = self._stop_bag()
            real = self._session.get("platform") == "real"
        # Outside the lock, so the operator view keeps getting status while it finishes, and
        # before the stack stops: the full recording's last steps (the end graph snapshot, the
        # map database copy) need the pipeline still up. rosbag2 closing a split, the graph
        # and a large RTAB-Map DB on the Orin's SD card can take a minute or two.
        self._wait_bag(bag, 180 if real else 20)

        # --keep-console: spare rosbridge / web_video_server / serve.py, which
        # are the console this request arrived on.
        with open(session_dir / "console.log", "ab") as log_fh:
            log_fh.write(b"\n[session] stopping...\n")
            log_fh.flush()
            try:
                subprocess.run(
                    [str(launcher), "stop", "--keep-console"],
                    cwd=str(REPO_ROOT), env=clean_env(),
                    stdout=log_fh, stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL, timeout=120,
                )
            except subprocess.TimeoutExpired:
                log_fh.write(f"[session] {launcher.name} stop timed out\n".encode())

        with self._lock:
            if self._session is not None:
                self._session["state"] = "stopped"
                self._session["stopped_at"] = time.time()
                self._persist()
            self._proc = None
            self._alive_cache = (0.0, False)

    def _persist(self) -> None:
        session = self._session
        if session is None:
            return
        SESSIONS_DIR.mkdir(parents=True, exist_ok=True)
        body = json.dumps(session, indent=2)
        for path in (Path(session["dir"]) / "session.json", CURRENT_POINTER):
            tmp = path.with_suffix(".tmp")
            tmp.write_text(body)
            tmp.replace(path)

    def _adopt(self) -> None:
        """Re-attach to a session that outlived a previous serve.py.

        The pipeline is setsid'd, so restarting the console (or crashing it)
        leaves the sim running. Without this the tab would claim "idle" while
        Isaac and Nav2 are plainly up, and Start would fight a live pipeline.
        """
        if not CURRENT_POINTER.exists():
            return
        try:
            session = json.loads(CURRENT_POINTER.read_text())
        except (OSError, ValueError):
            return
        if session.get("state") not in ("starting", "running", "stopping"):
            self._session = session
            return
        if pipeline_alive():
            session["state"] = "running"
            session["adopted"] = True
        else:
            session["state"] = "exited"
            session["error"] = "pipeline was not running when the console started"
        self._session = session
        self._persist()


# ---------------------------------------------------------------------------
# Offline CLI — check scenarios and argv without launching anything
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--list", action="store_true", help="list scenarios and their status")
    parser.add_argument("--print-argv", metavar="SCENARIO",
                        help="print the launcher command a scenario would run")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="apply an override before printing (repeatable)")
    parser.add_argument("--platform", choices=PLATFORMS, default=None,
                        help="for `--print-argv custom`: platform (default: detected)")
    args = parser.parse_args()

    if args.print_argv == "custom":
        # The launch form's path: --set entries are form settings, not overrides.
        config = {}
        for item in args.set:
            key, _, value = item.partition("=")
            low = value.lower()
            config[key] = True if low == "true" else False if low == "false" else (
                int(value) if value.lstrip("-").isdigit() else value)
        out = preview_config(config, args.platform or detect_platform())
        print(out["command"])
        print(f"# {out['summary']}")
        return

    if args.list or not args.print_argv:
        for scenario in load_scenarios():
            mark = {"ready": "•", "planned": "·", "invalid": "!"}.get(scenario["status"], "?")
            print(f"{mark} {scenario['name']:<20} {scenario['status']:<8} "
                  f"{scenario['platform'] or '-':<5} {scenario['title']}")
            if scenario.get("error"):
                print(f"    {scenario['error']}")
        if not args.print_argv:
            return

    scenario = get_scenario(args.print_argv)
    overrides = {}
    for item in args.set:
        key, _, value = item.partition("=")
        overrides[key] = value
    run = apply_overrides(scenario, overrides)
    print(shlex.join(launcher_argv(scenario, run)))


if __name__ == "__main__":
    main()
