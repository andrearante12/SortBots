#!/usr/bin/env python3
"""Static file server for the SortBots dashboard, plus its JSON endpoints.

Pure stdlib except PyYAML (already a dependency of `nodes/task_manager.py`).
Not a ROS node — the dashboard talks to ROS 2 directly over rosbridge's
WebSocket (see operator.js); this process only serves the static operator
page and translates configs/*.yaml to JSON so the browser doesn't need a YAML parser.

Run (system ROS 2 Jazzy sourced or not — no rclpy dependency here):

    python3 webui/serve.py --port 8081

Then open http://localhost:8081/. Requires rosbridge_websocket (port 9090)
and web_video_server (port 8080) running separately — see
launch/sortbots_webui.launch.py, which brings up all three together.

FLEET REPLAY (fleetsim/replay.py): /api/fleetsim/runs lists data/fleetsim/
and the benches under data/fleetsim/bench/, /api/fleetsim/bench?dir=NAME one
bench's runs, and /api/fleetsim/run?dir=REF returns one run packed for the
operator view's replay (REF: a run dir name, or bench/<bench>/<run>).
Read-only, so no --control. Launching one (/api/fleetsim/launch) does
need --control, and goes through webui/fleetsim_runner.py's own allowlist.

SCENARIO EDITOR (webui/fleetsim_editor.py): /api/fleetsim/editor lists what it
can edit, /api/fleetsim/editor/scenario?name= reads one file, and
/api/fleetsim/editor/check validates a scenario and draws its floor; none of
them changes anything, so none needs --control. /api/fleetsim/editor/save
writes fleetsim/scenarios/<name>.yaml and is gated exactly like launching a
run (FLEET), because a saved scenario is then something that form launches.

TESTS (configs/tests/, scripts/simtest.py): /api/tests, /api/worlds and
/api/tests/results are readable without --control (the Tests view should show
what exists and what last happened even with the console down); running and
cancelling a test needs --control, like starting a session, and goes through
webui/simtest_runner.py's own allowlist.

CONTROL MODE (--control) additionally exposes the Scenarios tab's API: list
configs/scenarios/*.yaml, start a scenario, stop it, tail its log. That turns
this process into a launcher for `scripts/run_demo.sh`, so it is opt-in and
only ever enabled by scripts/run_console.sh, which runs this server OUTSIDE
the pipeline it starts (see that script and webui/session.py for why the
dashboard has to outlive the sim). Without --control those endpoints answer
503 and the tab degrades to an explanation instead of half-working.

SECURITY: this server binds 0.0.0.0 and is reachable from any tailnet device,
so --control is a remote process launcher. Containment lives in
webui/session.py — scenario names resolve by allowlist, every argv element
comes from a fixed typed table, and Popen is always called with a list.
There is no authentication here. Since 2026-10-28 the console is also published
to the public internet via Tailscale Funnel (443 -> this, 8443 -> rosbridge,
10000 -> web_video_server; docs/running.md), so the perimeter is the obscurity of
the URL, not Tailscale ACLs. Turn it off with `tailscale funnel reset`.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import queue
import re
import shutil
import sys
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import yaml

import session as session_mod
# session.py puts scripts/ on sys.path for this; both are ROS-free by design.
import maps_lib
# configs/packages.yaml, the pick's boxes (stdlib + PyYAML, like this file): the Boxes popover.
import box_registry
# The test layer (simtest/) — session.py already put the repo root on sys.path.
from simtest import metrics as simtest_metrics
from simtest import report as simtest_report
from simtest import spec as simtest_spec
from simtest import world as simtest_world
from simtest_runner import SimtestRunner
from drive_proxy import DriveProxy
import fleetsim_runner
import fleetsim_editor
# The fleet replay (Tests tab -> Fleet sim runs): fleetsim's recorded runs,
# read-only. fleetsim/replay.py is stdlib + simtest; launching is fleetsim_runner's.
from fleetsim import replay as fleetsim_replay
from snapshot_proxy import SnapshotProxy
import hub as hub_mod

WEBUI_DIR = Path(__file__).resolve().parent
DEMO_TASKS_CONFIG = WEBUI_DIR.parent / "configs" / "demo_tasks.yaml"
ROBOTS_CONFIG = WEBUI_DIR.parent / "configs" / "robots.yaml"
SPLAT_CONFIG = WEBUI_DIR.parent / "configs" / "splat.yaml"

MAX_BODY_BYTES = 64 * 1024
# The comms overlay posts the explored map, downsampled to 0.5 m cells, one
# character each: a 200 x 200 m floor is 160 k characters.
MAX_COMMSIM_BODY_BYTES = 1024 * 1024

# Where the operator dropped the fleet's gateway (the comms overlay's AP), per
# platform. Its own file, not a waypoint: it is not a place to send a robot.
COMMS_GATEWAY_FILE = Path(os.environ["SORTBOTS_COMMS_GATEWAY"]) \
    if os.environ.get("SORTBOTS_COMMS_GATEWAY") else WEBUI_DIR.parent / "data" / "comms_gateway.json"

# What the page may ask of the comms model (commsim/viz/demo.py Hub.apply).
# "task" and "cancel" are left out on purpose: the overlay shows the radio
# only, and the real fleet's auction lives on /fleet/task_board.
COMMSIM_OPS = {"move", "obstacle", "link", "node", "send", "range", "layout", "gateway",
               "speed", "pause", "reset"}
_HUB = None
_HUB_LOCK = threading.Lock()

# Camera tiles fetch through here, never from web_video_server directly: 3.1.0
# deadlocks with ~4 /snapshot requests in flight (2026-11-28, webui/snapshot_proxy.py).
SNAPSHOTS = SnapshotProxy(os.environ.get("SORTBOTS_VIDEO_URL", "http://127.0.0.1:8080"))


def _git(*args: str) -> str:
    import subprocess
    try:
        return subprocess.run(["git", "-C", str(WEBUI_DIR.parent), *args], capture_output=True,
                              text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def _git_state() -> dict:
    return {"branch": _git("rev-parse", "--abbrev-ref", "HEAD") or None,
            "commit": _git("rev-parse", "--short", "HEAD") or None,
            # Tracked files only: untracked local maps/ etc. aren't "changes to the code".
            "dirty": bool(_git("status", "--porcelain", "--untracked-files=no"))}


# What this process was started from. The page's HTML/JS are read from disk on every
# request, but this file, session.py and the comms model were imported at startup, so
# a branch switch since then is only half live until the console restarts.
_STARTED = _git_state()


def _commsim_hub():
    """The comms model, started on first use. Lazy because importing commsim
    (and its YAML config) is wasted on a dashboard nobody opens the overlay on."""
    global _HUB
    with _HUB_LOCK:
        if _HUB is None:
            repo = str(WEBUI_DIR.parent)
            if repo not in sys.path:
                sys.path.insert(0, repo)
            from commsim.viz.demo import Hub
            _HUB = Hub()
        return _HUB

# Set by main() when --control is given. None means "control endpoints off".
SESSIONS: session_mod.SessionManager | None = None
# The fleet hub (--hub, webui/hub.py): this server isn't on a robot; the page it serves
# connects to every robot's rosbridge itself. None on a robot's or the sim's own console.
HUB: "hub_mod.Hub | None" = None

# Scored test runs (scripts/simtest.py) — launched only in --control mode on
# the sim platform, like sessions.
TESTS: SimtestRunner | None = None
# Headless fleetsim runs, under the same --control, sim-platform-only gate: on
# the Jetson a fleet sim would take CPU from the robot it is running on.
FLEET: fleetsim_runner.FleetsimRunner | None = None

# The Drive view's bridge to the real base and D435 (webui/drive_proxy.py). None unless
# --drive: these routes move a physical robot, and this server has no authentication and
# may be on a public Funnel URL (module docstring), so they are opt-in on the one machine
# the robot is plugged into, and answer only a browser ON that machine (_drive_allowed).
DRIVE: DriveProxy | None = None

# Headers a reverse proxy adds. Tailscale Serve/Funnel connect from 127.0.0.1, so a
# loopback peer alone does not prove the browser is local: a request that came through
# one of them is refused by the drive routes.
PROXY_HEADERS = ("X-Forwarded-For", "Forwarded", "X-Real-IP", "Tailscale-User-Login",
                 "Tailscale-Funnel-Request")

# sim | real — which platform's scenarios this console lists and can start.
# Set by main() from --platform (default: session_mod.detect_platform()).
PLATFORM = "sim"


def _load_nav_waypoints() -> dict:
    # "map": whose pins these are (a library map name, or null for a fresh
    # map's own set) — additive, so the fleet hub's copy of the page is unaffected.
    return {"platform": PLATFORM, "waypoints": maps_lib.read_working_waypoints(PLATFORM),
            "map": maps_lib.working_waypoints_owner(PLATFORM)[1]}


def _read_comms_gateways() -> dict:
    try:
        raw = json.loads(COMMS_GATEWAY_FILE.read_text())
    except (OSError, ValueError):
        return {}
    return raw if isinstance(raw, dict) else {}


CONSOLES_FILE = Path(__file__).resolve().parent.parent / "configs" / "consoles.yaml"
SEGMENT_CONFIG = Path(__file__).resolve().parent.parent / "configs" / "dynamic_segment.yaml"


def _load_surface_classes(path: Path | None = None) -> dict:
    """configs/dynamic_segment.yaml's surface_classes: what the operator view's Drop tool
    offers to set a package down on. Anything unreadable falls back to ["table"], the one
    surface class the export was given (2026-11-28): a broken YAML must not leave the Drop
    popover with an empty list and nothing to send."""
    fallback = {"classes": ["table"]}
    try:
        raw = yaml.safe_load((path or SEGMENT_CONFIG).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return fallback
    classes = raw.get("surface_classes") if isinstance(raw, dict) else None
    if not isinstance(classes, list):
        return fallback
    classes = [str(c).strip() for c in classes if isinstance(c, (str, int, float)) and str(c).strip()]
    return {"classes": classes} if classes else fallback

# The robot's Power off button (operator view, REAL only). The console runs in a container
# with no say over the host, so it only drops this file; the host's sortbots-poweroff.path
# (scripts/jetson_host_setup.sh step 10) shuts the Jetson down when it appears. Pulling the
# battery on a running Jetson risks whatever it is writing (maps, bags, docker); on one that is
# still booting it counts as a failed boot, and after a few in a row the firmware marked the SD
# card's system unbootable and fell back to a recovery kernel that hung (2026-11-29).
POWEROFF_REQUEST = Path(__file__).resolve().parent.parent / "data" / "poweroff.request"


def _load_consoles(path: Path | None = None) -> list[dict]:
    """configs/consoles.yaml: one entry per backend machine, for the header's SIM/REAL menu.
    Entries without a name, an http(s) url and a sim/real platform are dropped: the page
    turns each into a link."""
    try:
        raw = yaml.safe_load((path or CONSOLES_FILE).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return []
    out = []
    for c in raw.get("consoles") or []:
        if not isinstance(c, dict):
            continue
        name, url, plat = c.get("name"), c.get("url"), c.get("platform")
        if isinstance(name, str) and isinstance(url, str) and url.startswith(("http://", "https://")) \
                and plat in session_mod.PLATFORMS:
            entry = {"name": name, "url": url, "platform": plat}
            # A real console's robot role: the menu groups Workers and Support (2026-12-03).
            # Missing or unknown on a real one = worker, what the only robot was before.
            if plat == "real":
                role = c.get("role")
                entry["role"] = role if role in session_mod.ROLES else "worker"
            out.append(entry)
    return out


def _load_comms_gateway() -> dict:
    return {"platform": PLATFORM, "gateway": _read_comms_gateways().get(PLATFORM)}


def _validate_gateway(raw):
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError("gateway must be {x, y} or null")
    try:
        x, y = float(raw["x"]), float(raw["y"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("gateway needs numeric x and y")
    if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 1e4 or abs(y) > 1e4:
        raise ValueError("gateway x/y out of range")
    return {"x": round(x, 3), "y": round(y, 3)}


# The pick's boxes (configs/packages.yaml). SORTBOTS_PACKAGES points the page test at a copy: the
# real file is committed, and a test run must never rewrite it.
PACKAGES_FILE = Path(os.environ["SORTBOTS_PACKAGES"]) \
    if os.environ.get("SORTBOTS_PACKAGES") else box_registry.REGISTRY
_PACKAGES_LOCK = threading.Lock()


def _load_packages() -> dict:
    """GET /api/packages: the boxes, and `problem` when the file wasn't used (missing or
    invalid; the pick is then on box_registry.DEFAULT_BOXES, which is what is listed)."""
    boxes, problem = box_registry.load(PACKAGES_FILE)
    return {"boxes": boxes, "problem": problem, "file": str(PACKAGES_FILE.relative_to(box_registry.REPO))
            if PACKAGES_FILE.is_relative_to(box_registry.REPO) else str(PACKAGES_FILE),
            "id_range": [box_registry.DICT_IDS.start, box_registry.DICT_IDS.stop - 1], "max_mm": box_registry.MAX_MM}


def _session_robot_ids(roster: list[str]) -> list[str] | None:
    if SESSIONS is None:
        return None
    status = SESSIONS.status()
    if status.get("state") not in ("starting", "running"):
        return None
    run = status.get("run") or {}
    if run.get("robot_ids"):
        return [r for r in str(run["robot_ids"]).split(",") if r]
    if isinstance(run.get("robots"), int) and run["robots"] > 0:
        return roster[:run["robots"]]
    return None


class DashboardHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEBUI_DIR), **kwargs)

    def end_headers(self):
        # SimpleHTTPRequestHandler sends Last-Modified but no Cache-Control, so
        # browsers apply heuristic freshness (~10% of file age) and happily
        # serve a days-old cached operator.js on a "fresh" tab — every stale-page
        # bug in this dashboard's history started that way. no-cache still
        # allows conditional requests (304s), it just forces revalidation.
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    # -- routing -----------------------------------------------------------
    # Split off the query string before matching: /api/session/log carries
    # ?offset=, and the older exact `self.path == "/api/..."` comparisons
    # silently stopped matching as soon as any endpoint took a parameter.

    # The hub's Session panel drives a robot's own console (webui/hub.py CONSOLE_ROUTES):
    # ?robot=<id> picks which, the rest of the query goes along. True when it answered here.
    def _hub_console(self, method: str) -> bool:
        parts = urlsplit(self.path)
        if HUB is None or parts.path not in hub_mod.CONSOLE_ROUTES[method]:
            return False
        query = parse_qs(parts.query)
        robot = HUB.robot((query.pop("robot", [None]))[0])
        if robot is None:
            self._serve_error(404, "no such robot on this hub")
            return True
        body = None
        if method == "POST":
            body = self._read_json_body()
            if body is None:
                return True
            body = json.dumps(body).encode()
        from urllib.parse import urlencode
        path = parts.path + ("?" + urlencode(query, doseq=True) if query else "")
        try:
            code, raw = HUB.console_call(robot, method, path, body)
        except OSError as e:
            if parts.path == "/api/launch/options":
                # The form still draws (this hub's own options), saying why it can't start.
                self._serve_launch_options(console_error=f"{robot['name']} ({robot['console']}) "
                                           f"isn't answering, so it can't be started from here: {e}")
                return True
            self._serve_error(503, f"{robot['name']}'s console isn't answering: {e}")
            return True
        if method == "GET" and parts.path == "/api/session" and code == 200:
            raw = HUB.session_with_reason(robot, raw)
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)
        return True

    def do_GET(self):
        route = urlsplit(self.path).path
        if self._hub_console("GET"):
            return
        if route == "/api/nav_waypoints":
            if HUB is not None:   # the robot console's, for the map it runs (webui/hub.py)
                code, out = HUB.waypoints()
                self._serve_json(out, code=code)
                return
            self._serve_json(_load_nav_waypoints())
        elif route == "/api/launch/options":
            self._serve_launch_options()
        elif route == "/api/robots":
            self._serve_robots()
        elif route == "/api/scenarios":
            self._serve_scenarios()
        elif route == "/api/maps":
            self._serve_maps()
        elif route == "/api/map/mode":
            self._with_control(self._serve_map_mode)
        elif route.startswith("/api/maps/") and route.endswith("/db"):
            self._serve_map_db(route[len("/api/maps/"):-len("/db")])
        elif route == "/api/demo_tasks":
            self._serve_demo_tasks()
        elif route == "/api/splat/config":
            self._serve_splat_config()
        elif route == "/api/comms_gateway":
            self._serve_json(_load_comms_gateway())
        elif route == "/api/consoles":
            # `robot`: which robot this console drives (real only). scripts/jetson.sh reads its
            # `autostart` at boot, and the page could say which robot it is on.
            self._serve_json({"platform": PLATFORM, "consoles": _load_consoles(),
                              "hub": HUB is not None,
                              "robot": session_mod.console_robot() if PLATFORM == "real" and HUB is None
                              else None})
        elif route == "/api/hub":
            self._serve_json({"hub": HUB is not None, "robots": HUB.robots if HUB else []})
        elif route == "/api/packages":
            self._serve_json(_load_packages())
        elif route == "/api/surface_classes":
            self._serve_json(_load_surface_classes())
        elif route == "/api/version":
            now = _git_state()
            self._serve_json({**now, "started": _STARTED,
                              "restart_needed": now["commit"] != _STARTED["commit"]})
        elif route == "/api/commsim/events":
            self._serve_commsim_events()
        elif route == "/api/session":
            self._with_control(lambda: self._serve_json(SESSIONS.status()))
        elif route == "/api/session/log":
            self._with_control(self._serve_log)
        elif route == "/api/worlds":
            self._serve_json({"worlds": simtest_world.list_worlds()})
        elif route == "/api/tests":
            self._serve_json({"tests": simtest_spec.listed_tests(),
                              "metrics": simtest_metrics.catalog(),
                              "control": TESTS is not None})
        elif route == "/api/tests/results":
            self._serve_json({"results": simtest_report.recent(simtest_spec.RESULTS_DIR)})
        elif route == "/api/tests/report":
            self._serve_test_report()
        elif route == "/api/tests/run":
            self._with_tests(lambda: self._serve_run_state(TESTS))
        elif route == "/api/fleetsim/runs":
            self._serve_json({"runs": fleetsim_replay.list_runs(),
                              "benches": fleetsim_replay.list_benches()})
        elif route == "/api/fleetsim/bench":
            self._serve_fleetsim_bench()
        elif route == "/api/fleetsim/run":
            self._serve_fleetsim_run()
        elif route == "/api/fleetsim/scenarios":
            self._serve_json({**fleetsim_runner.catalog(), "control": FLEET is not None})
        elif route == "/api/fleetsim/launch":
            self._with_fleet(lambda: self._serve_run_state(FLEET))
        elif route == "/api/fleetsim/editor":
            self._serve_json({**fleetsim_editor.catalog(), "control": FLEET is not None})
        elif route == "/api/fleetsim/editor/scenario":
            self._serve_scenario_file()
        elif route == "/api/drive":
            self._serve_drive_state()
        elif route == "/api/drive/frame":
            self._with_drive(self._serve_drive_frame)
        elif route == "/api/snapshot":
            self._serve_snapshot()
        elif route == "/":
            # The operator view is the only GUI (the per-robot dashboard,
            # index.html + app.js, was removed 2026-10-23).
            self.path = "/operator.html"
            if HUB is not None:
                self._serve_hub_page()
                return
            super().do_GET()
        else:
            super().do_GET()

    def do_POST(self):
        route = urlsplit(self.path).path
        if self._hub_console("POST"):
            return
        if route == "/api/session/start":
            self._with_control(self._start_session)
        elif route == "/api/session/stop":
            self._with_control(lambda: self._serve_json(SESSIONS.stop()))
        elif route == "/api/session/finish":
            self._with_control(self._finish_session)
        elif route == "/api/robot/poweroff":
            self._robot_poweroff()
        elif route == "/api/nav_waypoints":
            self._save_nav_waypoints()
        elif route == "/api/comms_gateway":
            self._save_comms_gateway()
        elif route == "/api/packages":
            self._save_package()
        elif route == "/api/commsim/cmd":
            self._commsim_cmd()
        elif route == "/api/launch/preview":
            self._preview_launch()
        elif route == "/api/presets":
            self._with_control(self._save_preset)
        elif route == "/api/map/save":
            self._with_control(self._save_map)
        elif route == "/api/map/clear":
            self._with_control(self._clear_map)
        elif route == "/api/map/load":
            self._with_control(self._load_map)
        elif route == "/api/map/mode":
            self._with_control(self._set_map_mode)
        elif route == "/api/tests/run":
            self._with_tests(self._start_test)
        elif route == "/api/tests/cancel":
            self._with_tests(lambda: self._serve_json(TESTS.cancel()))
        elif route == "/api/fleetsim/launch":
            self._with_fleet(self._start_fleetsim)
        elif route == "/api/fleetsim/cancel":
            self._with_fleet(lambda: self._serve_json(FLEET.cancel()))
        elif route == "/api/fleetsim/editor/check":
            self._check_scenario()
        elif route == "/api/fleetsim/editor/save":
            self._with_fleet(self._save_scenario)
        elif route == "/api/drive/start":
            self._with_drive(lambda: self._serve_json(DRIVE.start()))
        elif route == "/api/drive/stop":
            self._with_drive(lambda: self._serve_json(DRIVE.stop()))
        elif route == "/api/drive/cmd":
            self._with_drive(self._drive_cmd)
        elif route == "/api/drive/robot/start":
            self._with_drive(lambda: self._serve_json(DRIVE.start_robot()))
        elif route == "/api/drive/robot/stop":
            self._with_drive(lambda: self._serve_json(DRIVE.stop_robot()))
        elif route == "/api/drive/pick/start":
            self._with_drive(lambda: self._serve_json(DRIVE.start_pick()))
        elif route == "/api/drive/pick/stop":
            self._with_drive(lambda: self._serve_json(DRIVE.stop_pick()))
        elif route == "/api/drive/pick":
            self._with_drive(lambda: self._serve_json(DRIVE.pick()))
        elif route == "/api/drive/abort":
            self._with_drive(lambda: self._serve_json(DRIVE.abort()))
        else:
            self._serve_error(404, f"no such endpoint: {route}")

    # -- Drive view (real base + D435, webui/drive_proxy.py) ----------------

    def _drive_allowed(self) -> str | None:
        """None if this request may drive the robot, else why not."""
        if DRIVE is None:
            return "drive is off: start serve.py with --drive on the machine the robot is plugged into"
        if self.client_address[0] not in ("127.0.0.1", "::1", "::ffff:127.0.0.1"):
            return "drive answers only a browser on the robot's own machine (localhost)"
        if any(self.headers.get(h) for h in PROXY_HEADERS):
            return "drive is not available through a proxy or Funnel URL: open http://localhost:<port>/"
        return None

    def _with_drive(self, fn) -> None:
        why = self._drive_allowed()
        if why:
            self._serve_error(403, why)
            return
        fn()

    def _serve_drive_state(self):
        why = self._drive_allowed()
        if why:
            self._serve_json({"enabled": False, "reason": why})
            return
        self._serve_json({"enabled": True, **DRIVE.state()})

    def _serve_drive_frame(self):
        jpeg = DRIVE.frame()
        if jpeg is None:
            self._serve_error(503, "no camera frame")
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.end_headers()
        self.wfile.write(jpeg)

    def _serve_hub_page(self):
        """operator.html with the fleet (webui/hub.py) set before its scripts run."""
        html = hub_mod.inject((WEBUI_DIR / "operator.html").read_text(), HUB.robots).encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(html)))
        self.end_headers()
        self.wfile.write(html)

    def _serve_snapshot(self):
        topic = parse_qs(urlsplit(self.path).query).get("topic", [""])[0]
        if not SNAPSHOTS.valid_topic(topic):
            self._serve_error(400, "bad topic")
            return
        # The hub asks the topic's robot's own console; a robot's console asks its web_video_server.
        jpeg = HUB.snapshot(topic) if HUB is not None else SNAPSHOTS.get(topic)
        if jpeg is None:
            # The tile's onerror retries in 3 s; 502 says it's upstream, not us.
            self._serve_error(502, "no frame from web_video_server")
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.end_headers()
        self.wfile.write(jpeg)

    def _drive_cmd(self):
        body = self._read_json_body()
        if body is None:
            return
        self._serve_json(DRIVE.cmd(body.get("x", 0), body.get("y", 0), body.get("w", 0)))

    # -- config endpoints --------------------------------------------------

    def _serve_demo_tasks(self):
        # Canned task list for one-click demos (configs/demo_tasks.yaml). Read
        # here only; the dashboard dispatches each entry through the normal
        # /<robot>/dispatch_task path, so there is no server-side task state.
        # Missing file is not an error — a deployment may simply carry no demo
        # list; serve an empty list so the button just says so.
        tasks = []
        if DEMO_TASKS_CONFIG.exists():
            with open(DEMO_TASKS_CONFIG) as f:
                tasks = (yaml.safe_load(f) or {}).get("tasks") or []
        self._serve_json({"tasks": [t for t in tasks if isinstance(t, dict)]})

    # -- launch form -------------------------------------------------------

    def _serve_launch_options(self, console_error: str | None = None):
        """Everything the Scenarios tab's form needs to draw itself.

        Readable without --control (like /api/scenarios), so the form still
        shows what COULD be launched — and why it can't — when the console
        is down.
        """
        roster = ["robot_0"]
        if PLATFORM == "real":
            roster = [session_mod.console_robot()["id"]]
        elif ROBOTS_CONFIG.exists():
            with open(ROBOTS_CONFIG) as f:
                roster = [r["id"] for r in yaml.safe_load(f)["robots"]]
        maps = []
        for m in maps_lib.list_maps():
            wp = maps_lib.MAPS_DIR / m["name"] / maps_lib.MAP_WAYPOINTS_NAME
            try:
                n_wp = len(json.loads(wp.read_text()).get("waypoints", [])) if wp.is_file() else 0
            except (OSError, ValueError):
                n_wp = 0
            maps.append({
                "name": m["name"], "title": m.get("title") or m["name"],
                "db_state": m.get("db_state"), "error": m.get("error"),
                "free_m2": (m.get("coverage") or {}).get("free_m2"),
                "scene": m.get("scene"), "waypoints": n_wp,
            })
        presets = []
        for sc in session_mod.load_scenarios():
            if sc["platform"] not in (PLATFORM, None):
                continue
            entry = {"name": sc["name"], "title": sc["title"], "status": sc["status"],
                     "description": sc["description"], "origin": sc.get("origin", "file")}
            if sc["status"] == "invalid":
                entry["reason"] = sc.get("error")
            else:
                entry.update(session_mod.run_to_config(sc["run"], sc["platform"],
                                                       sc["capture"]["bag"]))
            presets.append(entry)
        working = session_mod.working_db_path("robot_0")
        self._serve_json({
            "control": SESSIONS is not None,
            "platform": PLATFORM,
            "fields": sorted(session_mod.CONFIG_KEYS[PLATFORM]),
            "defaults": {k: v for k, v in session_mod.CONFIG_DEFAULTS.items()
                         if k in session_mod.CONFIG_KEYS[PLATFORM]},
            "scenes": ["nvidia", "primitive"],
            "roster": roster,
            "maps": maps,
            "working_db": {"path": str(working), "exists": working.exists()},
            "working_waypoints": len(maps_lib.read_working_waypoints(PLATFORM)),
            "presets": presets,
            "worlds": simtest_world.list_worlds(),
            # The hub's own options standing in for a robot console that didn't answer.
            **({"control": False, "console_error": console_error} if console_error else {}),
        })

    def _preview_launch(self):
        # Not behind --control: it launches nothing, and the form should be
        # able to explain itself even with the console down.
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(session_mod.preview_config(body.get("config") or {}, PLATFORM))
        except session_mod.ScenarioError as exc:
            self._serve_error(400, str(exc))
        except (TypeError, ValueError) as exc:
            self._serve_error(400, f"bad setting: {exc}")

    def _save_preset(self):
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(session_mod.write_preset(
                str(body.get("name", "")), body.get("config") or {}, PLATFORM,
                title=body.get("title"), description=body.get("description"),
                overwrite=bool(body.get("overwrite"))))
        except session_mod.ScenarioError as exc:
            self._serve_error(400, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to write preset: {exc}")

    def _save_nav_waypoints(self):
        # Storage lives in maps_lib (data/nav_waypoints.json, the WORKING set,
        # which the session switches per map; an edit to a saved map's set is
        # written through to maps/<name>/waypoints.json). Not behind --control:
        # it only rewrites small JSON files and
        # needs no ROS shell, so the plain dashboard can place pins too. The
        # client always sends the full list (last write wins) — two operators
        # editing at once is not a case worth a merge protocol.
        body = self._read_json_body()
        if body is None:
            return
        if HUB is not None:
            # The hub keeps no pins of its own: they belong to the map a robot runs (webui/hub.py).
            code, out = HUB.waypoints(body)
            if code != 200:
                self._serve_error(code, out.get("error") or f"robot console said {code}")
                return
            self._serve_json(out)
            return
        try:
            maps_lib.write_working_waypoints(PLATFORM, body.get("waypoints"))
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
            return
        self._serve_json(_load_nav_waypoints())

    def _save_comms_gateway(self):
        # Same deal as the waypoints: one small JSON file under data/, no
        # --control needed, last write wins.
        body = self._read_json_body()
        if body is None:
            return
        try:
            gw = _validate_gateway(body.get("gateway"))
        except ValueError as exc:
            self._serve_error(400, str(exc))
            return
        all_ = _read_comms_gateways()
        all_[PLATFORM] = gw
        try:
            COMMS_GATEWAY_FILE.parent.mkdir(parents=True, exist_ok=True)
            tmp = COMMS_GATEWAY_FILE.with_suffix(".tmp")
            tmp.write_text(json.dumps(all_, indent=2) + "\n")
            tmp.replace(COMMS_GATEWAY_FILE)
        except OSError as exc:
            self._serve_error(500, f"failed to save the gateway: {exc}")
            return
        self._serve_json(_load_comms_gateway())

    def _save_package(self):
        # One box per request ({op: upsert, box, was?} or {op: delete, id}), not the whole list
        # like the waypoints: two operators adding different boxes must not drop each other's.
        # Not behind --control either: it rewrites one config file and no process starts. The
        # lock makes read-modify-write one step (ThreadingHTTPServer); box_registry.write is a
        # rename, so a pick reading it meanwhile sees the old file or the new one.
        body = self._read_json_body()
        if body is None:
            return
        with _PACKAGES_LOCK:
            try:
                boxes = box_registry.read(PACKAGES_FILE)
            except FileNotFoundError:
                boxes = [dict(b) for b in box_registry.DEFAULT_BOXES]
            except (OSError, box_registry.RegistryError) as exc:
                # a hand edit that doesn't validate: saving on top would replace it with the
                # defaults plus this one change, and the operator would never know
                self._serve_error(409, f"{PACKAGES_FILE.name} doesn't validate ({exc}): fix it by hand first")
                return
            try:
                boxes = box_registry.apply(boxes, body.get("op"), body.get("box"),
                                           body.get("id"), body.get("was"))
                box_registry.write(boxes, PACKAGES_FILE)
            except box_registry.RegistryError as exc:
                self._serve_error(400, str(exc))
                return
            except OSError as exc:
                self._serve_error(500, f"failed to save {PACKAGES_FILE.name}: {exc}")
                return
        self._serve_json(_load_packages())

    # -- comms overlay: the commsim model (commsim/viz/demo.py) ------------
    # Server-Sent Events out, JSON commands in. ThreadingHTTPServer gives each
    # stream its own thread; it ends when the page goes away (BrokenPipe).

    def _serve_commsim_events(self):
        try:
            hub = _commsim_hub()
        except Exception as exc:  # commsim missing or its config broken: say so, don't 500 the page
            self._serve_error(503, f"comms model unavailable: {type(exc).__name__}: {exc}")
            return
        q = hub.subscribe()
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        try:
            while True:
                try:
                    self.wfile.write(f"data: {q.get(timeout=5.0)}\n\n".encode())
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            hub.unsubscribe(q)
            self.close_connection = True

    def _commsim_cmd(self):
        body = self._read_json_body(limit=MAX_COMMSIM_BODY_BYTES)
        if body is None:
            return
        if body.get("op") not in COMMSIM_OPS:
            self._serve_error(400, f"unknown comms model op: {body.get('op')!r}")
            return
        try:
            hub = _commsim_hub()
        except Exception as exc:
            self._serve_error(503, f"comms model unavailable: {type(exc).__name__}: {exc}")
            return
        hub.cmds.put(body)  # applied on the model's own thread; bad fields come back as an error event
        self._serve_json({"ok": True})

    def _serve_robots(self):
        if HUB is not None:
            ids = [r["id"] for r in HUB.robots]
            self._serve_json({"default": ids[0] if ids else "robot_0", "robots": ids, "configured": ids})
            return
        # configs/robots.yaml is the fleet roster (ids + per-scene spawn
        # poses); the dashboard only needs the id list, so reduce each
        # `robots:` entry ({id, spawn}) to its id here. Missing file degrades
        # to the single-robot default rather than erroring the whole page.
        if ROBOTS_CONFIG.exists():
            with open(ROBOTS_CONFIG) as f:
                raw = yaml.safe_load(f)
            robots = raw["robots"]
            # On the robot, only ids with a `real` spawn entry exist in
            # hardware; listing the sim-only ones would offer a switcher
            # entry whose topics nothing publishes.
            # Two real robots since 2026-12-03, each with its own Jetson and console: a robot's
            # console lists only itself (session.console_robot), not every robot with a `real`
            # entry, or the worker's page would offer the support robot's dead topics.
            mine = session_mod.console_robot()["id"] if PLATFORM == "real" else None
            if PLATFORM == "real":
                robots = [r for r in robots if r.get("id") == mine]
            ids = [r["id"] for r in robots]
            # The roster is every robot this CONFIG knows; a running session
            # may use fewer. Listing the roster made a 1-robot run offer
            # robot_1 in the switcher (a page of dead topics) and label the
            # map "2 robots". So narrow to the live session when there is one
            # — same derivation as run_demo.sh: explicit robot_ids, else the
            # first --robots N of the roster, in roster order.
            live = _session_robot_ids(ids)
            # With no session, the fleet a run brings up when it doesn't say
            # (run_demo.sh --robots default), not every robot the roster can
            # place: the roster grew past the usual fleet for scale and comms
            # tests (2026-10-24), and an idle page listing six robots, four of
            # them never started, reads as four dead robots.
            if not live and PLATFORM != "real":
                live = ids[:int(raw.get("default_robots") or len(ids))]
            data = {
                "default": mine or raw["default"],
                "robots": live or ids,
                "configured": ids,
            }
        else:
            data = {"default": "robot_0", "robots": ["robot_0"]}
        self._serve_json(data)

    def _serve_scenarios(self):
        # Readable without --control on purpose: the tab can then show what
        # the suite contains, and explain that the console isn't running,
        # instead of rendering an empty page.
        # Only this platform's scenarios: the same dashboard is served by the
        # desktop console (Isaac) and the robot's (Jetson), and a card that can
        # never start here is noise. Invalid files (platform None) stay listed
        # on both — a scenario that won't load should say why wherever you look.
        scenarios = [s for s in session_mod.load_scenarios()
                     if s["platform"] in (PLATFORM, None)]
        # And on a robot, only its role's: the support robot can't run the camera stack, and
        # the worker has no use for the camera-less one.
        if HUB is not None:
            # Scenarios run on each robot's own console; the hub starts none.
            scenarios = []
        elif PLATFORM == "real":
            role = session_mod.console_robot()["role"]
            scenarios = [s for s in scenarios if s["platform"] is None or s.get("role") == role]
        self._serve_json({
            "control": SESSIONS is not None,
            "platform": PLATFORM,
            "scenarios": scenarios,
        })

    def _serve_maps(self):
        # Readable without --control for the same reason /api/scenarios is: the
        # Scenarios tab's map picker should show what the library contains and
        # explain that the console isn't running, rather than render empty.
        self._serve_json({
            "control": SESSIONS is not None,
            # The splat worker on the workstation reads this to pick each
            # robot's anchor (spawn.real vs the manifest's scene).
            "platform": PLATFORM,
            "dir": str(maps_lib.MAPS_DIR),
            "maps": maps_lib.list_maps(),
        })

    def _serve_map_db(self, name: str):
        """Stream one robot's pose graph out of the library, read-only.

        The splat worker (splat/worker.py, on the workstation) pulls a Jetson
        map through this — the one thing the reconstruction ever needs from
        the robot, and only after the run, never while it drives. Readable
        without --control like /api/maps: it can't start or change anything,
        and the tailnet is the perimeter either way.

        Refuses anything but a "complete" DB: a "pending" entry has no pose
        graph yet, and an unfetched git-lfs pointer would hand the worker 130
        bytes that sqlite then chokes on far away from the cause.
        """
        robot = parse_qs(urlsplit(self.path).query).get("robot", [None])[0]
        try:
            manifest = maps_lib.read_manifest(name)   # NAME_RX + confinement
        except maps_lib.MapError as exc:
            self._serve_error(404, str(exc))
            return
        dbs = manifest.get("dbs") or {}
        rid = robot or manifest.get("primary_robot_id", "robot_0")
        entry = dbs.get(rid)
        if entry is None:
            self._serve_error(404, f"map {name!r} has no pose graph for {rid!r} "
                                   f"(has: {', '.join(sorted(dbs)) or 'none'})")
            return
        if entry["state"] != "complete":
            self._serve_error(409, f"map {name!r} {rid} pose graph is {entry['state']!r}")
            return
        path = maps_lib.resolve_dir(name) / Path(entry["file"]).name
        try:
            size = path.stat().st_size
            f = open(path, "rb")
        except OSError as exc:
            self._serve_error(500, f"can't open {path.name}: {exc}")
            return
        with f:
            self.send_response(200)
            self.send_header("Content-Type", "application/vnd.sqlite3")
            self.send_header("Content-Length", str(size))
            self.send_header("Content-Disposition", f'attachment; filename="{name}_{rid}.db"')
            self.end_headers()
            try:
                shutil.copyfileobj(f, self.wfile, 1 << 20)
            except (BrokenPipeError, ConnectionResetError):
                pass   # worker cancelled mid-download; nothing to clean up here

    def _serve_splat_config(self):
        # The worker URL, and which maps the Reconstruction offers on THIS console's
        # platform (splat.yaml `reconstruction`): everything else in splat.yaml is the
        # workstation's business. A missing file just means "no worker known".
        url, maps, default = None, None, None
        if SPLAT_CONFIG.exists():
            with open(SPLAT_CONFIG) as f:
                cfg = yaml.safe_load(f) or {}
            url = cfg.get("worker_url")
            mine = (cfg.get("reconstruction") or {}).get(PLATFORM) or {}
            if isinstance(mine.get("maps"), list):
                maps = [str(m) for m in mine["maps"]]
            if isinstance(mine.get("default"), str):
                default = mine["default"]
        self._serve_json({"worker_url": url, "platform": PLATFORM,
                          "maps": maps, "default_map": default})

    # -- session endpoints -------------------------------------------------

    def _serve_log(self):
        query = parse_qs(urlsplit(self.path).query)
        raw = query.get("offset", [None])[0]
        try:
            offset = int(raw) if raw is not None else None
        except ValueError:
            self._serve_error(400, "offset must be an integer")
            return
        self._serve_json(SESSIONS.log_tail(offset))

    def _start_session(self):
        body = self._read_json_body()
        if body is None:
            return
        # Two shapes: {config} from the launch form, or {scenario, overrides}
        # (a preset by name — sim_ctl.sh and older pages).
        config = body.get("config")
        name = body.get("scenario")
        if config is not None:
            if not isinstance(config, dict):
                self._serve_error(400, "config must be an object")
                return
        elif not isinstance(name, str):
            self._serve_error(400, "scenario must be a string (or send a config)")
            return
        overrides = body.get("overrides") or {}
        if not isinstance(overrides, dict):
            self._serve_error(400, "overrides must be an object")
            return
        try:
            self._serve_json(SESSIONS.start(name, overrides, force=bool(body.get("force")),
                                            config=config))
        except session_mod.SessionConflict as exc:
            self._serve_error(409, str(exc))
        except session_mod.ScenarioError as exc:
            self._serve_error(400, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to launch: {exc}")

    def _save_map(self):
        """Save the running session's map into the library under a name.

        Blocking: map_saver_cli plus a VACUUMed multi-hundred-MB sqlite copy
        takes tens of seconds, and the answer the dashboard needs — did the
        pose graph make it in, or is it still pending? — isn't knowable until
        it finishes. ThreadingHTTPServer keeps the rest of the UI responsive
        meanwhile.
        """
        body = self._read_json_body()
        if body is None:
            return
        name = body.get("name")
        if not isinstance(name, str):
            self._serve_error(400, "name must be a string")
            return
        try:
            manifest = session_mod.save_map_blocking(
                name,
                robot_id=body.get("robot_id") or "robot_0",
                title=body.get("title"),
                description=body.get("description"),
            )
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
            return
        except OSError as exc:
            self._serve_error(500, f"failed to save map: {exc}")
            return
        self._serve_json(manifest)

    def _finish_session(self):
        """Save the running session into maps/<name>, then stop it."""
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(SESSIONS.finish(
                str(body.get("name", "")), body.get("robot_id") or "robot_0"))
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
        except session_mod.SessionConflict as exc:
            self._serve_error(409, str(exc))

    def _robot_poweroff(self):
        """Stop the robot stack, then ask the host to shut the Jetson down."""
        if HUB is not None:
            # The hub isn't a robot: a request file here would power nothing off, or worse,
            # the hub machine if it ever ran the robot's host setup.
            self._serve_error(409, "power off from the robot's own console, not the fleet hub")
            return
        if PLATFORM != "real":
            self._serve_error(409, "power off is only for the robot's own console (REAL)")
            return
        # Asked to stop first so the bag and maps close while the stack still runs; the
        # shutdown's own `jetson.sh stop` (sortbots-console.service) finishes the job.
        if SESSIONS is not None:
            SESSIONS.stop()
        try:
            POWEROFF_REQUEST.parent.mkdir(parents=True, exist_ok=True)
            POWEROFF_REQUEST.write_text("operator view\n")
        except OSError as exc:
            self._serve_error(500, f"couldn't ask the host to power off: {exc}")
            return
        self._serve_json({"ok": True})

    def _clear_map(self):
        """Wipe the live map (RTAB-Map reset + odometry reset)."""
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(session_mod.clear_map_blocking(body.get("robot_id") or "robot_0"))
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to clear map: {exc}")

    def _session_id(self):
        return (SESSIONS.status() or {}).get("session_id")

    def _serve_map_mode(self):
        """{"mode": "localize" | "mapping" | null}: null = never switched in this session, so
        whatever the scenario started it in (the session's run.localize)."""
        rid = parse_qs(urlsplit(self.path).query).get("robot_id", ["robot_0"])[0]
        self._serve_json({"mode": session_mod.map_mode(rid, self._session_id()), "robot_id": rid})

    def _set_map_mode(self):
        """Localize only <-> mapping, live (RTAB-Map's set_mode_* services)."""
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(session_mod.set_map_mode_blocking(
                str(body.get("mode", "")), body.get("robot_id") or "robot_0", self._session_id()))
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to switch the map mode: {exc}")

    def _load_map(self):
        """Load a library entry into the running RTAB-Map (from a copy)."""
        body = self._read_json_body()
        if body is None:
            return
        name = body.get("name")
        if not isinstance(name, str):
            self._serve_error(400, "name must be a string")
            return
        try:
            out = session_mod.load_map_blocking(name, body.get("robot_id") or "robot_0")
            if body.get("mode") in session_mod.MAP_MODES:
                out.update(session_mod.set_map_mode_blocking(
                    body["mode"], out["robot_id"], self._session_id()))
            self._serve_json(out)
        except maps_lib.MapError as exc:
            self._serve_error(400, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to load map: {exc}")

    # -- tests (scripts/simtest.py) ------------------------------------------

    def _serve_test_report(self):
        """report.md of one result dir, by its directory NAME only."""
        name = parse_qs(urlsplit(self.path).query).get("dir", [""])[0]
        # <UTC stamp>_<test name>: no `/` or `..`, so it can't leave RESULTS_DIR.
        if not re.match(r"^\d{8}T\d{6}Z_[a-z0-9][a-z0-9_-]{0,63}$", name):
            self._serve_error(400, "dir must be a result directory name")
            return
        path = simtest_spec.RESULTS_DIR / name / "report.md"
        if not path.is_file():
            self._serve_error(404, f"no report for {name} (still running?)")
            return
        self._serve_json({"dir": name, "markdown": path.read_text()})

    def _serve_run_state(self, runner):
        query = parse_qs(urlsplit(self.path).query)
        raw = query.get("offset", [None])[0]
        try:
            offset = int(raw) if raw is not None else None
        except ValueError:
            self._serve_error(400, "offset must be an integer")
            return
        self._serve_json(runner.status(offset))

    def _start_test(self):
        body = self._read_json_body()
        if body is None:
            return
        # A test starts its own sessions; one already up would be torn down
        # under whoever is using it. simtest.py refuses too — say so here,
        # where the user clicked, instead of in a log line.
        if SESSIONS.is_busy():
            self._serve_error(409, "a session is running — stop it before running a test")
            return
        try:
            self._serve_json(TESTS.start(body.get("name"), body.get("repeats"),
                                         body.get("variant")))
        except simtest_spec.SpecError as exc:
            self._serve_error(400, str(exc))
        except RuntimeError as exc:
            self._serve_error(409, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to launch: {exc}")

    # -- fleet replay (fleetsim/replay.py) --------------------------------------

    def _serve_fleetsim_run(self):
        """One recorded fleetsim run, packed whole for the page to scrub.
        Readable without --control, like /api/tests/results: it only reads
        data/fleetsim/, by a run's directory NAME or bench/<bench>/<run>
        (fleetsim_replay.valid_ref: DIR_RX at every level, nothing that
        resolves outside data/fleetsim/)."""
        name = parse_qs(urlsplit(self.path).query).get("dir", [""])[0]
        try:
            packed = fleetsim_replay.pack(name)
        except fleetsim_replay.ReplayError as exc:
            self._serve_error(400 if not fleetsim_replay.valid_ref(name) else 409, str(exc))
            return
        except FileNotFoundError as exc:
            self._serve_error(404, str(exc))
            return
        # Megabytes of JSON for a big fleet, over Tailscale Funnel to a phone:
        # gzip takes a 50-robot run from ~4 MB to under 1 MB.
        self._serve_json(packed, gzip_ok=True)

    def _serve_fleetsim_bench(self):
        """One bench's runs (data/fleetsim/bench/NAME/), listed when the Tests
        tab opens that bench: a suite can be hundreds of runs, too many to
        read on every refresh of the list."""
        name = parse_qs(urlsplit(self.path).query).get("dir", [""])[0]
        try:
            self._serve_json({"dir": name, "runs": fleetsim_replay.list_bench(name)})
        except fleetsim_replay.ReplayError as exc:
            self._serve_error(400, str(exc))
        except FileNotFoundError as exc:
            self._serve_error(404, str(exc))

    def _start_fleetsim(self):
        body = self._read_json_body()
        if body is None:
            return
        try:
            self._serve_json(FLEET.start(body.get("name"), body.get("robots"), body.get("seed"),
                                         body.get("duration"), body.get("sets")))
        except fleetsim_runner.ScenarioError as exc:
            self._serve_error(400, str(exc))
        except RuntimeError as exc:
            self._serve_error(409, str(exc))
        except OSError as exc:
            self._serve_error(500, f"failed to launch: {exc}")

    # -- scenario editor (webui/fleetsim_editor.py) -----------------------------

    def _serve_scenario_file(self):
        name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
        try:
            self._serve_json(fleetsim_editor.read(name))
        except fleetsim_editor.EditorError as exc:
            self._serve_json({"error": str(exc), "where": exc.where}, code=exc.code)

    def _check_scenario(self):
        # Not behind --control: it changes nothing. It does start a child to
        # build the floor; fleetsim_editor runs one at a time, size-checked
        # and time- and memory-limited, because this route is public.
        body = self._read_json_body(fleetsim_editor.MAX_BODY_BYTES)
        if body is None:
            return
        try:
            out = fleetsim_editor.check(body.get("scenario"), grid=body.get("grid") is True)
        except fleetsim_editor.EditorError as exc:
            self._serve_json({"error": str(exc), "where": exc.where}, code=exc.code)
            return
        self._serve_json(out, gzip_ok=True)  # a floor's grid can be a few hundred kB

    def _save_scenario(self):
        body = self._read_json_body(fleetsim_editor.MAX_BODY_BYTES)
        if body is None:
            return
        try:
            self._serve_json(fleetsim_editor.save(body))
        except fleetsim_editor.EditorError as exc:
            self._serve_json({"error": str(exc), "where": exc.where}, code=exc.code)
        except OSError as exc:
            self._serve_error(500, f"couldn't write the scenario: {exc.strerror}")

    # -- plumbing ----------------------------------------------------------

    def _with_fleet(self, fn):
        if FLEET is None:
            self._serve_error(
                503,
                "fleet sim runs need the sim dashboard console (scripts/run_console.sh) — "
                "or run them from a terminal: python3 -m fleetsim run NAME",
            )
            return
        fn()

    def _with_tests(self, fn):
        if TESTS is None:
            self._serve_error(
                503,
                "test runs need the sim dashboard console (scripts/run_console.sh) — "
                "or run them from a terminal: scripts/simtest.py run NAME",
            )
            return
        fn()

    def _with_control(self, fn):
        if SESSIONS is None:
            self._serve_error(
                503,
                "the dashboard console is not running — start it with "
                "scripts/run_console.sh to launch scenarios from here",
            )
            return
        fn()

    def _read_json_body(self, limit: int = MAX_BODY_BYTES):
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            self._serve_error(400, "bad Content-Length")
            return None
        if length > limit:
            self._serve_error(413, "request body too large")
            return None
        raw = self.rfile.read(length) if length else b"{}"
        try:
            body = json.loads(raw or b"{}")
        except ValueError:
            self._serve_error(400, "body must be JSON")
            return None
        if not isinstance(body, dict):
            self._serve_error(400, "body must be a JSON object")
            return None
        return body

    def _serve_json(self, obj, code: int = 200, gzip_ok: bool = False) -> None:
        body = json.dumps(obj, separators=(",", ":") if gzip_ok else None).encode("utf-8")
        zipped = gzip_ok and len(body) > 4096 and "gzip" in (self.headers.get("Accept-Encoding") or "")
        if zipped:
            body = gzip.compress(body, 5)
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        if zipped:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_error(self, code: int, message: str) -> None:
        self._serve_json({"error": message}, code=code)

    def log_message(self, fmt, *args):
        pass  # SimpleHTTPRequestHandler logs every request to stderr; noisy for a dashboard.


def main() -> None:
    global SESSIONS, PLATFORM, TESTS, FLEET, DRIVE, HUB

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument(
        "--platform", choices=session_mod.PLATFORMS, default=None,
        help="sim (desktop, Isaac) or real (robot Jetson); default: "
             "$SORTBOTS_PLATFORM, else real if /etc/nv_tegra_release exists, else sim",
    )
    parser.add_argument(
        "--control", action="store_true",
        help="enable the Scenarios tab's start/stop API (see this file's docstring)",
    )
    parser.add_argument(
        "--drive", action="store_true",
        help="enable the Drive view: live D435 + gamepad driving of the real omni base "
             "(scripts/drive_bridge.py in the lerobot env; localhost browsers only, docs/drive.md)",
    )
    parser.add_argument(
        "--hub", action="store_true",
        help="the fleet hub: one operator view connecting to every real robot's rosbridge "
             "(configs/consoles.yaml entries with a `robot:`; webui/hub.py). No control, no drive.",
    )
    args = parser.parse_args()

    if args.hub:
        if args.control or args.drive:
            parser.error("--hub serves the fleet page only: scenarios run on each robot's own console")
        HUB = hub_mod.Hub(hub_mod.load_robots(CONSOLES_FILE))
        print(f"fleet hub: {', '.join(f'{r['id']} at {r['rosbridge']}' for r in HUB.robots) or 'no robots'}")
        args.platform = "real"
    PLATFORM = args.platform or session_mod.detect_platform()
    if args.control:
        SESSIONS = session_mod.SessionManager(PLATFORM)
        if PLATFORM == "sim":
            TESTS = SimtestRunner(session_mod.clean_env)
            FLEET = fleetsim_runner.FleetsimRunner(session_mod.clean_env)
    if args.drive:
        DRIVE = DriveProxy()

    server = ThreadingHTTPServer((args.host, args.port), DashboardHandler)
    mode = "control" if args.control else "read-only"
    print(f"SortBots dashboard ({mode}, {PLATFORM}): http://{args.host}:{args.port}/")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if DRIVE is not None:
            DRIVE.stop()  # wheels to 0, torque off, bus and camera released
            if DRIVE.pick_running():
                DRIVE.stop_pick()  # a pick started from the page: its own quit, not a hang-up


if __name__ == "__main__":
    main()
