"""The fleet hub: one operator view for every real robot (serve.py --hub, 2026-12-06).

Each robot keeps its own stack and its own console on its own Jetson (ROS discovery stays
localhost-only there, on purpose). The hub serves the same operator view from a machine on
the tailnet (nucbox: scripts/hub.sh) and the PAGE connects to every robot's rosbridge
directly, routing each robot's /<id>/... topics to that robot's connection and fanning the
global ones (/tf, /map_anchors, /map, /fleet/*) in from all of them. Only what the page asks
for crosses the network: no DDS over Wi-Fi, no images it isn't showing.

The robots are configs/consoles.yaml's real entries that name a `robot:`; a robot's rosbridge
is its console's host on 9090. Camera frames come through the hub's /api/snapshot, which asks
that robot's console (its own snapshot proxy in front of its web_video_server).
"""
from __future__ import annotations

import json
import re
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

import yaml

from snapshot_proxy import SnapshotProxy

ROSBRIDGE_PORT = 9090
# Waypoints come from a robot's console, which knows the map the robot runs. Short, so a
# robot that's off costs the page's 10 s waypoint poll little before the next is tried.
WAYPOINTS_TIMEOUT_S = 2.0
# The launch form's calls, passed through to the robot's console (Hub.console_call). A start
# answers once the launcher is spawned, not when the stack is up, so 15 s is plenty.
CONSOLE_GET_TIMEOUT_S = 4.0
CONSOLE_POST_TIMEOUT_S = 15.0
# The routes the Session panel uses. Each robot's own console runs its own stack, so the hub
# starts nothing itself: before this (2026-12-08) its Session panel said "console isn't
# running" and Start did nothing, and a robot could only be started from its own page.
CONSOLE_ROUTES = {"GET": {"/api/launch/options", "/api/session", "/api/session/log"},
                  "POST": {"/api/launch/preview", "/api/session/start", "/api/session/stop",
                           "/api/session/finish"}}
ROBOT_RE = re.compile(r"^robot_[A-Za-z0-9_]+$")
TOPIC_ROBOT_RE = re.compile(r"^/(robot_[A-Za-z0-9_]+)/")
# Before roslib loads, so operator.js finds the fleet when it opens its connections.
INJECT_BEFORE = '<script src="vendor/roslib.min.js"></script>'


def load_robots(consoles_path: Path) -> list[dict]:
    """[{id, role, name, console, rosbridge}] for every real console that names its robot,
    in the file's order (the page's order). Entries without a valid robot id or an http(s)
    url are skipped: the page would turn them into a connection."""
    try:
        raw = yaml.safe_load(Path(consoles_path).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return []
    out, seen = [], set()
    for c in raw.get("consoles") or []:
        if not isinstance(c, dict) or c.get("platform") != "real":
            continue
        rid, url = c.get("robot"), c.get("url")
        if not (isinstance(rid, str) and ROBOT_RE.match(rid)) or rid in seen:
            continue
        if not (isinstance(url, str) and url.startswith(("http://", "https://"))):
            continue
        host = urllib.parse.urlsplit(url).hostname
        if not host:
            continue
        seen.add(rid)
        out.append({"id": rid, "role": c.get("role") if c.get("role") in ("worker", "support") else "worker",
                    "name": c.get("name") or rid, "console": url.rstrip("/"),
                    "rosbridge": f"ws://{host}:{ROSBRIDGE_PORT}"})
    return out


def inject(html: str, robots: list[dict]) -> str:
    """The page with `window.__sortbotsHub` set before its scripts run."""
    blob = json.dumps({"robots": robots}).replace("</", "<\\/")   # never end the script early
    tag = f"<script>window.__sortbotsHub = {blob};</script>\n"
    if INJECT_BEFORE in html:
        return html.replace(INJECT_BEFORE, tag + INJECT_BEFORE, 1)
    return html.replace("</head>", tag + "</head>", 1)


def robot_of_topic(topic: str) -> str | None:
    m = TOPIC_ROBOT_RE.match(topic or "")
    return m.group(1) if m else None


class ConsoleSnapshots(SnapshotProxy):
    """A robot console's /api/snapshot instead of web_video_server's /snapshot: the robot's
    own proxy already holds one upstream request per topic, and its 8080 isn't reachable
    from here anyway (only its console's port is meant to be)."""

    def url_for(self, topic: str) -> str:
        q = urllib.parse.urlencode({"topic": topic}, safe="/")
        return f"{self.base}/api/snapshot?{q}"


class Hub:
    def __init__(self, robots: list[dict]):
        self.robots = robots
        self.snapshots = {r["id"]: ConsoleSnapshots(r["console"]) for r in robots}

    def snapshot(self, topic: str) -> bytes | None:
        proxy = self.snapshots.get(robot_of_topic(topic) or "")
        return proxy.get(topic) if proxy is not None else None

    # -- waypoints: the robot console's, per map ----------------------------------------------
    # A waypoint is only meaningful in the map it was placed on, and only the robot's console
    # knows which map that is (its session picks the map's own set, webui/session.py
    # _apply_waypoint_policy). The hub kept its own data/nav_waypoints.json, so seh3040's A
    # and B showed on a fresh map's page and a task could be sent to them (2026-12-08). One
    # list for the page: the first console that answers, workers before the support robot
    # (it carries no camera map), the last one that answered tried first.
    def _waypoint_consoles(self) -> list[str]:
        order = sorted(self.robots, key=lambda r: r["role"] != "worker")
        urls = [r["console"] for r in order]
        last = getattr(self, "_wp_console", None)
        return ([last] + [u for u in urls if u != last]) if last in urls else urls

    def robot(self, robot_id: str | None) -> dict | None:
        """The robot by id, or the first worker (then the first robot) when none is named."""
        if robot_id:
            return next((r for r in self.robots if r["id"] == robot_id), None)
        return next((r for r in self.robots if r["role"] == "worker"), self.robots[0] if self.robots else None)

    def console_call(self, robot: dict, method: str, path: str, body: bytes | None = None) -> tuple[int, bytes]:
        """(status, JSON bytes) from that robot's console. Raises OSError when it doesn't answer;
        an HTTP error is the console's own answer and comes back as it is."""
        req = urllib.request.Request(f"{robot['console']}{path}", data=body, method=method,
                                     headers={"Content-Type": "application/json"} if body is not None else {})
        timeout = CONSOLE_POST_TIMEOUT_S if method == "POST" else CONSOLE_GET_TIMEOUT_S
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def session_with_reason(self, robot: dict, raw: bytes) -> bytes:
        """A robot console's /api/session answer, with `reason` filled in from that console's log
        tail when its run failed and the console predates the field (2026-12-08): the page's
        robot card shows it, and "run_robot.sh exited 1" alone didn't say a D435 was missing."""
        try:
            s = json.loads(raw)
        except ValueError:
            return raw
        if not isinstance(s, dict) or s.get("reason") or s.get("state") not in ("failed", "exited"):
            return raw
        from session import failure_reason_text   # here, not at the top: session pulls in numpy
        try:
            code, log = self.console_call(robot, "GET", "/api/session/log?offset=-1")
            reason = failure_reason_text(json.loads(log).get("text") or "") if code == 200 else None
        except (OSError, ValueError, AttributeError):
            return raw
        if not reason:
            return raw
        s["reason"] = reason
        return json.dumps(s).encode()

    def waypoints(self, body: dict | None = None) -> tuple[int, dict]:
        """(status, json): GET (body None) or POST the robot console's /api/nav_waypoints.
        503 when no robot console answers: the page then shows no pins, never stale ones."""
        data = None if body is None else json.dumps(body).encode()
        tried = []
        for url in self._waypoint_consoles():
            req = urllib.request.Request(f"{url}/api/nav_waypoints", data=data,
                                         headers={"Content-Type": "application/json"} if data else {})
            try:
                with urllib.request.urlopen(req, timeout=WAYPOINTS_TIMEOUT_S) as r:
                    out = json.loads(r.read())
                self._wp_console = url
                return 200, out
            except urllib.error.HTTPError as e:
                # The console answered and refused (a bad waypoint list): its words, not the next robot's.
                try:
                    out = json.loads(e.read())
                except ValueError:
                    out = {"error": f"robot console {url}: HTTP {e.code}"}
                self._wp_console = url
                return e.code, out
            except (OSError, ValueError) as e:
                tried.append(f"{url}: {e}")
        return 503, {"platform": "real", "waypoints": [], "map": None,
                     "error": ("no robot console answered: " + "; ".join(tried)) if tried else "no robots configured"}
