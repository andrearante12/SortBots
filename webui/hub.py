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
import urllib.parse
from pathlib import Path

import yaml

from snapshot_proxy import SnapshotProxy

ROSBRIDGE_PORT = 9090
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
