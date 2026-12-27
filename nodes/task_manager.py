#!/usr/bin/env python3
"""Per-robot task dispatch FSM for the SortBots warehouse demo.

Owns one robot's task queue and drives it through (nav-only: a task is a drive
to the pickup waypoint, a short pause, a drive to the dropoff waypoint, another
pause — no arm, nothing physically picked up):

    IDLE -> NAV_TO_PICKUP [-> AWAIT_PICK] -> PICKING -> NAV_TO_DROPOFF -> PLACING -> DONE
                 \\-> FAILED (nav abort/reject) <-/

AWAIT_PICK only for a dispatch with "await_pick": true (nodes/fleet_tasks.py
with confirmed picks): the robot stands at the shelf until `<robot>/pick_permit`
carries its task id, i.e. until a majority of the fleet has acknowledged that
this robot is taking the item (commsim protocol.py). Picking first let a robot
cut off by a split take an item the rest of the fleet then sent a second robot
for. fleet_tasks cancels the task if the permit can't come.

A "goto" task is the single-leg version, used by the operator view's move
queue: IDLE -> NAV_TO_GOAL -> DONE. Any task, queued or running, can be
dropped with `<robot>/cancel_task` (its id, or "all"); a running one ends in
CANCELLED.

PICKING and PLACING are fixed DWELL_SEC pauses standing in for loading and
unloading; the state names are kept so the dashboard's labels and status
stream don't change. Pickup and dropoff are plain named waypoints — the same
working set the operator edits on the map (data/nav_waypoints.json). Merged
2026-10-15 from the old `stations` concept, which carried dock + prop geometry
for a scripted arm pick this track no longer drives.

A PACKAGE task (`{"package": id, "place": {x, y, z, yaw}, ...}`) is the exception:
PICKING and PLACING are then a real exchange with the pick controller
(nodes/magnet_pick.py) instead of a dwell, so the magnet effector actually picks
and places it:

    task_manager --[[/<robot>/pick_request: JSON]]--> magnet_pick
    magnet_pick  --[[/<robot>/pick_result: "picked" | "placed" | "failed"]]--> task_manager

On the REAL robot (--platform real) a package task is the real pick's shape instead:
`{"package": label, "marker": 10, "pickup": wp, "dropoff": wp}`, and its other half is
nodes/arm_driver.py (scripts/pick_core.py), not magnet_pick:

    PICKING:  [zone survey] -> pick_request {"cmd": "auto", "id": marker, "task_id"}
              arm_driver picks that box into the robot's basket and answers "picked"
    then:     robot_mode_cmd {"mode": "nav"}, wait for /robot_mode to say nav (the pick
              leaves the robot in manipulation mode: mapping paused, the head off its pose)
    PLACING:  [zone survey] -> pick_request {"cmd": "unload", "id": marker, "task_id"}
              arm_driver puts it on the taught table pose and answers "placed"

The zone survey (nodes/zone_survey.py) looks round the stage pose with the head tilted down
before the arm and the pick's own base moves go to work: /zone_survey_cmd out,
/zone_survey_result back, and a survey that says the zone isn't seen or something stands
against the robot fails the task (docs/real-robot.md, "A package task"). It runs when the
task doesn't say "survey": false and a zone_survey node is subscribed; with none, it is
skipped with a warning, so the sim and a robot without it keep working. The state names
stay PICKING / PLACING (the dashboard's labels); `step` in the status says which part runs:
"survey", "pick", "nav_mode".

A package task's legs are each a name, a pose dict {name, x, y, yaw}, or null,
and null means "no Nav2 leg": the controller finds the package and docks on its
own (the robot starts wherever it is, which is the point of the pick tests). The
exchange has PICK_TIMEOUT_SEC as a safety net only. The controller runs its own
deadlines on SIM time and answers `failed` itself when it can't do the job, so a
plate out of reach ends the task in seconds, not minutes. A nav-only dispatch
never touches any of this.

A DROP task (`{"drop": {"x", "y", "cls"}}`, the operator view's Drop tool on the real
robot) sets the package in the body down on a table pinned on the map: the approach pose
beside the table's edge nearest the pin comes from /map (nodes/drop_approach.py), Nav2
drives there, then the arm finds a free spot on the table and places it (nodes/arm_driver.py):

    NAV_TO_DROPOFF -> PLACING -> DONE
    task_manager --[[/<robot>/arm_task: {"cmd": "drop", "task_id", "x", "y", "cls"}]]--> arm_driver
    arm_driver   --[[/<robot>/pick_result: {"task_id", "result"}]]--> task_manager

A drop task can also say where to park: `{"drop": {...}, "park": {"name", "x", "y", "yaw"}}`,
a waypoint with a place on a nearby surface (the 3D view's Reconstruction mode,
maps_lib.validate_waypoints `place`). Then Nav2 drives to that pose as the operator set it,
heading included, and drop_approach is not asked: the operator already chose the side of the
table to work from. The pose comes in the dispatch, not by name, so a waypoint saved a moment
before (its POST still in flight) can't race the file read.

Its own topic, not pick_request: there arm_driver takes {"cmd": "cancel"} from anyone and the
operator's own picks share it, so a task's cancel aborted whatever the arm was doing. On
arm_task a cancel names its task, and arm_driver stops only that one.

Talks to two things:
  - Nav2 (`launch/sortbots_nav2.launch.py`) via the `navigate_to_pose` action.
  - `nodes/explorer.py`, if it's running (optional; nothing below breaks if
    it isn't). Both nodes drive the same single-goal-at-a-time
    navigate_to_pose action server, so they arbitrate: this node subscribes
    `<robot>/explore_status` and refuses to pop the task queue while the
    explorer reports state "exploring", and it publishes "stop" on
    `<robot>/explore_cmd` the moment a task is dispatched during that state
    (see _on_explore_status / _on_dispatch). Nav2 itself would silently let
    a new goal preempt the old one either way — this gate exists so the
    explorer's own replan timer doesn't immediately fight back with another
    frontier goal. Once the queue drains it sends "start" again, but only if
    a task was what stopped it (nodes/explorer_handoff.py has the why).

No custom .msg/.srv package: the repo has no ament package scaffolding yet
(everything runs as loose scripts — see docs/setup.md), so task dispatch and
status both use std_msgs/String carrying JSON. Good enough for one robot;
would become a real message package if/when multi-robot dispatch lands.

Run (system ROS 2 Jazzy sourced, NOT the Isaac venv or conda):

    source /opt/ros/jazzy/setup.bash
    python3 nodes/task_manager.py --robot-id robot_0

Dispatch a task (Milestone 1 CLI path, no web UI needed):

    ros2 topic pub /robot_0/dispatch_task std_msgs/String \\
        '{data: "{\\"pickup\\": \\"A\\", \\"dropoff\\": \\"B\\"}"}' --once
    ros2 topic pub /robot_0/dispatch_task std_msgs/String \\
        '{data: "{\\"goto\\": \\"A\\"}"}' --once
    ros2 topic pub /robot_0/cancel_task std_msgs/String '{data: all}' --once

Watch it work:

    ros2 topic echo /robot_0/task_status
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
import uuid
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from explorer_handoff import ExplorerHandoff
from loc_status import LocTracker, incremental_from_param
from waypoints import Waypoint, home_of, load_waypoints, nav_waypoints_file

STATUS_HEARTBEAT_S = 2.0

# Named destinations: the working waypoint set the operator edits live on the
# map (data/nav_waypoints.json) — nodes/waypoints.py, shared with fleet_tasks.

# Nav-only tasks (no arm): on reaching the pickup, and again at the dropoff,
# pause this long to stand in for loading/unloading, then drive on. Steady
# clock, NOT sim time — it's a fixed dwell, not a distance deadline, so it must
# not stretch with the real-time factor (CLAUDE.md, on timers vs sim time).
DWELL_SEC = 2.0

# Nav2's action server exists (server_is_ready() is true) from configure, but it
# REJECTS goals until bt_navigator is active, which on a fresh 2-robot session can
# be a minute after the robot is visible ("Action server is inactive. Rejecting the
# goal.", 2026-10-21: the whole first demo phase failed on it). So a task whose
# first leg is rejected within this window goes back to the head of the queue and
# is retried every NAV_RETRY_SEC; after it, a rejection is a real failure.
NAV_STARTUP_GRACE_SEC = 90.0
NAV_RETRY_SEC = 3.0
# How long after stopping the explorer a task's first goal waits. The explorer reports "stopped"
# as it cancels its goal, and bt_navigator is then still halting that goal's tree: a goal sent
# into that lands in the pending slot and is aborted with the old one, so the task ended FAILED
# without moving (2026-12-21, Nav2 1.3.14's own action server with a 100 ms halt: every goal
# sent 20-100 ms after the cancel, none sent 150 ms after or later).
EXPLORER_HALT_SEC = 1.0

# Safety net for a package task's pick_request, wall seconds on the steady clock.
# Generous because the arm moves in SIM time (0.3-0.8x real time here) and a pick is
# a scan, a dock and two arm sequences; the controller's own sim-time deadlines are
# what normally end a stuck pick, long before this does.
PICK_TIMEOUT_SEC = 300.0

# The zone survey: ~6 head poses of a few seconds each (configs/zone_survey.yaml). Steady clock.
SURVEY_TIMEOUT_SEC = 90.0
# Real robot, after a pick: arm_driver takes a moment to leave manipulation mode (it refuses
# while the pick's thread is still winding down), so the request is re-sent until it holds.
MODE_TIMEOUT_SEC = 15.0
MODE_RESEND_SEC = 2.0


# A couple of words on a FAILED task_status (`brief`) for the operator view's task row, beside
# the full `reason` (its tooltip). Nav2's own word for an aborted goal is the error code of the
# BT node that failed (Jazzy: ComputePathToPose 2xx, FollowPath 1xx), carried in the result.
NAV_BRIEF = {203: "start off map", 204: "goal off map", 205: "start blocked", 206: "goal blocked",
             207: "plan timeout", 208: "no path", 104: "too slow", 105: "stuck", 106: "no safe move",
             107: "drive timeout"}


# A waypoint with heading "any" (nodes/waypoints.py): the goal's yaw is the bearing from the
# robot to it when the leg starts, so Nav2 arrives as it drove in instead of turning on the spot
# at the end; a fixed 0 deg had the robot dither at the pickup to face map +x, whichever way the
# box was (Jetson 2026-11-30). Nearer than this the bearing is noise: keep the robot's own yaw.
ANY_HEADING_MIN_M = 0.3
FEEDBACK_POSE_MAX_AGE_S = 120.0   # Nav2's last map-frame pose beats odometry's this long

# Seeing the box early, on the way to a pickup (real robot; arm_driver's package watch). Nav2's
# last metre by the box's table is where it turned off its path and dithered (2026-11-30), and
# the pick finds and lines up to the box itself from up to ~0.6 m and 120 deg away. So:
#   seen within EARLY_PICK_M: Nav2 is cancelled, the survey and the pick start from there;
#   seen further out (up to RETARGET_MAX_M): Nav2 is re-aimed once, at STAGE_M in front of the
#   box on the robot's side, facing it.
# A sighting counts once SEEN_AGREE of them agree within SEEN_AGREE_M (one frame can be wrong),
# and only with a map pose from Nav2's feedback this fresh (the box is placed in the map with it).
EARLY_PICK_M = 1.0
RETARGET_MAX_M = 3.0
STAGE_M = 0.8
SEEN_AGREE, SEEN_AGREE_M = 2, 0.25
SEEN_POSE_MAX_AGE_S = 1.0


def stage_toward(robot, box, stage_m: float = STAGE_M):
    """(x, y, yaw) stage_m short of `box` on the line from `robot`, facing the box."""
    dx, dy = box[0] - robot[0], box[1] - robot[1]
    d = math.hypot(dx, dy) or 1e-6
    return box[0] - dx / d * stage_m, box[1] - dy / d * stage_m, math.atan2(dy, dx)


def arrival_yaw(wp_x: float, wp_y: float, wp_yaw: float, heading: str, robot) -> float:
    """The goal yaw for a waypoint: its own for "fixed"; for "any", the bearing from `robot`
    (x, y, yaw in the map frame, or None) to it, the robot's yaw when it is nearly there, and
    the waypoint's own when nothing says where the robot is."""
    if heading != "any" or robot is None:
        return wp_yaw
    dx, dy = wp_x - robot[0], wp_y - robot[1]
    if math.hypot(dx, dy) < ANY_HEADING_MIN_M:
        return robot[2]
    return math.atan2(dy, dx)


def nav_brief(status: int, error_code: int | None) -> str:
    """A failed navigate_to_pose in a couple of words: cancelled (status 5) or, aborted, by the
    failing BT node's error code."""
    if status == 5:
        return "nav cancelled"
    if error_code in NAV_BRIEF:
        return NAV_BRIEF[error_code]
    if error_code and 200 <= error_code < 300:
        return "no path"
    if error_code and 100 <= error_code < 200:
        return "drive failed"
    return "nav failed"


def survey_brief(note: str) -> str:
    n = note or ""
    if "not enough seen" in n:
        return "zone unseen"
    if "within" in n:
        return "zone blocked"
    if "moved" in n or "wheels" in n:
        return "base moved"
    if "head not there" in n or "no depth" in n:
        return "survey blind"
    return "survey failed"
# A drop task's park pose and its drop point: at most this far apart (maps_lib.PLACE_MAX_DIST_M).
PARK_MAX_DIST_M = 2.0


class Task:
    """One queued job, its waypoints resolved to poses AT DISPATCH.

    Snapshotting matters since the dashboard can rename or move a waypoint
    while a task waits in the queue: looking the name up again when the task
    starts would KeyError inside the timer callback (and take the node down)
    for a rename, or drive somewhere the operator didn't queue for a move.

    Two kinds:
      - "pickup": pickup -> dwell -> dropoff -> dwell (the original task)
      - "goto":   drive to one waypoint and stop. The operator view's move
                  queue sends a route as a run of these, so each stop is its
                  own task the operator can see and cancel.
    """

    def __init__(self, kind: str, stops: list[Waypoint | None], task_id: str | None = None,
                 carrying: bool = False, package: str | None = None,
                 place: dict | None = None, cargo: dict | None = None,
                 marker: int | None = None, survey: bool = True, drop: dict | None = None,
                 keep: bool = False, stay: bool = False):
        self.task_id = task_id or uuid.uuid4().hex[:8]
        # a drop task: {x, y, cls}, the pin in the map; its one leg is filled in at the start
        self.drop = drop if kind == "drop" else None
        self.kind = kind
        self.stops = stops
        # a drop task given its parking pose (a waypoint with a place): drive there, no approach search
        self.parked = kind == "drop" and stops[0] is not None
        # The load is already on board (nodes/fleet_tasks.py re-dispatches a
        # fleet task whose dropoff leg failed): skip the pickup leg and its
        # dwell, drive straight to the dropoff.
        self.carrying = carrying and kind == "pickup"
        self.await_pick = False   # hold in AWAIT_PICK for /<robot>/pick_permit
        # A package task: PICKING/PLACING are the magnet exchange, not a dwell, and a
        # leg that is None is not driven (the controller docks on its own).
        self.package = package if kind == "pickup" else None
        self.place = place       # where the package comes to rest: {x, y, z, yaw}
        # What a work order says about the package, so the controller can tell it from
        # the other plates in view: {size: [x, y, z], face: "+x", at: {x, y}} (roughly
        # where it is, the shelf slot; not its pose or which way it faces).
        self.cargo = cargo or {}
        # Real robot: the ArUco id on the box's top face, which is how the real pick tells it
        # from the others in view (configs/packages.yaml); and whether to survey each zone.
        self.marker = marker
        self.survey = survey
        # Real robot, no dropoff: the box stays in the basket and the task is done once it is
        # there, for a run that loads several boxes before any drop (two picks at A, then drop
        # tasks at B and C, 2026-12-14). Without it a dropoff of None unloads where it picked.
        self.keep = keep and kind == "pickup" and stops[1] is None
        # ...and stay: no back-out after it, the robot stays at the table for the next pick, a
        # pickup of null (no Nav2 leg) for the box beside it; that one backs out for both.
        self.stay = stay and self.keep
        # the pick started early, Nav2 stopped where the box came into view (_on_package_seen):
        # the zone survey is told, and may skip the look round (configs/zone_survey.yaml)
        self.early = False
        self.first_try: float | None = None   # monotonic; see NAV_STARTUP_GRACE_SEC

    def summary(self) -> dict:
        if self.kind == "drop":
            park = self.stops[0] if self.parked else None
            return {"task_id": self.task_id, "kind": "drop", "drop": dict(self.drop),
                    **({"at": park.name} if park else {})}
        if self.kind == "goto":
            return {"task_id": self.task_id, "kind": "goto", "goto": self.stops[0].name}
        name = lambda s: s.name if s is not None else "here"  # noqa: E731
        return {"task_id": self.task_id, "kind": "pickup",
                "pickup": name(self.stops[0]), "dropoff": name(self.stops[1]),
                **({"carrying": True} if self.carrying else {}),
                **({"package": self.package} if self.package else {}),
                **({"marker": self.marker} if self.marker is not None else {}),
                **({"keep": True} if self.keep else {}),
                **({"stay": True} if self.stay else {})}

    def first_leg_needs_nav(self) -> bool:
        """Does popping this task need Nav2? Not when it starts with a pick that has no
        leg to drive (the controller docks itself), so a package task runs without it."""
        if self.kind == "drop":
            return True
        if self.carrying:
            return self.stops[1] is not None
        return self.stops[0] is not None


class TaskManager(Node):
    def __init__(self, robot_id: str, platform: str, home_start: bool = True):
        super().__init__(f"{robot_id}_task_manager")
        self.robot_id = robot_id
        self.platform = platform
        self.waypoints = load_waypoints(platform)
        self.get_logger().info(
            f"loaded {len(self.waypoints)} waypoints for platform {platform!r} "
            f"from {nav_waypoints_file()}"
        )

        self.queue: deque[Task] = deque()
        self.state = "IDLE"
        self.current_task: Task | None = None
        self._dwell_deadline: float | None = None
        self._hold_until = 0.0   # monotonic; set while Nav2 is still rejecting goals
        self.explorer = ExplorerHandoff()

        self.nav_client = ActionClient(
            self, NavigateToPose, f"/{robot_id}/navigate_to_pose"
        )
        # Latched: nodes/fleet_tasks.py reads the last status on start-up to
        # learn what this node is still doing after a restart of its own (a
        # fleet task with the load on board is adopted, anything else of the
        # fleet's is cancelled so it gets re-auctioned).
        # While a task runs, task_status repeats every STATUS_HEARTBEAT_S even with nothing new:
        # it is otherwise sent only on change, and a 40 s nav leg went quiet long enough for the
        # operator card to call the robot "Idle" mid-task (2026-12-07).
        self._status_at = 0.0
        self.status_pub = self.create_publisher(
            String, f"/{robot_id}/task_status",
            QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.explore_cmd_pub = self.create_publisher(String, f"/{robot_id}/explore_cmd", 10)
        # The pick controller's pair (package tasks only; nodes/magnet_pick.py).
        self.pick_request_pub = self.create_publisher(String, f"/{robot_id}/pick_request", 10)
        self.create_subscription(
            String, f"/{robot_id}/pick_result", self._on_pick_result, 10
        )
        self._pick_deadline: float | None = None   # monotonic; see PICK_TIMEOUT_SEC
        # The real robot's package task (module docstring): the zone survey's pair, and the
        # nav / manipulation mode arm_driver keeps.
        self.real = platform == "real"
        self.step: str | None = None              # which part of PICKING / PLACING runs
        self.reason: str | None = None            # why the task that just ended failed
        self.brief: str | None = None             # ...in a couple of words (the task row)
        self.survey_pub = self.create_publisher(String, f"/{robot_id}/zone_survey_cmd", 10)
        self.create_subscription(
            String, f"/{robot_id}/zone_survey_result", self._on_survey_result, 10
        )
        self._survey: dict | None = None          # {deadline, kind, then}: a survey under way
        self.mode_pub = self.create_publisher(String, f"/{robot_id}/robot_mode_cmd", 10)
        self.create_subscription(String, f"/{robot_id}/robot_mode", self._on_robot_mode, 10)
        self.robot_mode: str | None = None
        # Where the robot is, for a heading-"any" waypoint (arrival_yaw): Nav2's feedback during a
        # leg (map frame), else odometry (the odom frame, which a fresh map starts on). No TF
        # listener: decoding /tf in Python is ~20% of an Orin core (nodes/obstacle_cloud.py).
        self._fb_pose: tuple | None = None        # (x, y, yaw, monotonic time)
        self._odom_pose: tuple | None = None
        self.create_subscription(Odometry, f"/{robot_id}/odom", self._on_odom, 10)
        # the package watch (EARLY_PICK_M): arm_driver's sightings of the task's box
        self.watch_pub = self.create_publisher(String, f"/{robot_id}/package_watch", 10)
        self.create_subscription(String, f"/{robot_id}/package_seen", self._on_package_seen, 10)
        self._watching = False
        self._sightings: list = []        # recent (x, y) of the box in the map
        self._retargeted = False
        self._nav_seq = 0                 # a replaced or cancelled goal's late answers are ignored
        self._mode_wait: dict | None = None       # {deadline, sent, then}: waiting for nav mode
        # Drop tasks: the arm on the robot (nodes/arm_driver.py), and the map the approach pose
        # is chosen on (latched, as the explorer reads it).
        self.arm_task_pub = self.create_publisher(String, f"/{robot_id}/arm_task", 10)
        self._map = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))

        self.create_subscription(
            String, f"/{robot_id}/dispatch_task", self._on_dispatch, 10
        )
        # Plain task_id, or "all" (current task + everything queued).
        self.create_subscription(
            String, f"/{robot_id}/cancel_task", self._on_cancel, 10
        )
        self.create_subscription(
            String, f"/{robot_id}/explore_status", self._on_explore_status, 10
        )
        # A task id: fleet_tasks says the fleet's majority knows we are taking
        # the item (see AWAIT_PICK in the module docstring).
        self.create_subscription(
            String, f"/{robot_id}/pick_permit", self._on_pick_permit, 10
        )
        self._pick_permits: set[str] = set()   # permits for the current task, if early

        self._nav_goal_handle = None
        self._nav_result_future = None

        # Localized or not, for the operator card (nodes/loc_status.py says why the robot
        # keeps this verdict and not the page). rtabmap_msgs is optional: without it there
        # is simply no chip.
        self.loc = LocTracker()
        self._waiting_loc = False
        self._loc_at = 0.0
        self.loc_pub = self.create_publisher(String, f"/{robot_id}/loc_status", 10)
        try:
            from rtabmap_msgs.msg import Info
            self.create_subscription(Info, f"/{robot_id}/info", self._on_info, 10)
        except ImportError:
            pass
        # Set pose (the operator view) goes to RTAB-Map's initialpose; the same message says the
        # operator vouches for the pose (LocTracker.on_set_pose).
        from geometry_msgs.msg import PoseWithCovarianceStamped
        self.create_subscription(PoseWithCovarianceStamped, f"/{robot_id}/initialpose", self._on_set_pose, 10)
        # Start at Home (_home_start): the same topic, published once per run by us.
        self._home_pub = self.create_publisher(PoseWithCovarianceStamped, f"/{robot_id}/initialpose", 10)
        self._home_done = not home_start
        self._mem_client = None
        try:
            from rclpy.parameter_client import AsyncParameterClient
            self._mem_client = AsyncParameterClient(self, f"/{robot_id}/rtabmap")
        except ImportError:
            pass
        self._mem_future = None

        # Picks up the next queued task when IDLE, and expires the PICKING /
        # PLACING dwells. NavigateToPose transitions are event-driven
        # (callbacks), not polled by this timer.
        self.create_timer(0.2, self._tick)

    # -- dispatch -----------------------------------------------------

    def _reject(self, task_id, reason: str) -> None:
        self.get_logger().error(f"rejected task {task_id}: {reason}")
        # Say so on the status stream: without it the dashboard row for a
        # rejected task sits at "waiting" forever.
        self._publish_status(rejected={"task_id": task_id, "reason": reason})

    def _resolve_legs(self, legs: list, task_id) -> list[Waypoint | None] | None:
        """A package task's legs: a name from the working set, a pose dict, or None
        (no Nav2 leg). None back (after rejecting) when one can't be resolved."""
        out: list[Waypoint | None] = []
        for leg in legs:
            if leg is None:
                out.append(None)
            elif isinstance(leg, dict):
                try:
                    out.append(Waypoint({"name": leg.get("name", "pose"), "x": leg["x"],
                                         "y": leg["y"], "yaw": leg.get("yaw", 0.0),
                                         "heading": leg.get("heading"), "place": leg.get("place")}))
                except (KeyError, TypeError, ValueError):
                    self._reject(task_id, f"bad pose leg {leg!r}: want {{x, y, yaw}}")
                    return None
            elif isinstance(leg, str) and leg in self.waypoints:
                out.append(self.waypoints[leg])
            else:
                self._reject(task_id, f"unknown waypoint {leg!r} "
                                      f"(known: {', '.join(sorted(self.waypoints)) or 'none'})")
                return None
        return out

    def _on_map(self, msg) -> None:
        self._map = msg

    def _on_dispatch(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            task_id = payload.get("task_id")
            package = payload.get("package")
            if self.real and package is None and isinstance(payload.get("marker"), int):
                package = str(payload["marker"])     # the real pick names a box by its marker
            if "drop" in payload:
                d = payload["drop"]
                if not (isinstance(d, dict) and all(isinstance(d.get(k), (int, float)) for k in ("x", "y"))
                        and isinstance(d.get("cls", "table"), str)):
                    self._reject(task_id, "a drop task needs drop {x, y, cls}: the pin on the map")
                    return
                park = payload.get("park")
                if park is not None:
                    try:
                        park = Waypoint({"name": str(park.get("name", "park")), "x": park["x"],
                                         "y": park["y"], "yaw": park.get("yaw", 0.0)})
                    except (AttributeError, KeyError, TypeError, ValueError):
                        self._reject(task_id, f"bad park pose {payload.get('park')!r}: want {{name, x, y, yaw}}")
                        return
                    if not all(math.isfinite(v) for v in (park.x, park.y, park.yaw)):
                        self._reject(task_id, "the park pose must be finite numbers")
                        return
                    # the same limit maps_lib puts on a waypoint's place: further is not "nearby"
                    if math.hypot(d["x"] - park.x, d["y"] - park.y) > PARK_MAX_DIST_M:
                        self._reject(task_id, f"the drop is more than {PARK_MAX_DIST_M:g} m from {park.name}")
                        return
                task = Task("drop", [park], task_id=task_id,
                            drop={"x": float(d["x"]), "y": float(d["y"]), "cls": d.get("cls", "table")})
                self.queue.append(task)
                self.get_logger().info(f"queued drop task {task.task_id}: {task.drop} (queue depth {len(self.queue)})")
                self._publish_status()
                if self.explorer.on_task_queued():
                    self._explore_cmd("stop")
                return
            if "goto" in payload:
                kind, names = "goto", [payload["goto"]]
            elif package:
                kind, names = "pickup", [payload.get("pickup"), payload.get("dropoff")]
            else:
                kind, names = "pickup", [payload["pickup"], payload["dropoff"]]
        except (json.JSONDecodeError, KeyError, AttributeError) as exc:
            self.get_logger().error(f"bad dispatch payload: {msg.data!r} ({exc})")
            return
        # Re-read the working set so a waypoint placed on the map since this
        # node started still resolves (the old stations file was load-once).
        self.waypoints = load_waypoints(self.platform)
        place = cargo = marker = None
        survey = payload.get("survey", True) is not False
        if package and self.real:
            # The real pick finds the box by its top marker and puts it in the basket; the drop
            # is Unload onto the taught table pose, so no size, face or place (module docstring).
            marker = payload.get("marker")
            if not (isinstance(marker, int) and not isinstance(marker, bool) and 0 <= marker < 50):
                self._reject(task_id, "a real package task needs marker (the box's ArUco id, "
                                      "0-49, configs/packages.yaml), pickup and dropoff")
                return
            package = str(package)
            stops = self._resolve_legs(names, task_id)
            if stops is None:
                return
        elif package:
            place = payload.get("place")
            at, size, face = payload.get("at"), payload.get("size"), payload.get("face")
            nums = lambda d, keys: isinstance(d, dict) and all(  # noqa: E731
                isinstance(d.get(k), (int, float)) for k in keys)
            # place null is a pick-only task: done once the package is on the magnet
            if not (isinstance(package, str) and "place" in payload
                    and (place is None or nums(place, ("x", "y", "z", "yaw")))
                    and "at" in payload and (at is None or nums(at, ("x", "y"))) and isinstance(face, str)
                    and isinstance(size, list) and len(size) == 3):
                self._reject(task_id, "a package task needs package (id), size [x, y, z], "
                                      "face, at {x, y} or null and place {x, y, z, yaw} or null")
                return
            # at null: the work order doesn't say where it is, the robot finds it
            cargo = {"size": size, "face": face, "at": at and {"x": at["x"], "y": at["y"]}}
            if isinstance(payload.get("marker"), int):
                cargo["marker"] = payload["marker"]     # the ArUco id on its plate
            stops = self._resolve_legs(names, task_id)
            if stops is None:
                return
        else:
            # names or poses, as a package task's legs: a page served by the fleet hub sends the
            # pose, since its waypoints are saved on the hub and not in this robot's file
            stops = self._resolve_legs(names, task_id)
            if stops is None:
                return
        task = Task(kind, stops, task_id=task_id, carrying=bool(payload.get("carrying", False)),
                    package=package or None, place=place, cargo=cargo,
                    marker=marker, survey=survey, keep=bool(self.real and payload.get("keep", False)),
                    stay=bool(self.real and payload.get("stay", False)))
        task.await_pick = bool(payload.get("await_pick", False))
        self.queue.append(task)
        self.get_logger().info(
            f"queued {kind} task {task.task_id}: "
            f"{' -> '.join(s.name if s is not None else 'here' for s in stops)}"
            f"{' (package ' + package + ')' if package else ''} "
            f"(queue depth {len(self.queue)})"
        )
        self._publish_status()
        if self.explorer.on_task_queued():
            self._explore_cmd("stop")
            self.get_logger().info(
                "dispatch received while explorer was active — sent stop so it "
                "releases the nav goal server for this task"
            )

    def _on_cancel(self, msg: String) -> None:
        target = msg.data.strip()
        before = len(self.queue)
        self.queue = deque(t for t in self.queue if target not in ("all", t.task_id))
        dropped = before - len(self.queue)
        if self.current_task and target in ("all", self.current_task.task_id):
            self.get_logger().info(f"cancelling running task {self.current_task.task_id}")
            if self._nav_goal_handle is not None:
                self._nav_goal_handle.cancel_goal_async()
            if self._pick_deadline is not None and self.current_task.kind == "drop":
                self._send_arm_task({"cmd": "cancel", "task_id": self.current_task.task_id})
            elif self._pick_deadline is not None:      # mid pick/place: stop the arm, magnet off
                self._send_pick_request({"cmd": "cancel"})
            if self._survey is not None:               # mid survey: the head goes back to nav
                self._send(self.survey_pub, {"cmd": "cancel"})
            self._end_task("CANCELLED")
        elif dropped:
            self.get_logger().info(f"dropped {dropped} queued task(s) for {target!r}")
            self._publish_status()

    def _on_pick_permit(self, msg: String) -> None:
        task_id = msg.data.strip()
        task = self.current_task
        if task is None or task.task_id != task_id:
            self._pick_permits.add(task_id)  # ahead of our arrival; used if it is ours
            return
        if self.state == "AWAIT_PICK":
            self.get_logger().info(f"pick permitted for task {task_id}")
            self._start_picking(task)
        else:
            self._pick_permits.add(task_id)

    def _on_explore_status(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.explorer.on_status(status.get("state"))

    def _explore_cmd(self, cmd: str) -> None:
        msg = String()
        msg.data = cmd
        self.explore_cmd_pub.publish(msg)
        if cmd == "stop":
            self._hold_until = max(self._hold_until, time.monotonic() + EXPLORER_HALT_SEC)

    # -- FSM ------------------------------------------------------------

    def _tick(self) -> None:
        # server_is_ready() (non-blocking) gates the pop: Nav2 routinely comes up
        # after the robot is visible, and a task popped before then used to fail
        # outright in _start_nav's wait — which made the first demo phase fail
        # on a fresh session. Holding the queue lets it start the moment Nav2 does.
        # A package task that starts with a pick has no Nav2 leg to wait for (the
        # controller docks on its own), so it runs even when Nav2 is not up at all.
        now = time.monotonic()
        if (self.current_task is not None or self._waiting_loc) and now - self._status_at >= STATUS_HEARTBEAT_S:
            self._publish_status()
        if now - self._loc_at >= STATUS_HEARTBEAT_S:
            self._publish_loc(now)
        if self._mode_wait is not None:
            w = self._mode_wait
            if self.robot_mode == "nav":
                self._mode_wait = None
                w["then"]()
            elif now >= w["deadline"]:
                self._mode_wait = None
                self._end_task("FAILED", brief="stuck in manip", reason="the robot stayed in manipulation mode "
                                                f"{MODE_TIMEOUT_SEC:.0f} s after the pick")
            elif now - w["sent"] >= MODE_RESEND_SEC:
                w["sent"] = now
                self._send(self.mode_pub, {"mode": "nav"})
            return
        if self._survey is not None and now >= self._survey["deadline"]:
            self._send(self.survey_pub, {"cmd": "cancel"})
            self._end_task("FAILED", brief="survey timeout",
                           reason=f"no zone survey result in {SURVEY_TIMEOUT_SEC:.0f} s")
            return
        # A localize run holds the queue until RTAB-Map has matched the saved map once
        # (loc_status.LocTracker.waits_for_match); the card says so (status "waiting").
        waiting = self.state == "IDLE" and bool(self.queue) and self.loc.waits_for_match()
        if waiting != self._waiting_loc:
            self._waiting_loc = waiting
            if waiting:
                self.get_logger().warning("holding the queue: not localized in the saved map yet "
                                          "(turn the robot toward somewhere it mapped)")
            self._publish_status()
        if waiting:
            return
        if (self.state == "IDLE" and self.queue and self.explorer.may_start_task()
                and (self.nav_client.server_is_ready() or not self.queue[0].first_leg_needs_nav())
                and time.monotonic() >= self._hold_until):
            self.current_task = self.queue.popleft()
            if self.current_task.first_try is None:
                self.current_task.first_try = time.monotonic()
            task = self.current_task

            def first_leg():
                if task.kind == "drop":
                    self._begin_drop()
                elif task.kind == "goto":
                    self._start_nav(task.stops[0], next_state="NAV_TO_GOAL")
                elif task.carrying:
                    if task.stops[1] is None:
                        self._arrived("drop")
                    else:
                        self._start_nav(task.stops[1], next_state="NAV_TO_DROPOFF")
                elif task.stops[0] is None:
                    self._arrive_at_pickup(task)
                else:
                    self._start_nav(task.stops[0], next_state="NAV_TO_PICKUP")
            # A real package (or drop) task on a robot an operator left in manipulation mode: nav
            # first, so the head is on its pose and mapping runs before anything drives
            if self.real and (task.package or task.kind == "drop") and self.robot_mode == "manip":
                self._to_nav_mode(first_leg)
            else:
                first_leg()
        elif self.state == "IDLE" and self.explorer.on_idle(not self.queue):
            self._explore_cmd("start")
            self.get_logger().info("task queue empty — resumed the exploration a task interrupted")
        elif self._dwell_deadline is not None and time.monotonic() >= self._dwell_deadline:
            self._dwell_deadline = None
            if self.state == "PICKING":
                self._start_nav(self.current_task.stops[1], next_state="NAV_TO_DROPOFF")
            elif self.state == "PLACING":
                self._end_task("DONE")
        elif self._pick_deadline is not None and time.monotonic() >= self._pick_deadline:
            self.get_logger().error(
                f"no pick_result in {PICK_TIMEOUT_SEC:.0f}s ({self.state}) for task "
                f"{self.current_task.task_id if self.current_task else None} — giving up")
            if self.current_task is not None and self.current_task.kind == "drop":
                self._send_arm_task({"cmd": "cancel", "task_id": self.current_task.task_id})
            else:
                self._send_pick_request({"cmd": "cancel"})   # arm stops, magnet off
            self._end_task("FAILED", brief=f"{'pick' if self.state == 'PICKING' else 'unload'} timeout",
                           reason=f"no pick_result in {PICK_TIMEOUT_SEC:.0f} s")

    def _on_package_seen(self, msg: String) -> None:
        """arm_driver saw the task's box on the way to the pickup: stop and pick, or re-aim."""
        task = self.current_task
        if self.state != "NAV_TO_PICKUP" or task is None or not task.package:
            return
        try:
            s = json.loads(msg.data)
            if int(s["id"]) != task.marker:
                return
            bx, by = float(s["x"]), float(s["y"])
        except (ValueError, KeyError, TypeError):
            return
        fb = self._fb_pose
        if fb is None or time.monotonic() - fb[3] > SEEN_POSE_MAX_AGE_S:
            return                         # no fresh map pose to put the box in the map with
        c, sn = math.cos(fb[2]), math.sin(fb[2])
        box = (fb[0] + c * bx - sn * by, fb[1] + sn * bx + c * by)
        self._sightings = [p for p in self._sightings if math.dist(p, box) <= SEEN_AGREE_M] + [box]
        if len(self._sightings) < SEEN_AGREE:
            return
        box = (sum(p[0] for p in self._sightings) / len(self._sightings),
               sum(p[1] for p in self._sightings) / len(self._sightings))
        dist = math.hypot(box[0] - fb[0], box[1] - fb[1])
        if dist <= EARLY_PICK_M:
            self.get_logger().info(f"box {task.marker} seen {dist:.2f} m off: stopping Nav2, picking from here")
            self._nav_seq += 1             # the cancelled goal's answer is not a failure
            if self._nav_goal_handle is not None:
                self._nav_goal_handle.cancel_goal_async()
            self._nav_goal_handle = None
            task.early = True
            # Through the fleet's pick permit like any arrival: going straight
            # to _arrived skipped AWAIT_PICK (merge of main into fleetsim).
            self._arrive_at_pickup(task)
        elif dist <= RETARGET_MAX_M and not self._retargeted:
            self._retargeted = True
            x, y, yaw = stage_toward(fb, box)
            self.get_logger().info(f"box {task.marker} seen {dist:.2f} m off: re-aiming Nav2 at "
                                   f"({x:.2f}, {y:.2f}), {STAGE_M} m in front of it, facing it")
            self._start_nav(Waypoint({"name": f"box {task.marker}", "x": x, "y": y, "yaw": yaw}),
                            next_state="NAV_TO_PICKUP")

    def _on_odom(self, msg) -> None:
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        self._odom_pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_nav_feedback(self, fb_msg) -> None:
        try:
            p = fb_msg.feedback.current_pose.pose
        except AttributeError:
            return
        q = p.orientation
        self._fb_pose = (p.position.x, p.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                         time.monotonic())

    def _robot_pose(self):
        fb = self._fb_pose
        if fb is not None and time.monotonic() - fb[3] <= FEEDBACK_POSE_MAX_AGE_S:
            return fb[:3]
        return self._odom_pose

    def _start_nav(self, wp: Waypoint, next_state: str) -> None:
        x, y = wp.x, wp.y
        yaw = arrival_yaw(x, y, wp.yaw, getattr(wp, "heading", "fixed"), self._robot_pose())
        self.step = None

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        # Yaw-only rotation (planar base) -> quaternion, no tf_transformations dep.
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("navigate_to_pose server not available")
            self._end_task("FAILED", brief="no Nav2", reason="navigate_to_pose server not available")
            return

        self._set_state(next_state)
        self._nav_goal_handle = None
        task = self.current_task
        self._nav_seq += 1
        seq = self._nav_seq
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._on_nav_feedback)
        send_future.add_done_callback(lambda f: self._on_goal_response(f, task, seq))
        # a real package task's way to the box: watch for it (_on_package_seen)
        if self.real and task.package and task.marker is not None and next_state == "NAV_TO_PICKUP":
            self._sightings = []
            if not self._watching:
                self._send(self.watch_pub, {"on": True, "ids": [task.marker]})
                self._watching = True

    # Both nav callbacks carry the task they were sent for: once a task can be
    # cancelled mid-drive, a late response or result belongs to a task that is
    # no longer current and must not advance (or fail) whatever runs now.

    def _on_goal_response(self, future, task: Task, seq: int = 0) -> None:
        goal_handle = future.result()
        if seq and seq != self._nav_seq:
            # replaced by a re-aim, or dropped for an early pick before Nav2 answered: cancel it
            # (Nav2 preempts it for a re-aim anyway; for an early pick nothing else would stop it)
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        if task is not self.current_task:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()   # cancelled before Nav2 answered
            return
        if not goal_handle.accepted:
            first_leg = self.state in ("NAV_TO_PICKUP", "NAV_TO_GOAL")
            if first_leg and time.monotonic() - task.first_try < NAV_STARTUP_GRACE_SEC:
                self.get_logger().warn(
                    f"nav goal rejected for task {task.task_id} — Nav2 not active yet? "
                    f"requeued, retrying in {NAV_RETRY_SEC:.0f}s",
                    throttle_duration_sec=15.0,
                )
                self.queue.appendleft(task)
                self.current_task = None
                self._hold_until = time.monotonic() + NAV_RETRY_SEC
                self._set_state("IDLE")
                return
            self.get_logger().error(f"nav goal rejected for task {task.task_id}")
            self._end_task("FAILED", brief="nav rejected", reason="Nav2 rejected the goal")
            return
        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_nav_result(f, task, seq))

    def _on_nav_result(self, future, task: Task, seq: int = 0) -> None:
        if task is not self.current_task or (seq and seq != self._nav_seq):
            return
        self._nav_goal_handle = None
        res = future.result()
        status = res.status
        if status != GoalStatus.STATUS_SUCCEEDED:
            # Jazzy's NavigateToPose result: the failing BT node's error code and message
            code = getattr(getattr(res, "result", None), "error_code", None)
            msg = getattr(getattr(res, "result", None), "error_msg", "") or ""
            leg = {"NAV_TO_PICKUP": "to the pick-up", "NAV_TO_DROPOFF": "to the drop-off"}.get(self.state, "")
            self.get_logger().error(
                f"nav failed for task {task.task_id}: status={status} error_code={code} {msg}"
            )
            self._end_task("FAILED", brief=nav_brief(status, code),
                           reason=f"nav {leg} {'cancelled' if status == 5 else 'aborted'}"
                                  f"{f' (error {code}' + (f': {msg}' if msg else '') + ')' if code else ''}")
            return

        if self.state == "NAV_TO_PICKUP":
            self._arrive_at_pickup(task)
        elif self.state == "NAV_TO_DROPOFF" and task.kind == "drop":
            self._begin_arm_drop()
        elif self.state == "NAV_TO_DROPOFF":
            self._arrived("drop") if task.package else self._begin_dwell("PLACING")
        elif self.state == "NAV_TO_GOAL":
            self._end_task("DONE")

    # -- the magnet exchange (package tasks) ---------------------------------------

    def _send_pick_request(self, body: dict) -> None:
        msg = String()
        msg.data = json.dumps(body)
        self.pick_request_pub.publish(msg)

    def _arrive_at_pickup(self, task: Task) -> None:
        # At the shelf (or, for a null pickup leg, wherever the robot is): hold for
        # the fleet's permit first if the dispatch asked for one.
        if task.await_pick and task.task_id not in self._pick_permits:
            self._set_state("AWAIT_PICK")  # until /<robot>/pick_permit
        else:
            self._start_picking(task)

    def _start_picking(self, task: Task) -> None:
        self._arrived("pick") if task.package else self._begin_dwell("PICKING")

    def _send(self, pub, body: dict) -> None:
        msg = String()
        msg.data = json.dumps(body)
        pub.publish(msg)

    # -- arriving at a zone: the survey (package tasks) ------------------------------------------

    def _arrived(self, kind: str) -> None:
        """At a zone's stage pose, or starting there: survey it if the task asks and a survey
        node is up, then the pick ("pick") or the place ("drop")."""
        task = self.current_task
        then = self._begin_pick if kind == "pick" else self._begin_place
        if not task.survey:
            return then()
        if self.survey_pub.get_subscription_count() == 0:
            self.get_logger().warn(f"no zone_survey node: {kind} without a survey of the zone",
                                   throttle_duration_sec=30.0)
            return then()
        leg = task.stops[0 if kind == "pick" else 1]
        self.step = "survey"
        self._survey = {"deadline": time.monotonic() + SURVEY_TIMEOUT_SEC, "kind": kind, "then": then}
        self._set_state("PICKING" if kind == "pick" else "PLACING")
        self._send(self.survey_pub, {"cmd": "survey", "task_id": task.task_id, "kind": kind,
                                     "zone": leg.name if leg is not None else "here",
                                     **({"early": True} if kind == "pick" and task.early else {})})

    def _on_survey_result(self, msg: String) -> None:
        try:
            res = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        task, sv = self.current_task, self._survey
        if task is None or sv is None or not isinstance(res, dict) or res.get("task_id") != task.task_id:
            return            # a late answer for a task that is gone
        self._survey = None
        if res.get("ok"):
            self.get_logger().info(f"zone survey ok: {res.get('note', '')}")
            sv["then"]()
        else:
            self._end_task("FAILED", brief=survey_brief(res.get("note")),
                           reason=f"zone survey: {res.get('note') or 'not ok'}")

    # -- the real robot's mode ---------------------------------------------------------------------

    def _on_robot_mode(self, msg: String) -> None:
        try:
            self.robot_mode = (json.loads(msg.data) or {}).get("mode")
        except (json.JSONDecodeError, AttributeError):
            pass

    def _to_nav_mode(self, then) -> None:
        """Ask arm_driver for nav mode and run `then` once /robot_mode says so (_tick)."""
        self.step = "nav_mode"
        self.robot_mode = None       # only an answer from after this request counts
        now = time.monotonic()
        self._mode_wait = {"deadline": now + MODE_TIMEOUT_SEC, "sent": now, "then": then}
        self._send(self.mode_pub, {"mode": "nav"})
        self._publish_status()

    # -- the pick and the place ------------------------------------------------------------------

    def _begin_pick(self) -> None:
        task = self.current_task
        self.step = "pick"
        self._set_state("PICKING")
        self._pick_deadline = time.monotonic() + PICK_TIMEOUT_SEC
        if self.real:
            # return_to_start: back out to where Nav2 parked it once the box is in the basket, so
            # the next leg doesn't start against the table (arm_driver.retreat_move)
            self._send_pick_request({"cmd": "auto", "id": task.marker, "task_id": task.task_id,
                                     "return_to_start": True, **({"stay": True} if task.stay else {})})
        else:
            self._send_pick_request({"cmd": "attach", "package": task.package,
                                     "task_id": task.task_id, **task.cargo})

    def _begin_place(self) -> None:
        task = self.current_task
        self.step = "place"
        self._set_state("PLACING")
        self._pick_deadline = time.monotonic() + PICK_TIMEOUT_SEC
        if self.real:
            # the drop-off's own pose: arm_driver drives the last of the way Nav2 stopped short
            # of (arm_driver.approach_move); a heading-"any" waypoint keeps the robot's
            wp = task.stops[1] if len(task.stops) > 1 else None
            extra = {} if wp is None else {"approach": {
                "x": wp.x, "y": wp.y, "yaw": None if getattr(wp, "heading", "fixed") == "any" else wp.yaw,
                **({"place": wp.place} if getattr(wp, "place", None) else {})}}
            self._send_pick_request({"cmd": "unload", "id": task.marker, "task_id": task.task_id, **extra})
        else:
            self._send_pick_request({"cmd": "detach", "package": task.package,
                                     "task_id": task.task_id, "place": task.place, **task.cargo})

    def _send_arm_task(self, body: dict) -> None:
        msg = String()
        msg.data = json.dumps(body)
        self.arm_task_pub.publish(msg)

    def _begin_drop(self) -> None:
        """A drop task's start: the approach pose beside the pinned table, from the map now."""
        task = self.current_task
        if task.parked:
            self.get_logger().info(f"drop {task.task_id}: parking at waypoint {task.stops[0].name}")
            return self._start_nav(task.stops[0], next_state="NAV_TO_DROPOFF")
        import drop_approach   # numpy: only a drop task needs it
        m = self._map
        if m is None:
            return self._fail(task, "no /map yet to choose where to park beside the table")
        grid = {"data": m.data, "width": m.info.width, "height": m.info.height, "resolution": m.info.resolution,
                "origin": (m.info.origin.position.x, m.info.origin.position.y)}
        pose, edge, why = drop_approach.approach_pose(grid, (task.drop["x"], task.drop["y"]),
                                                      drop_approach.load_config())
        if pose is None:
            return self._fail(task, why)
        task.stops = [Waypoint({"name": "drop", "x": pose[0], "y": pose[1], "yaw": pose[2]})]
        self.get_logger().info(f"drop {task.task_id}: parking at {tuple(round(v, 2) for v in pose)} "
                               f"beside the table edge at {tuple(round(v, 2) for v in edge)}")
        self._start_nav(task.stops[0], next_state="NAV_TO_DROPOFF")

    def _begin_arm_drop(self) -> None:
        task = self.current_task
        self._set_state("PLACING")
        self._pick_deadline = time.monotonic() + PICK_TIMEOUT_SEC
        self._send_arm_task({"cmd": "drop", "task_id": task.task_id, **task.drop})

    def _fail(self, task, reason: str) -> None:
        self._end_task("FAILED", brief="drop failed", reason=reason)

    def _on_pick_result(self, msg: String) -> None:
        """The controller's answer. Only meaningful while this task is in the matching
        state: a late `picked` from a cancelled task must not advance the next one. The arm on
        the robot answers {"task_id", "result"} (drop tasks); the sim's controller a bare word."""
        raw = msg.data.strip()
        try:
            body = json.loads(raw)
        except ValueError:
            body = None
        task = self.current_task
        if isinstance(body, dict):
            if task is None or task.kind != "drop" or self._pick_deadline is None or body.get("task_id") != task.task_id:
                return
            if body.get("result") == "placed":
                if self.real:
                    self._send(self.mode_pub, {"mode": "nav"})   # the drop's pick left it in manip
                self._end_task("DONE")
            else:
                self._fail(task, f"the arm said {body.get('result')!r}: {body.get('note', '')}".rstrip(": "))
            return
        result = raw
        if task is None or not task.package or self._pick_deadline is None:
            return
        if result == "failed":
            self.get_logger().error(f"pick controller failed in {self.state} for task {task.task_id}")
            self._end_task("FAILED", brief="pick failed" if self.state == "PICKING" else "unload failed",
                           reason=f"the {'pick' if self.state == 'PICKING' else 'place'} "
                                            "failed (pick_status says why)")
        elif result == "picked" and self.state == "PICKING":
            self._pick_deadline = None
            if self.real:
                # in the basket; the robot is in manipulation mode until told otherwise
                def on():
                    if task is not self.current_task:
                        return
                    if task.keep:
                        self._end_task("DONE")
                    elif task.stops[1] is None:
                        self._arrived("drop")
                    else:
                        self._start_nav(task.stops[1], next_state="NAV_TO_DROPOFF")
                self._to_nav_mode(on)
            elif task.place is None:
                self._end_task("DONE")
            elif task.stops[1] is None:
                self._arrived("drop")
            else:
                self._start_nav(task.stops[1], next_state="NAV_TO_DROPOFF")
        elif result == "placed" and self.state == "PLACING":
            if self.real:
                self._send(self.mode_pub, {"mode": "nav"})   # leave it ready to drive
            self._end_task("DONE")

    def _begin_dwell(self, state: str) -> None:
        # Arrived at the pickup (PICKING) or dropoff (PLACING): pause in place
        # for DWELL_SEC, then _tick drives on. _tick's own cadence follows sim
        # time, so a dwell can be checked a little coarsely under a low RTF —
        # the deadline itself is steady-clock, so its length doesn't stretch.
        self._set_state(state)
        self._dwell_deadline = time.monotonic() + DWELL_SEC

    def _end_task(self, final: str, reason: str | None = None, brief: str | None = None) -> None:
        # DONE / FAILED / CANCELLED go out with the task id (and a FAILED with why: `reason` in
        # full, `brief` in a couple of words for the task row), then IDLE without.
        if reason:
            self.get_logger().error(f"task {self.current_task.task_id if self.current_task else None}: {reason}")
        self.reason, self.brief = reason, brief
        self._set_state(final)
        if self.current_task is not None:
            self._pick_permits.discard(self.current_task.task_id)
        self.reason = self.brief = None
        self.current_task = None
        self._dwell_deadline = None
        self._pick_deadline = None
        self._nav_goal_handle = None
        self._survey = None
        self._mode_wait = None
        self.step = None
        self._set_state("IDLE")

    def _set_state(self, state: str) -> None:
        if self._watching and state != "NAV_TO_PICKUP":
            self._send(self.watch_pub, {"on": False})
            self._watching = False
            self._retargeted = False
        self.state = state
        status = self._publish_status()
        self.get_logger().info(f"state -> {state} ({status})")

    def _on_info(self, msg) -> None:
        self.loc.on_info(msg.loop_closure_id, msg.proximity_detection_id,
                         dict(zip(msg.stats_keys, msg.stats_values)), time.monotonic())

    def _home_start(self) -> None:
        """Once per localize run, before anything has placed the robot: if the map has a
        waypoint named Home, tell RTAB-Map the robot is on it. A robot parked on Home is then
        localized from the first second and matches from there, with nothing in the room to
        recognise first; the chairs of seh6040_4 had moved and it never matched at all
        (2026-12-12). The same message the operator's Set pose sends, with its uncertainty
        (0.5 m, 15 deg), and Set pose still overrides it. A robot started elsewhere on a map
        with a Home is WRONG until the operator sets its pose: `--no-home-start` turns this off."""
        if self._home_done or not self.loc.saw_localizing:
            return
        if not self.loc.wants_home():
            self._home_done = True          # a match or the operator got there first
            return
        if self._home_pub.get_subscription_count() < 2:
            return                          # RTAB-Map is not listening yet (one is our own)
        self._home_done = True
        home = home_of(load_waypoints(self.platform))
        if home is None:
            return
        from geometry_msgs.msg import PoseWithCovarianceStamped
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = f"{self.robot_id}/map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = home.x, home.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(home.yaw / 2), math.cos(home.yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.5 ** 2
        cov[35] = math.radians(15.0) ** 2
        msg.pose.covariance = cov
        self.get_logger().info(f"starting at waypoint {home.name!r} ({home.x:.2f}, {home.y:.2f}, "
                               f"{math.degrees(home.yaw):.0f} deg)")
        self._home_pub.publish(msg)

    def _on_set_pose(self, msg) -> None:
        p = msg.pose.pose.position
        self.get_logger().info(f"pose set at ({p.x:.2f}, {p.y:.2f}): localized until a match says otherwise")
        self.loc.on_set_pose(time.monotonic())
        self._publish_loc(time.monotonic())

    def _publish_loc(self, now: float) -> None:
        self._loc_at = now
        # Mapping or localizing: asked of rtabmap once it answers, then again only if it
        # restarts (a run switches mode by restarting the stack, and /info goes quiet).
        if self._mem_client is not None and self.loc.info_at is not None:
            f = self._mem_future
            if f is not None and f.done():
                try:
                    vals = f.result().values
                    self.loc.incremental = incremental_from_param(vals[0].string_value if vals[0].type == 4 else vals[0].bool_value)
                    self.loc.saw_localizing |= self.loc.incremental is False
                except Exception:
                    pass
                self._mem_future = None
            elif f is None and self.loc.incremental is None and self._mem_client.services_are_ready():
                self._mem_future = self._mem_client.get_parameters(["Mem/IncrementalMemory"])
        self._home_start()
        st = self.loc.status(now)
        if st["state"] == "no_slam":
            self.loc.incremental = None
        msg = String()
        msg.data = json.dumps(st)
        self.loc_pub.publish(msg)

    def _publish_status(self, **extra) -> dict:
        # `queue` lists what is waiting, in run order, so the dashboard can
        # show (and cancel) queued tasks it didn't dispatch itself.
        status = {
            "task_id": self.current_task.task_id if self.current_task else None,
            "state": self.state,
            "queue_depth": len(self.queue),
            "queue": [t.summary() for t in self.queue],
            **({"task": self.current_task.summary()} if self.current_task else {}),
            **({"step": self.step} if self.current_task and self.step else {}),
            **({"reason": self.reason} if self.reason else {}),
            **({"brief": self.brief} if self.brief else {}),
            **({"waiting": "localize"} if getattr(self, "_waiting_loc", False) else {}),
            **extra,
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)
        self._status_at = time.monotonic()
        return status


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", default="robot_0")
    parser.add_argument(
        "--platform", default=os.environ.get("SORTBOTS_PLATFORM", "sim"),
        help="which platform's waypoint set to read from data/nav_waypoints.json "
             "(sim or real); default: $SORTBOTS_PLATFORM, else sim",
    )
    parser.add_argument(
        "--no-home-start", action="store_true",
        help="do not take the map's Home waypoint as the starting pose of a localize run",
    )
    args = parser.parse_args()

    rclpy.init()
    node = TaskManager(args.robot_id, args.platform, home_start=not args.no_home_start)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
