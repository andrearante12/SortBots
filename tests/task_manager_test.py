"""Offline tests for nodes/task_manager.py's queue and state machine.

task_manager imports rclpy / nav2_msgs / action_msgs at module scope and can't
be imported without a sourced ROS 2. These tests install minimal stand-ins in
sys.modules first, so they run under the system python3 with nothing sourced
(`/usr/bin/python3 -m pytest tests/`), and drive the node's callbacks by hand:
the fake action client records goals and the test decides how Nav2 answers.
"""
from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path

import pytest
from collections import deque

REPO_ROOT = Path(__file__).resolve().parent.parent


# -- ROS stand-ins ---------------------------------------------------------------

class _Msg:
    def __init__(self, data=""):
        self.data = data


class _Logger:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass
    def error(self, *a, **k): pass


class _Node:
    def __init__(self, name):
        self.subs, self.pubs = {}, {}

    def get_logger(self):
        return _Logger()

    def create_publisher(self, _type, topic, qos):
        pub = types.SimpleNamespace(sent=[], qos=qos, listeners=0)
        pub.publish = lambda m: pub.sent.append(json.loads(m.data) if topic.endswith("task_status") else m.data)
        pub.get_subscription_count = lambda: pub.listeners
        self.pubs[topic] = pub
        return pub

    def create_subscription(self, _type, topic, cb, _qos):
        self.subs[topic] = cb

    def create_timer(self, *_a, **_k):
        pass

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))


class _Future:
    def __init__(self):
        self.cbs, self.value = [], None

    def add_done_callback(self, cb):
        self.cbs.append(cb)

    def result(self):
        return self.value

    def resolve(self, value):
        self.value = value
        for cb in self.cbs:
            cb(self)


class _Handle:
    def __init__(self, accepted):
        self.accepted = accepted
        self.result_future = _Future()
        self.cancelled = False

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancelled = True


class _ActionClient:
    def __init__(self, *_a):
        self.ready = True
        self.goals = []   # [(goal, send_future)]

    def server_is_ready(self):
        return self.ready

    def wait_for_server(self, timeout_sec=0):
        return self.ready

    def send_goal_async(self, goal, feedback_callback=None):
        f = _Future()
        self.goals.append((goal, f))
        return f


def _install_stubs():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    class _Pose:
        def __init__(self):
            self.header = types.SimpleNamespace(frame_id="", stamp=None)
            p = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            o = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
            self.pose = types.SimpleNamespace(position=p, orientation=o)

    class _Goal:
        def __init__(self):
            self.pose = None

    mod("rclpy", init=lambda: None, spin=lambda n: None, shutdown=lambda: None)
    mod("rclpy.node", Node=_Node)
    mod("rclpy.action", ActionClient=_ActionClient)
    mod("rclpy.qos", QoSProfile=lambda **kw: types.SimpleNamespace(**kw),
        QoSReliabilityPolicy=types.SimpleNamespace(RELIABLE="reliable"),
        QoSDurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL="transient_local"))
    mod("action_msgs")
    mod("action_msgs.msg", GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4))
    mod("geometry_msgs")
    class _PoseCov:   # Set pose / the Home start: PoseWithCovarianceStamped
        def __init__(self):
            self.header = types.SimpleNamespace(frame_id="", stamp=None)
            self.pose = types.SimpleNamespace(pose=_Pose().pose, covariance=[0.0] * 36)

    mod("geometry_msgs.msg", PoseStamped=_Pose, PoseWithCovarianceStamped=_PoseCov)
    mod("nav2_msgs")
    mod("nav2_msgs.action", NavigateToPose=types.SimpleNamespace(Goal=_Goal))
    mod("nav_msgs")
    mod("nav_msgs.msg", Odometry=object, OccupancyGrid=object)
    mod("std_msgs")
    mod("std_msgs.msg", String=_Msg)


@pytest.fixture
def tm(tmp_path, monkeypatch):
    _install_stubs()
    wps = tmp_path / "nav_waypoints.json"
    wps.write_text(json.dumps({"sim": [
        {"name": "A", "x": 1, "y": 2, "yaw": 0},
        {"name": "B", "x": 3, "y": 4, "yaw": 0},
    ]}))
    monkeypatch.setenv("SORTBOTS_NAV_WAYPOINTS", str(wps))
    sys.path.insert(0, str(REPO_ROOT / "nodes"))
    sys.modules.pop("task_manager", None)
    import task_manager
    clock = {"t": 1000.0}
    monkeypatch.setattr(task_manager.time, "monotonic", lambda: clock["t"])
    node = task_manager.TaskManager("robot_0", "sim")
    node.clock, node.wps_file, node.mod = clock, wps, task_manager
    yield node
    sys.path.remove(str(REPO_ROOT / "nodes"))


def dispatch(node, **payload):
    node.subs["/robot_0/dispatch_task"](_Msg(json.dumps(payload)))


def statuses(node):
    return node.pubs["/robot_0/task_status"].sent


def answer(node, accepted=True, succeeded=None):
    """Nav2 answers the newest goal; succeeded=True/False also finishes it."""
    _goal, f = node.nav_client.goals[-1]
    h = _Handle(accepted)
    f.resolve(h)
    if accepted and succeeded is not None:
        h.result_future.resolve(types.SimpleNamespace(status=4 if succeeded else 6))
    return h


# -- tests ------------------------------------------------------------------------

def test_goto_runs_to_done(tm):
    dispatch(tm, goto="A", task_id="t1")
    assert statuses(tm)[-1]["queue"] == [{"task_id": "t1", "kind": "goto", "goto": "A"}]
    tm._tick()
    assert tm.state == "NAV_TO_GOAL"
    answer(tm, succeeded=True)
    assert [s["state"] for s in statuses(tm)[-2:]] == ["DONE", "IDLE"]
    assert statuses(tm)[-2]["task_id"] == "t1"


def test_route_runs_in_order(tm):
    for i, w in enumerate(["B", "A"]):
        dispatch(tm, goto=w, task_id=f"r{i}")
    tm._tick()
    assert tm.nav_client.goals[-1][0].pose.pose.position.x == 3.0  # B first
    answer(tm, succeeded=True)
    tm._tick()
    assert tm.current_task.task_id == "r1"


def test_unknown_waypoint_is_rejected_on_the_status_stream(tm):
    dispatch(tm, goto="Z", task_id="bad")
    s = statuses(tm)[-1]
    assert s["rejected"]["task_id"] == "bad" and "Z" in s["rejected"]["reason"]
    assert not tm.queue


def test_cancel_queued_and_running(tm):
    dispatch(tm, goto="A", task_id="run")
    dispatch(tm, goto="B", task_id="wait")
    tm._tick()
    h = answer(tm)            # accepted, still driving
    tm.subs["/robot_0/cancel_task"](_Msg("wait"))
    assert [t.task_id for t in tm.queue] == [] and tm.state == "NAV_TO_GOAL"
    tm.subs["/robot_0/cancel_task"](_Msg("run"))
    assert h.cancelled and tm.state == "IDLE" and statuses(tm)[-2]["state"] == "CANCELLED"
    # Nav2's late result for the cancelled goal must not touch whatever runs next.
    h.result_future.resolve(types.SimpleNamespace(status=6))
    assert statuses(tm)[-1]["state"] == "IDLE"


def test_rename_after_queueing_is_harmless(tm):
    dispatch(tm, goto="A", task_id="snap")
    tm.wps_file.write_text(json.dumps({"sim": [{"name": "Dock", "x": 1, "y": 2, "yaw": 0}]}))
    dispatch(tm, goto="Dock", task_id="new")  # reloads the set; "A" no longer exists
    tm._tick()                                 # must not KeyError on the stale name
    assert tm.current_task.task_id == "snap"


def test_waits_for_nav2_then_retries_rejections_during_startup(tm):
    tm.nav_client.ready = False
    dispatch(tm, goto="A", task_id="early")
    tm._tick()
    assert tm.state == "IDLE" and not tm.nav_client.goals   # held, not failed
    tm.nav_client.ready = True
    tm._tick()
    answer(tm, accepted=False)                 # server up but bt_navigator inactive
    assert tm.state == "IDLE" and [t.task_id for t in tm.queue] == ["early"]
    assert "FAILED" not in [s["state"] for s in statuses(tm)]
    tm._tick()
    assert len(tm.nav_client.goals) == 1       # backing off, no resend yet
    tm.clock["t"] += tm.mod.NAV_RETRY_SEC
    tm._tick()
    answer(tm, succeeded=True)
    assert statuses(tm)[-2] == {**statuses(tm)[-2], "task_id": "early", "state": "DONE"}


def test_rejection_after_the_grace_window_fails(tm):
    dispatch(tm, goto="A", task_id="late")
    tm._tick()
    tm.clock["t"] += tm.mod.NAV_STARTUP_GRACE_SEC + 1
    answer(tm, accepted=False)
    assert statuses(tm)[-2]["state"] == "FAILED"


def test_task_status_is_latched(tm):
    # fleet_tasks.py adopts what task_manager still holds after a restart of
    # its own: that only works if the last status reaches a late subscriber.
    qos = tm.pubs["/robot_0/task_status"].qos
    assert qos.durability == "transient_local" and qos.depth == 1


def test_carrying_task_skips_the_pickup_leg(tm):
    dispatch(tm, pickup="A", dropoff="B", task_id="fleet-7", carrying=True)
    assert statuses(tm)[-1]["queue"][0]["carrying"] is True
    tm._tick()
    assert tm.state == "NAV_TO_DROPOFF"
    assert tm.nav_client.goals[-1][0].pose.pose.position.x == 3.0  # B, not A


def test_exploration_resumes_only_after_the_task_that_stopped_it(tm):
    cmds = tm.pubs["/robot_0/explore_cmd"].sent
    explore = tm.subs["/robot_0/explore_status"]
    explore(_Msg(json.dumps({"state": "exploring"})))
    dispatch(tm, goto="A", task_id="t1")
    assert cmds == ["stop"]
    tm._tick()
    assert tm.state == "IDLE"   # explorer hasn't confirmed the stop yet
    explore(_Msg(json.dumps({"state": "stopped"})))
    tm._tick()
    assert tm.state == "IDLE"   # Nav2 is still halting the explorer's goal: ours would go down with it
    tm.clock["t"] += tm.mod.EXPLORER_HALT_SEC
    tm._tick()
    answer(tm, succeeded=True)
    tm._tick()
    assert cmds == ["stop", "start"]
    tm._tick()
    assert cmds == ["stop", "start"]   # once, not every idle tick


def test_idle_never_starts_an_explorer_nobody_stopped(tm):
    dispatch(tm, goto="A", task_id="t1")
    tm._tick()
    answer(tm, succeeded=True)
    tm._tick()
    assert tm.pubs["/robot_0/explore_cmd"].sent == []


# -- package tasks: the magnet exchange ---------------------------------------------

PLACE = {"x": -8.02, "y": 9.9, "z": 0.8, "yaw": 1.5708}
CARGO = {"size": [0.24, 0.18, 0.12], "face": "+x", "at": {"x": -7.9, "y": 9.9}}


def package(tm, task_id="p1", pickup=None, dropoff=None, **over):
    dispatch(tm, task_id=task_id, package="pkg_0", pickup=pickup, dropoff=dropoff,
             place=PLACE, **CARGO, **over)


def requests(tm):
    return [json.loads(m) for m in tm.pubs["/robot_0/pick_request"].sent]


def result(tm, text):
    tm.subs["/robot_0/pick_result"](_Msg(text))


def test_package_task_without_legs_runs_with_no_nav2_at_all(tm):
    tm.nav_client.ready = False                    # Nav2 never came up: irrelevant to this task
    package(tm)
    assert statuses(tm)[-1]["queue"][0] == {"task_id": "p1", "kind": "pickup", "pickup": "here",
                                            "dropoff": "here", "package": "pkg_0"}
    tm._tick()
    assert tm.state == "PICKING" and tm.nav_client.goals == []
    assert requests(tm) == [{"cmd": "attach", "package": "pkg_0", "task_id": "p1", **CARGO}]
    result(tm, "picked")
    assert tm.state == "PLACING"                   # no dropoff leg: straight to the place
    assert requests(tm)[-1] == {"cmd": "detach", "package": "pkg_0", "task_id": "p1",
                                "place": PLACE, **CARGO}
    result(tm, "placed")
    assert [s["state"] for s in statuses(tm)[-2:]] == ["DONE", "IDLE"]
    assert statuses(tm)[-2]["task_id"] == "p1"


def test_package_task_with_legs_drives_between_the_two_exchanges(tm):
    package(tm, pickup={"name": "pose", "x": 5.0, "y": 6.0, "yaw": 1.0}, dropoff="B")
    tm._tick()
    assert tm.state == "NAV_TO_PICKUP"
    goal = tm.nav_client.goals[-1][0].pose.pose
    assert (goal.position.x, goal.position.y) == (5.0, 6.0)      # the inline pose, not a waypoint
    assert requests(tm) == []                                    # nothing asked of the arm yet
    answer(tm, succeeded=True)
    assert tm.state == "PICKING" and requests(tm)[-1]["cmd"] == "attach"
    result(tm, "picked")
    assert tm.state == "NAV_TO_DROPOFF"
    assert tm.nav_client.goals[-1][0].pose.pose.position.x == 3.0   # waypoint B
    answer(tm, succeeded=True)
    assert tm.state == "PLACING" and requests(tm)[-1]["cmd"] == "detach"
    result(tm, "placed")
    assert statuses(tm)[-2]["state"] == "DONE"


def test_a_failed_pick_fails_the_task_and_frees_the_queue(tm):
    package(tm, task_id="p1")
    package(tm, task_id="p2")
    tm._tick()
    result(tm, "failed")
    assert [s["state"] for s in statuses(tm)[-2:]] == ["FAILED", "IDLE"]
    assert statuses(tm)[-2]["task_id"] == "p1"
    tm._tick()
    assert tm.current_task.task_id == "p2" and requests(tm)[-1]["task_id"] == "p2"


def test_a_silent_controller_times_out(tm):
    package(tm)
    tm._tick()
    tm.clock["t"] += tm.mod.PICK_TIMEOUT_SEC - 1
    tm._tick()
    assert tm.state == "PICKING"
    tm.clock["t"] += 2
    tm._tick()
    assert statuses(tm)[-2]["state"] == "FAILED" and tm.state == "IDLE"
    assert requests(tm)[-1] == {"cmd": "cancel"}                 # arm stops, magnet off
    assert tm._pick_deadline is None


def test_results_out_of_turn_are_ignored(tm):
    result(tm, "picked")                                         # nothing running
    package(tm)
    tm._tick()
    result(tm, "placed")                                         # wrong state for it
    assert tm.state == "PICKING"
    result(tm, "picked")
    result(tm, "picked")                                         # a duplicate must not re-advance
    assert tm.state == "PLACING" and len(requests(tm)) == 2


def test_cancelling_mid_pick_tells_the_controller(tm):
    package(tm)
    tm._tick()
    tm.subs["/robot_0/cancel_task"](_Msg("p1"))
    assert requests(tm)[-1] == {"cmd": "cancel"}
    assert statuses(tm)[-2]["state"] == "CANCELLED" and tm.state == "IDLE"
    result(tm, "picked")                                         # its late answer is ignored
    assert tm.current_task is None


@pytest.mark.parametrize("payload", [
    {"package": "pkg_0", "place": PLACE, **{k: v for k, v in CARGO.items() if k != "face"}},
    {"package": "pkg_0", **CARGO},                                # no place
    {"package": "pkg_0", "place": {"x": 1}, **CARGO},
    {"package": "pkg_0", "place": PLACE, "size": [1, 2], "face": "+x", "at": CARGO["at"]},
    {"package": "pkg_0", "place": PLACE, **CARGO, "pickup": "Z"},      # unknown waypoint
    {"package": "pkg_0", "place": PLACE, **CARGO, "dropoff": {"x": 1}},  # pose with no y
])
def test_a_malformed_package_task_is_rejected_on_the_status_stream(tm, payload):
    dispatch(tm, task_id="bad", **payload)
    assert statuses(tm)[-1]["rejected"]["task_id"] == "bad"
    assert len(tm.queue) == 0


def test_the_seams_probe_to_task_manager_to_pick_controller(tm):
    """What the test layer sends, what task_manager makes of it and what the pick
    controller reads must be the same contract: each side is otherwise only tested
    against its own stand-in for the other."""
    sys.path.insert(0, str(REPO_ROOT))
    from simtest import spec
    from simtest.probe import dispatch_body
    from magnet_pick import parse_request

    resolved = spec.load("pick_place_smoke")["variants"][0][1]["tasks"][0]
    body = dispatch_body(dict(resolved, task_id="simtest_t0"))
    dispatch(tm, **body)
    assert "rejected" not in statuses(tm)[-1], statuses(tm)[-1]
    assert statuses(tm)[-1]["queue"][0]["package"] == "pkg_0"
    tm._tick()
    attach = requests(tm)[0]
    assert parse_request(json.dumps(attach)) == attach and attach["at"] == body["at"]
    result(tm, "picked")
    detach = requests(tm)[-1]
    assert parse_request(json.dumps(detach)) == detach and detach["place"] == body["place"]
    result(tm, "placed")
    assert statuses(tm)[-2]["state"] == "DONE" and statuses(tm)[-2]["task_id"] == "simtest_t0"


def test_a_pick_only_task_is_done_at_the_pick_and_never_lets_go(tm):
    dispatch(tm, task_id="p1", package="pkg_0", pickup=None, dropoff=None, place=None, **CARGO)
    assert "rejected" not in statuses(tm)[-1], statuses(tm)[-1]
    tm._tick()
    assert requests(tm)[-1]["cmd"] == "attach"
    result(tm, "picked")
    assert tm.state == "IDLE" and statuses(tm)[-2]["state"] == "DONE"
    assert [r["cmd"] for r in requests(tm)] == ["attach"]        # no detach, ever


def test_a_package_task_may_leave_the_location_to_the_robot(tm):
    dispatch(tm, task_id="p1", package="pkg_0", pickup=None, dropoff=None, place=PLACE, **{**CARGO, "at": None})
    assert "rejected" not in statuses(tm)[-1], statuses(tm)[-1]
    tm._tick()
    assert requests(tm)[-1]["at"] is None


def test_the_marker_id_reaches_the_pick_controller(tm):
    dispatch(tm, task_id="p1", package="pkg_0", pickup=None, dropoff=None, place=PLACE, marker=4, **CARGO)
    tm._tick()
    assert requests(tm)[-1]["marker"] == 4


def test_a_package_task_that_says_nothing_about_placing_is_refused(tm):
    dispatch(tm, task_id="p1", package="pkg_0", pickup=None, dropoff=None, **CARGO)
    assert "rejected" in statuses(tm)[-1]


def test_nav_only_dispatches_are_untouched_by_all_this(tm):
    dispatch(tm, pickup="A", dropoff="B", task_id="n1")
    assert "package" not in statuses(tm)[-1]["queue"][0]
    tm._tick()
    assert tm.state == "NAV_TO_PICKUP"
    answer(tm, succeeded=True)
    assert tm.state == "PICKING" and requests(tm) == []          # a dwell, no pick_request
    tm.clock["t"] += tm.mod.DWELL_SEC + 0.1
    tm._tick()
    assert tm.state == "NAV_TO_DROPOFF"



# -- the real robot's package task (arm_driver + pick_core, the zone survey) --------------------

@pytest.fixture
def real(tmp_path, monkeypatch):
    _install_stubs()
    wps = tmp_path / "nav_waypoints.json"
    wps.write_text(json.dumps({"real": [
        {"name": "shelf", "x": 1, "y": 2, "yaw": 0},
        {"name": "table", "x": 3, "y": 4, "yaw": 1.5},
    ]}))
    monkeypatch.setenv("SORTBOTS_NAV_WAYPOINTS", str(wps))
    sys.path.insert(0, str(REPO_ROOT / "nodes"))
    sys.modules.pop("task_manager", None)
    import task_manager
    clock = {"t": 1000.0}
    monkeypatch.setattr(task_manager.time, "monotonic", lambda: clock["t"])
    node = task_manager.TaskManager("robot_0", "real")
    node.clock, node.mod = clock, task_manager
    yield node
    sys.path.remove(str(REPO_ROOT / "nodes"))


def survey_cmds(tm):
    return [json.loads(m) for m in tm.pubs["/robot_0/zone_survey_cmd"].sent]


def survey_says(tm, ok, note="", task_id="r1"):
    tm.subs["/robot_0/zone_survey_result"](_Msg(json.dumps({"task_id": task_id, "ok": ok, "note": note})))


def mode_is(tm, mode):
    tm.subs["/robot_0/robot_mode"](_Msg(json.dumps({"mode": mode, "mapping": "running"})))


def mode_cmds(tm):
    return [json.loads(m) for m in tm.pubs["/robot_0/robot_mode_cmd"].sent]


def test_real_package_task_runs_the_whole_flow(real):
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1          # a zone_survey node is up
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table")
    assert statuses(real)[-1]["queue"][0] == {"task_id": "r1", "kind": "pickup", "pickup": "shelf",
                                              "dropoff": "table", "package": "10", "marker": 10}
    real._tick()
    assert real.state == "NAV_TO_PICKUP"
    answer(real, succeeded=True)
    # at the stage pose: the survey first, no pick yet
    assert real.state == "PICKING" and statuses(real)[-1]["step"] == "survey"
    assert survey_cmds(real) == [{"cmd": "survey", "task_id": "r1", "kind": "pick", "zone": "shelf"}]
    assert requests(real) == []
    survey_says(real, True)
    assert requests(real) == [{"cmd": "auto", "id": 10, "task_id": "r1", "return_to_start": True}]
    # in the basket: nav mode before Nav2 drives
    mode_is(real, "manip")
    result(real, "picked")
    assert mode_cmds(real)[-1] == {"mode": "nav"} and len(real.nav_client.goals) == 1
    real._tick()
    assert len(real.nav_client.goals) == 1                        # still manip: no goal yet
    mode_is(real, "nav")
    real._tick()
    assert real.state == "NAV_TO_DROPOFF" and real.nav_client.goals[-1][0].pose.pose.position.x == 3.0
    answer(real, succeeded=True)
    assert real.state == "PLACING" and survey_cmds(real)[-1]["kind"] == "drop"
    survey_says(real, True)
    # with the drop-off's own pose: arm_driver drives the last of the way onto it
    assert requests(real)[-1] == {"cmd": "unload", "id": 10, "task_id": "r1",
                                  "approach": {"x": 3.0, "y": 4.0, "yaw": 1.5}}
    result(real, "placed")
    assert [s["state"] for s in statuses(real)[-2:]] == ["DONE", "IDLE"]
    assert mode_cmds(real)[-1] == {"mode": "nav"}


def test_real_survey_that_says_no_fails_the_task_with_why(real):
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1
    dispatch(real, task_id="r1", marker=4, pickup="shelf", dropoff="table")
    real._tick()
    answer(real, succeeded=True)
    survey_says(real, False, "not enough seen right 40%")
    assert requests(real) == []
    s = statuses(real)[-2]
    assert s["state"] == "FAILED" and "not enough seen" in s["reason"]


def test_real_survey_answer_for_another_task_is_ignored_and_a_silent_one_times_out(real):
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1
    dispatch(real, task_id="r1", marker=4, pickup="shelf", dropoff="table")
    real._tick()
    answer(real, succeeded=True)
    survey_says(real, True, task_id="old")
    assert requests(real) == [] and real.state == "PICKING"
    real.clock["t"] += real.mod.SURVEY_TIMEOUT_SEC + 1
    real._tick()
    assert statuses(real)[-2]["state"] == "FAILED"
    assert survey_cmds(real)[-1] == {"cmd": "cancel"}


def test_real_without_a_survey_node_or_with_survey_off_goes_straight_to_the_pick(real):
    dispatch(real, task_id="r1", marker=10, pickup=None, dropoff=None)
    real._tick()
    assert requests(real) == [{"cmd": "auto", "id": 10, "task_id": "r1", "return_to_start": True}] and survey_cmds(real) == []
    result(real, "failed")
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1
    dispatch(real, task_id="r2", marker=10, pickup=None, dropoff=None, survey=False)
    real._tick()
    assert requests(real)[-1]["task_id"] == "r2" and survey_cmds(real) == []


def test_real_robot_stuck_in_manip_fails_after_the_mode_timeout(real):
    dispatch(real, task_id="r1", marker=10, pickup=None, dropoff="table")
    real._tick()
    result(real, "picked")
    n = len(mode_cmds(real))
    real.clock["t"] += real.mod.MODE_RESEND_SEC + 0.1
    real._tick()
    assert len(mode_cmds(real)) == n + 1                           # asked again
    real.clock["t"] += real.mod.MODE_TIMEOUT_SEC
    real._tick()
    s = statuses(real)[-2]
    assert s["state"] == "FAILED" and "manipulation mode" in s["reason"]
    assert real.nav_client.goals == []


def test_real_task_from_manip_mode_asks_for_nav_before_the_first_leg(real):
    mode_is(real, "manip")
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table")
    real._tick()
    assert real.nav_client.goals == [] and mode_cmds(real) == [{"mode": "nav"}]
    mode_is(real, "nav")
    real._tick()
    assert real.state == "NAV_TO_PICKUP"


def test_cancel_mid_survey_tells_the_survey(real):
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table")
    real._tick()
    answer(real, succeeded=True)
    real.subs["/robot_0/cancel_task"](_Msg("r1"))
    assert survey_cmds(real)[-1] == {"cmd": "cancel"} and statuses(real)[-2]["state"] == "CANCELLED"
    survey_says(real, True)                                        # late: nothing happens
    assert requests(real) == []


@pytest.mark.parametrize("payload", [
    {"package": "x", "pickup": "shelf", "dropoff": "table"},              # no marker
    {"marker": 99, "pickup": "shelf", "dropoff": "table"},                # not a 4x4_50 id
    {"marker": True, "pickup": "shelf", "dropoff": "table"},
    {"marker": 10, "pickup": "nowhere", "dropoff": "table"},
])
def test_real_malformed_package_tasks_are_rejected(real, payload):
    dispatch(real, task_id="bad", **payload)
    assert statuses(real)[-1]["rejected"]["task_id"] == "bad" and real.queue == deque()


def test_real_nav_only_task_is_still_a_dwell(real):
    dispatch(real, task_id="n1", pickup="shelf", dropoff="table")
    real._tick()
    answer(real, succeeded=True)
    assert real.state == "PICKING" and requests(real) == [] and survey_cmds(real) == []


# -- a couple of words on a FAILED status (`brief`, the operator view's task row) ---------------

@pytest.mark.parametrize("status,code,want", [
    (6, 206, "goal blocked"), (6, 208, "no path"), (6, 202, "no path"), (6, 105, "stuck"),
    (6, 101, "drive failed"), (6, 0, "nav failed"), (6, None, "nav failed"), (5, 0, "nav cancelled"),
])
def test_nav_brief(tm, status, code, want):
    assert tm.mod.nav_brief(status, code) == want


def test_a_failed_nav_says_why_in_brief_and_reason(tm):
    dispatch(tm, goto="A", task_id="t1")
    tm._tick()
    _goal, f = tm.nav_client.goals[-1]
    h = _Handle(True)
    f.resolve(h)
    h.result_future.resolve(types.SimpleNamespace(
        status=6, result=types.SimpleNamespace(error_code=206, error_msg="goal occupied")))
    s = statuses(tm)[-2]
    assert s["state"] == "FAILED" and s["brief"] == "goal blocked" and "206" in s["reason"]
    assert "brief" not in statuses(tm)[-1]                         # IDLE carries no reason


def test_real_failures_carry_a_brief(real):
    real.pubs["/robot_0/zone_survey_cmd"].listeners = 1
    dispatch(real, task_id="r1", marker=10, pickup=None, dropoff=None)
    real._tick()
    survey_says(real, False, "not enough seen front 75% (want 85%)")
    assert statuses(real)[-2]["brief"] == "zone unseen"
    dispatch(real, task_id="r2", marker=10, pickup=None, dropoff=None, survey=False)
    real._tick()
    result(real, "failed")
    assert statuses(real)[-2]["brief"] == "pick failed"



# -- arrival heading "any" (a waypoint that doesn't care which way the robot ends up facing) ----

def test_arrival_yaw(tm):
    ay = tm.mod.arrival_yaw
    assert ay(3, 4, 1.0, "fixed", (0, 0, 0)) == 1.0
    assert ay(3, 4, 1.0, "any", None) == 1.0                        # no pose: the waypoint's own
    assert ay(1, 1, 0.0, "any", (0, 0, 2.0)) == pytest.approx(math.pi / 4)
    assert ay(0.1, 0.0, 0.5, "any", (0, 0, 2.0)) == 2.0             # nearly there: no turn


def test_an_any_heading_waypoint_is_driven_to_along_the_way_in(tm):
    tm.wps_file.write_text(json.dumps({"sim": [{"name": "N", "x": 0, "y": 5, "yaw": 0, "heading": "any"}]}))
    tm._odom_pose = (0.0, 0.0, 0.0)
    dispatch(tm, goto="N", task_id="g1")
    tm._tick()
    o = tm.nav_client.goals[-1][0].pose.pose.orientation
    assert math.atan2(2 * o.w * o.z, 1 - 2 * o.z * o.z) == pytest.approx(math.pi / 2)   # facing +y, toward N



# -- the box seen on the way to the pickup (arm_driver's package watch) ------------------------

def seen(tm, x, y, box=10):
    tm.subs["/robot_0/package_seen"](_Msg(json.dumps({"id": box, "marker": box, "x": x, "y": y, "z": 0.8})))


def watch_cmds(tm):
    return [json.loads(m) for m in tm.pubs["/robot_0/package_watch"].sent]


def test_the_box_seen_close_stops_nav_and_picks_from_there(real):
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table", survey=False)
    real._tick()
    assert watch_cmds(real) == [{"on": True, "ids": [10]}]
    h = answer(real)                                              # Nav2 accepted, still driving
    real._fb_pose = (0.0, 0.0, 0.0, real.clock["t"])
    seen(real, 0.8, 0.1)
    assert real.state == "NAV_TO_PICKUP"                          # one sighting isn't enough
    seen(real, 0.82, 0.12)
    assert h.cancelled and real.state == "PICKING"
    assert requests(real)[-1] == {"cmd": "auto", "id": 10, "task_id": "r1", "return_to_start": True}
    assert watch_cmds(real)[-1] == {"on": False}
    h.result_future.resolve(types.SimpleNamespace(status=5))     # the cancelled goal's answer
    assert real.state == "PICKING"                                # ... is not a failure


def test_the_box_seen_far_reaims_nav_once_in_front_of_it(real):
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table", survey=False)
    real._tick()
    first = answer(real)
    real._fb_pose = (0.0, 0.0, 0.0, real.clock["t"])
    seen(real, 2.0, 0.0); seen(real, 2.02, 0.0)
    goal = real.nav_client.goals[-1][0].pose.pose
    assert len(real.nav_client.goals) == 2 and goal.position.x == pytest.approx(2.01 - 0.8, abs=0.02)
    assert real.state == "NAV_TO_PICKUP"
    first.result_future.resolve(types.SimpleNamespace(status=6))   # the preempted goal: ignored
    assert real.state == "NAV_TO_PICKUP"
    seen(real, 2.0, 0.0); seen(real, 2.0, 0.0)
    assert len(real.nav_client.goals) == 2                         # re-aimed once only


def test_another_box_or_a_stale_pose_is_ignored(real):
    dispatch(real, task_id="r1", marker=10, pickup="shelf", dropoff="table", survey=False)
    real._tick()
    answer(real)
    real._fb_pose = (0.0, 0.0, 0.0, real.clock["t"] - 5.0)        # no fresh map pose
    seen(real, 0.5, 0.0); seen(real, 0.5, 0.0)
    real._fb_pose = (0.0, 0.0, 0.0, real.clock["t"])
    seen(real, 0.5, 0.0, box=4); seen(real, 0.5, 0.0, box=4)
    assert real.state == "NAV_TO_PICKUP"


# -- drop tasks: a pinned table, the arm on the robot ----------------------------------------

def _map(res=0.05, n=120, table=(0.0, 1.2, 0.0, 0.8)):
    """A free 6 x 6 m room round (0, 0) with one table on it, as a nav_msgs/OccupancyGrid."""
    data = [0] * (n * n)
    x0, x1, y0, y1 = table
    for i in range(int((y0 + 3) / res), int((y1 + 3) / res)):
        for j in range(int((x0 + 3) / res), int((x1 + 3) / res)):
            data[i * n + j] = 100
    pos = types.SimpleNamespace(x=-3.0, y=-3.0)
    return types.SimpleNamespace(data=data, info=types.SimpleNamespace(
        width=n, height=n, resolution=res, origin=types.SimpleNamespace(position=pos)))


def arm_tasks(node):
    return [json.loads(m) for m in node.pubs["/robot_0/arm_task"].sent]


def drop(node, task_id="d1", **pin):
    dispatch(node, task_id=task_id, drop={"x": 0.6, "y": 0.1, "cls": "table", **pin})


def test_drop_parks_beside_the_table_then_asks_the_arm_by_task_id(tm):
    tm.subs["/map"](_map())
    drop(tm)
    assert statuses(tm)[-1]["queue"] == [{"task_id": "d1", "kind": "drop",
                                          "drop": {"x": 0.6, "y": 0.1, "cls": "table"}}]
    tm._tick()
    assert tm.state == "NAV_TO_DROPOFF"
    goal = tm.nav_client.goals[-1][0].pose.pose.position
    assert goal.y < -0.1                                   # beside the table's near (south) edge
    assert arm_tasks(tm) == []
    answer(tm, succeeded=True)
    assert tm.state == "PLACING"
    assert arm_tasks(tm) == [{"cmd": "drop", "task_id": "d1", "x": 0.6, "y": 0.1, "cls": "table"}]
    assert tm.pubs["/robot_0/pick_request"].sent == []      # never on the operator's pick topic
    tm.subs["/robot_0/pick_result"](_Msg(json.dumps({"task_id": "other", "result": "placed"})))
    assert tm.state == "PLACING"                           # someone else's answer
    tm.subs["/robot_0/pick_result"](_Msg("placed"))        # a bare word is the sim's controller's
    assert tm.state == "PLACING"
    tm.subs["/robot_0/pick_result"](_Msg(json.dumps({"task_id": "d1", "result": "placed"})))
    assert [s["state"] for s in statuses(tm)[-2:]] == ["DONE", "IDLE"]


def test_a_refused_drop_fails_with_the_arms_reason(tm):
    tm.subs["/map"](_map())
    drop(tm)
    tm._tick()
    answer(tm, succeeded=True)
    tm.subs["/robot_0/pick_result"](_Msg(json.dumps({"task_id": "d1", "result": "failed",
                                                     "note": "the table is full"})))
    failed = [s for s in statuses(tm) if s["state"] == "FAILED"]
    assert failed and "table is full" in failed[-1]["reason"] and failed[-1]["brief"] == "drop failed"
    assert tm.state == "IDLE"


def test_cancelling_a_drop_mid_place_cancels_only_that_task_on_the_arm(tm):
    tm.subs["/map"](_map())
    drop(tm)
    tm._tick()
    answer(tm, succeeded=True)
    tm.subs["/robot_0/cancel_task"](_Msg("d1"))
    assert arm_tasks(tm)[-1] == {"cmd": "cancel", "task_id": "d1"}
    assert tm.pubs["/robot_0/pick_request"].sent == []
    assert statuses(tm)[-2]["state"] == "CANCELLED"


def test_a_drop_without_a_map_or_a_table_fails_saying_why(tm):
    drop(tm)
    tm._tick()
    assert "no /map" in [s for s in statuses(tm) if s["state"] == "FAILED"][-1]["reason"]
    tm.subs["/map"](_map(table=(9, 9, 9, 9)))
    drop(tm, task_id="d2")
    tm._tick()
    assert "no obstacle edge" in [s for s in statuses(tm) if s["state"] == "FAILED"][-1]["reason"]
    assert tm.nav_client.goals == [] and tm.state == "IDLE"


def test_a_malformed_drop_is_rejected(tm):
    dispatch(tm, task_id="bad", drop={"x": "here"})
    assert statuses(tm)[-1]["rejected"]["task_id"] == "bad"


def test_a_real_drop_from_manip_mode_asks_for_nav_first_and_leaves_it_in_nav(real):
    mode_is(real, "manip")
    real.subs["/map"](_map())
    drop(real)
    real._tick()
    assert real.nav_client.goals == [] and mode_cmds(real) == [{"mode": "nav"}]
    mode_is(real, "nav")
    real._tick()
    assert real.state == "NAV_TO_DROPOFF"
    answer(real, succeeded=True)
    real.subs["/robot_0/pick_result"](_Msg(json.dumps({"task_id": "d1", "result": "placed"})))
    assert mode_cmds(real)[-1] == {"mode": "nav"} and statuses(real)[-2]["state"] == "DONE"
PARK = {"name": "T1", "x": 0.6, "y": -0.6, "yaw": 1.5708}


def test_a_drop_with_a_park_pose_drives_there_without_the_map(tm):
    """A waypoint with a place (the 3D view): the operator chose the pose and heading, so no
    approach search, and no /map needed."""
    dispatch(tm, task_id="d1", drop={"x": 0.6, "y": 0.1, "cls": "table"}, park=PARK)
    assert statuses(tm)[-1]["queue"] == [{"task_id": "d1", "kind": "drop", "at": "T1",
                                          "drop": {"x": 0.6, "y": 0.1, "cls": "table"}}]
    tm._tick()
    assert tm.state == "NAV_TO_DROPOFF"
    pose = tm.nav_client.goals[-1][0].pose.pose
    assert (pose.position.x, pose.position.y) == (0.6, -0.6)
    assert pose.orientation.z == pytest.approx(math.sin(PARK["yaw"] / 2))
    answer(tm, succeeded=True)
    assert tm.state == "PLACING"
    assert arm_tasks(tm) == [{"cmd": "drop", "task_id": "d1", "x": 0.6, "y": 0.1, "cls": "table"}]
    tm.subs["/robot_0/pick_result"](_Msg(json.dumps({"task_id": "d1", "result": "placed"})))
    assert [s["state"] for s in statuses(tm)[-2:]] == ["DONE", "IDLE"]


@pytest.mark.parametrize("park", [{"x": 0.6}, {"x": "a", "y": 0.0}, "T1", {"x": float("nan"), "y": 0.0},
                                  {"name": "far", "x": 4.0, "y": 0.1}])
def test_a_bad_park_pose_is_rejected(tm, park):
    dispatch(tm, task_id="bad", drop={"x": 0.6, "y": 0.1, "cls": "table"}, park=park)
    assert statuses(tm)[-1]["rejected"]["task_id"] == "bad"
    assert not tm.queue
