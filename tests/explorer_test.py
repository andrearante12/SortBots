"""Offline tests for nodes/explorer.py's goal handling: what a stop stops, and what happens
while Nav2 is still answering.

Minimal stand-ins for rclpy, tf2 and the message packages go into sys.modules first, as in
task_manager_test.py, so these run under the system python3 with nothing sourced. The fake
action clients record goals and the test decides how and when Nav2 answers; the fake TF says
where the robot is.
"""
from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SUCCEEDED, ABORTED = 4, 6
RES = 0.1


class _Any:
    """A message that takes any field, nested ones included."""
    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        v = _Any()
        self.__dict__[name] = v
        return v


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
    def __init__(self, accepted=True):
        self.accepted, self.cancelled, self.done = accepted, False, _Future()

    def get_result_async(self):
        return self.done

    def cancel_goal_async(self):
        self.cancelled = True


class _ActionClient:
    def __init__(self, _node, _type, name):
        self.name, self.sent = name, []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        f = _Future()
        self.sent.append((goal, f))
        return f


class _Node:
    now = 100.0

    def __init__(self, _name):
        self.subs, self.pubs, self.log = {}, {}, []

    def get_logger(self):
        say = lambda m, **k: self.log.append(m)
        return types.SimpleNamespace(info=say, warn=say, error=say)

    def create_publisher(self, _type, topic, _qos):
        pub = types.SimpleNamespace(sent=[])
        pub.publish = pub.sent.append
        self.pubs[topic] = pub
        return pub

    def create_subscription(self, _type, topic, cb, _qos):
        self.subs[topic] = cb
        return topic

    def destroy_subscription(self, topic):
        self.subs.pop(topic, None)

    def create_timer(self, *_a, **_k):
        pass

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            nanoseconds=int(_Node.now * 1e9), to_msg=lambda: None))


class _Buffer:
    pose = {}   # frame -> (x, y, yaw) of the robot

    def lookup_transform(self, frame, _child, _time):
        x, y, yaw = _Buffer.pose[frame]
        return _Any(transform=_Any(translation=_Any(x=x, y=y), rotation=_Any(
            x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


def _install_stubs():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m

    class _Msg(_Any):
        ADD, DELETEALL, SPHERE = 0, 3, 2

    class _Marker(_Msg):
        pass

    class _MarkerArray:
        def __init__(self):
            self.markers = []

    class _String:
        def __init__(self, data=""):
            self.data = data

    action = lambda: types.SimpleNamespace(Goal=_Any)
    policy = types.SimpleNamespace(TRANSIENT_LOCAL=1, RELIABLE=1, VOLATILE=2, BEST_EFFORT=2)
    mod("rclpy", init=None, spin=None, shutdown=None, time=types.SimpleNamespace(Time=lambda: None))
    mod("rclpy.action", ActionClient=_ActionClient)
    mod("rclpy.clock", Clock=lambda **k: None, ClockType=types.SimpleNamespace(STEADY_TIME=1))
    mod("rclpy.node", Node=_Node)
    mod("rclpy.qos", QoSProfile=lambda **k: None, QoSDurabilityPolicy=policy, QoSReliabilityPolicy=policy)
    mod("rclpy.utilities", remove_ros_args=lambda args: args)
    mod("tf2_ros", Buffer=_Buffer, TransformListener=lambda *_a: types.SimpleNamespace(unregister=lambda: None))
    mod("action_msgs")
    mod("action_msgs.msg", GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=SUCCEEDED))
    mod("builtin_interfaces")
    mod("builtin_interfaces.msg", Duration=_Any)
    mod("geometry_msgs")
    mod("geometry_msgs.msg", PoseStamped=_Any)
    mod("nav2_msgs")
    mod("nav2_msgs.action", ComputePathToPose=action(), NavigateToPose=action(), Spin=action())
    mod("nav_msgs")
    mod("nav_msgs.msg", OccupancyGrid=_Any)
    mod("std_msgs")
    mod("std_msgs.msg", ColorRGBA=_Any, String=_String, Bool=_Any)
    mod("visualization_msgs")
    mod("visualization_msgs.msg", Marker=_Marker, MarkerArray=_MarkerArray)


@pytest.fixture
def make(monkeypatch):
    before = set(sys.modules)
    _install_stubs()
    sys.path.insert(0, str(REPO_ROOT / "nodes"))
    sys.modules.pop("explorer", None)
    import explorer

    def build(**over):
        cfg = dict(explorer.load_config(REPO_ROOT / "configs" / "explorer.yaml"),
                   startup_spin=False, precheck_path=True, min_frontier_cells=4, max_run_time_s=0)
        cfg.update(over)
        _Node.now = 100.0
        node = explorer.ExplorerNode("robot_0", cfg, autostart=True, map_topic="/map")
        node.mod = explorer
        at(node, 2.0, 3.0)
        room(node)
        return node
    yield build
    sys.path.remove(str(REPO_ROOT / "nodes"))
    for name in set(sys.modules) - before | {"explorer"}:
        sys.modules.pop(name, None)


def room(node, known_to=6.0, height=6.0, length=30.0):
    """A corridor, walled above and below, mapped as far as x = known_to."""
    g = np.full((round(height / RES), round(length / RES)), -1, np.int16)
    g[:, : round(known_to / RES)] = 0
    g[0, : round(known_to / RES)] = g[-1, : round(known_to / RES)] = 100
    g[:, 0] = 100
    info = _Any(resolution=RES, width=g.shape[1], height=g.shape[0], origin=_Any(position=_Any(x=0.0, y=0.0)))
    node.subs["/map"](_Any(info=info, data=g.reshape(-1).tolist()))


def at(node, x, y, yaw=0.0):
    _Buffer.pose = {"map": (x, y, yaw)}


def tick(node, seconds=1.0):
    _Node.now += seconds
    node._tick()


def cmd(node, word):
    node.subs["/robot_0/explore_cmd"](types.SimpleNamespace(data=word))


def status(node):
    return json.loads(node.pubs["/robot_0/explore_status"].sent[-1].data)


def path_check(node, found=True, i=-1):
    """The planner answers path check i."""
    _goal, f = node.plan_client.sent[i]
    h = _Handle()
    f.resolve(h)
    poses = [1, 2] if found else []
    h.done.resolve(types.SimpleNamespace(status=SUCCEEDED if found else ABORTED,
                                         result=types.SimpleNamespace(path=types.SimpleNamespace(poses=poses))))


def accept(node, i=-1, accepted=True):
    """Nav2 answers navigation goal i."""
    h = _Handle(accepted)
    node.nav_client.sent[i][1].resolve(h)
    return h


def ends(handle, status_code):
    handle.done.resolve(types.SimpleNamespace(status=status_code))


def driving(node):
    """Tick until Nav2 is driving to a first goal; returns its handle."""
    tick(node)
    path_check(node)
    return accept(node)


# -- a stop ------------------------------------------------------------------------

def test_a_stop_cancels_the_goal_being_driven(make):
    n = make()
    a = driving(n)
    cmd(n, "stop")
    assert a.cancelled and status(n)["state"] == "stopped"
    ends(a, 5)
    assert status(n)["blacklisted"] == 0   # our own cancel is not a navigation failure


def test_a_stop_during_a_path_check_stops_the_old_goal_and_never_sends_the_new_one(make):
    # The robot drove another 3.9 m "stopped", and the next start crashed the node (2026-12-21).
    n = make()
    a = driving(n)
    room(n, known_to=12.0)          # the frontier it was going to is gone
    tick(n, 5.0)
    assert len(n.plan_client.sent) == 2 and not a.cancelled   # the next one is being checked
    cmd(n, "stop")
    assert a.cancelled
    path_check(n)
    assert len(n.nav_client.sent) == 1
    cmd(n, "start")
    tick(n)
    path_check(n)
    accept(n)
    tick(n)
    assert status(n)["state"] == "exploring"


def test_a_goal_nav2_accepts_after_the_stop_is_cancelled(make):
    n = make()
    tick(n)
    path_check(n)
    cmd(n, "stop")
    assert accept(n).cancelled


def test_a_stop_stops_the_startup_spin(make):
    n = make(startup_spin=True)
    tick(n)
    spin = _Handle()
    n.spin_client.sent[-1][1].resolve(spin)
    cmd(n, "stop")
    assert spin.cancelled
    cmd(n, "start")
    tick(n)
    assert len(n.spin_client.sent) == 2    # and a start spins again: nothing has been seen yet
    late = _Handle()
    cmd(n, "stop")
    n.spin_client.sent[-1][1].resolve(late)
    assert late.cancelled


def test_a_hint_does_not_set_a_stopped_explorer_moving(make):
    n = make()
    cmd(n, "stop")
    n.subs["/robot_0/explore_hint"](types.SimpleNamespace(data='{"x": 5.0, "y": 3.0}'))
    assert not n.plan_client.sent and not n.nav_client.sent


# -- waiting for Nav2 ----------------------------------------------------------------

def test_a_slow_path_check_is_waited_for_not_asked_again(make):
    # Asked again every tick, it disowned every answer: 295 checks in 5 minutes, 0 m driven.
    n = make()
    for _ in range(6):
        tick(n)
    assert len(n.plan_client.sent) == 1
    path_check(n)
    assert len(n.nav_client.sent) == 1


def test_a_path_check_that_never_comes_back_is_given_up_on(make):
    n = make()
    tick(n)
    tick(n, n.mod.GOAL_ANSWER_S + 1)
    assert len(n.plan_client.sent) == 2
    path_check(n, i=0)                      # the old answer after all
    assert not n.nav_client.sent


def test_an_old_goal_is_cancelled_when_nothing_can_replace_it(make):
    n = make()
    a = driving(n)
    room(n, known_to=12.0)
    tick(n, 5.0)
    room(n, known_to=30.0)                 # by the time the check says no path, all is mapped
    path_check(n, found=False)
    assert not a.cancelled
    tick(n)
    assert a.cancelled
