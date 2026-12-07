"""Exactly the topics the fleet nodes use cross the mesh, each by one transport.

commsim/configs/base.yaml lists the topics that may leave a host
(nodes/fleet_udp.py, or zenoh-bridge-ros2dds for a tcp transport); a node
renaming one would silently fall off the mesh, and a new topic added there by
mistake would put it on the radio. No ROS needed.
"""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import fleet_radio as fr  # noqa: E402
import fleet_tasks as ft  # noqa: E402
from commsim.core import fleet as F  # noqa: E402

CFG = F.load_config(REPO / "commsim/configs/base.yaml", REPO / "commsim/configs/hw_lab.yaml")


def test_bridge_topics_are_the_fleet_nodes_topics():
    assert sorted(CFG["hardware"]["ros_bridge"]["topics"]) == sorted(
        [fr.STATUS_TOPIC, fr.INTENT_TOPIC, ft.TASKS_TOPIC, fr.TRACKS_TOPIC])


def test_gateway_only_topics_stay_off_the_mesh():
    topics = CFG["hardware"]["ros_bridge"]["topics"]
    for local in (ft.REQUEST_TOPIC, ft.CANCEL_TOPIC, ft.BOARD_TOPIC):
        assert local not in topics


def test_status_topic_constant_matches_fleet_radio():
    assert F.STATUS_TOPIC == fr.STATUS_TOPIC


def _cfg(status="udp", tasks="udp"):
    import copy
    cfg = copy.deepcopy(CFG)
    cfg["protocol"]["status_transport"] = status
    cfg["hardware"]["ros_bridge"]["tasks_transport"] = tasks
    return cfg


def _bridge_allow(status="udp", tasks="udp"):
    cfg = _cfg(status, tasks)
    fleet = F.build_fleet(cfg)
    conf = F.ros_bridge_config(fleet[1], fleet, cfg)
    return None if conf is None else conf["plugins"]["ros2dds"]["allow"]["publishers"]


def test_topic_constants_match_the_nodes():
    assert (F.TASKS_TOPIC, F.INTENT_TOPIC) == (ft.TASKS_TOPIC, fr.INTENT_TOPIC)
    assert F.TRACKS_TOPIC == fr.TRACKS_TOPIC


def test_default_is_every_fleet_topic_over_udp_and_no_bridge():
    # 2026-11-13: bridge 1.5.1 stopped gateway -> robot /fleet/tasks for good
    # after the robot's fleet_tasks restarted (nodes/fleet_udp.py docstring)
    assert CFG["protocol"]["status_transport"] == "udp"
    assert CFG["hardware"]["ros_bridge"]["tasks_transport"] == "udp"
    assert sorted(F.udp_topics(CFG)) == sorted(CFG["hardware"]["ros_bridge"]["topics"])
    assert _bridge_allow() is None


def test_each_topic_on_exactly_one_transport():
    for status in ("udp", "tcp"):
        for tasks in ("udp", "tcp"):
            udp = F.udp_topics(_cfg(status, tasks))
            bridged = [a[1:-1].replace("\\", "") for a in (_bridge_allow(status, tasks) or [])]
            assert sorted(udp + bridged) == sorted(CFG["hardware"]["ros_bridge"]["topics"])
            assert not set(udp) & set(bridged)


def test_udp_status_is_not_also_bridged():
    allow = _bridge_allow("udp", "tcp")
    assert "^/fleet/status$" not in allow
    assert "^/fleet/intent$" in allow and "^/fleet/tasks$" in allow


def test_tcp_status_is_bridged():
    assert "^/fleet/status$" in _bridge_allow("tcp", "udp")
