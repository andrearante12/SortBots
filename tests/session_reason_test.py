"""webui/session.py failure_reason: why a failed run failed, in the launcher's own words, for
the hub's robot card (no log open there). No ROS."""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "webui"))

import session as sm  # noqa: E402

# worker2's first boot (2026-12-08): its console started real_map_fresh with no D435 attached.
NO_CAMERA = (
    "$ /home/orin1/SortBots/scripts/run_robot.sh --robot-id robot_2 --slam-role all --nav "
    "--odometry cuvslam --keep-console\n"
    "ERROR: no RealSense D435 (8086:0b07) on USB — check the cable, and that\n"
    "       the container was started by scripts/jetson.sh (USB passthrough).\n"
)


def test_wrapped_error_is_joined(tmp_path):
    log = tmp_path / "console.log"
    log.write_text(NO_CAMERA)
    assert sm.failure_reason(log) == (
        "no RealSense D435 (8086:0b07) on USB — check the cable, and that "
        "the container was started by scripts/jetson.sh (USB passthrough).")


def test_first_error_wins_and_stops_at_unindented_line(tmp_path):
    log = tmp_path / "console.log"
    log.write_text("starting\nERROR: first thing\n[run_robot] next step\nERROR: second thing\n")
    assert sm.failure_reason(log) == "first thing"


def test_no_error_line_or_no_log(tmp_path):
    log = tmp_path / "console.log"
    log.write_text("it just stopped\n")
    assert sm.failure_reason(log) is None
    assert sm.failure_reason(tmp_path / "missing.log") is None


def test_long_reason_is_capped(tmp_path):
    log = tmp_path / "console.log"
    log.write_text("ERROR: " + "x" * 1000 + "\n")
    assert len(sm.failure_reason(log)) == sm.REASON_MAX_CHARS
