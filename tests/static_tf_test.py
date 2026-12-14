"""nodes/static_tf.py: the --tf spec and its quaternion (tf2's setRPY convention). No ROS."""
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
import static_tf  # noqa: E402


def test_parse_and_reject():
    assert static_tf.parse_tf("map robot_1/map 1 2 0 0 0 0.5") == ("map", "robot_1/map", [1, 2, 0, 0, 0, 0.5])
    for bad in ("map robot_1/map 1 2 0", "a b 1 2 3 4 5 nan", "a b x 0 0 0 0 0"):
        with pytest.raises(ValueError):
            static_tf.parse_tf(bad)


def test_quaternions():
    assert static_tf.quaternion(0, 0, 0) == pytest.approx((0, 0, 0, 1))
    assert static_tf.quaternion(0, 0, math.pi / 2) == pytest.approx((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
    # camera_link -> optical frame (roll -90, yaw -90): ROS's standard (-0.5, 0.5, -0.5, 0.5)
    assert static_tf.quaternion(-math.pi / 2, 0, -math.pi / 2) == pytest.approx((-0.5, 0.5, -0.5, 0.5))
