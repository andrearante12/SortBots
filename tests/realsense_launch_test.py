"""launch/sortbots_realsense.launch.py's pure helpers (frame rate, color exposure), without
ROS: the two functions are pulled out of the file by name, so `launch` need not import."""
import ast
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parent.parent
LAUNCH = REPO / "launch" / "sortbots_realsense.launch.py"


def _helpers():
    tree = ast.parse(LAUNCH.read_text())
    fns = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ("profile_with_fps", "color_params")]
    ns: dict = {}
    exec(compile(ast.Module(body=fns, type_ignores=[]), str(LAUNCH), "exec"), ns)
    return ns["profile_with_fps"], ns["color_params"]


profile_with_fps, color_params = _helpers()


def test_camera_fps_swaps_only_the_rate():
    assert profile_with_fps("848,480,15", "") == "848,480,15"
    assert profile_with_fps("848,480,15", "30") == "848,480,30"
    with pytest.raises(ValueError):
        profile_with_fps("848,480,15", "60")


def test_the_repo_config_fixes_a_short_exposure():
    cfg = yaml.safe_load((REPO / "configs" / "sensors" / "d435_real.yaml").read_text())
    p = color_params(cfg["color"])
    assert p["rgb_camera.enable_auto_exposure"] is False
    assert p["rgb_camera.auto_exposure_priority"] is False
    assert 0 < p["rgb_camera.exposure"] <= 300          # 100 us units: at most 30 ms
    assert isinstance(p["rgb_camera.gain"], int)


def test_auto_exposure_sends_no_fixed_values_and_no_block_sends_nothing():
    assert color_params({"auto_exposure": True, "exposure": 100, "gain": 64}) == {
        "rgb_camera.enable_auto_exposure": True}
    assert color_params(None) == {}
