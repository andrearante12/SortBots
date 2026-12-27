"""launch/sortbots_nav2.launch.py's pure helpers and the real robot's Nav2 overlay, without
ROS: the helpers are pulled out of the file by name (as tests/realsense_launch_test.py does),
so `launch` need not import."""
import ast
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parent.parent
LAUNCH = REPO / "launch" / "sortbots_nav2.launch.py"
WANT = ("LIFECYCLE_NODES", "managed_nodes", "_deep_merge", "_substitute_robot_0")


def _helpers() -> dict:
    tree = ast.parse(LAUNCH.read_text())
    keep = [n for n in tree.body
            if (isinstance(n, ast.FunctionDef) and n.name in WANT)
            or (isinstance(n, ast.Assign) and getattr(n.targets[0], "id", None) in WANT)]
    ns: dict = {}
    exec(compile(ast.Module(body=keep, type_ignores=[]), str(LAUNCH), "exec"), ns)
    return ns


H = _helpers()


def _params(real: bool) -> dict:
    data = yaml.safe_load((REPO / "configs" / "nav2_params.yaml").read_text())
    if real:
        data = H["_deep_merge"](data, yaml.safe_load((REPO / "configs" / "nav2_real.yaml").read_text()))
    return data


def test_without_the_smoother_the_rest_are_managed_in_the_same_order():
    every = H["LIFECYCLE_NODES"]
    assert H["managed_nodes"](True) == every
    lean = H["managed_nodes"](False)
    assert "smoother_server" not in lean and lean == [n for n in every if n != "smoother_server"]
    # the velocity chain's last hop is still activated last (the file's header says why)
    assert lean[-1] == "collision_monitor" and lean[-2] == "velocity_smoother"


def test_nothing_asks_for_a_smoothed_path():
    """Why the real robot can run without smoother_server: a BT node for a server that
    isn't up throws when the tree loads, and bt_navigator then never activates."""
    bt = (REPO / "configs" / "bt" / "navigate_to_pose_reactive.xml").read_text()
    tree = bt[bt.index("<root"):]                # the header comment may name anything
    assert "SmoothPath" not in tree
    for src in [*(REPO / "nodes").glob("*.py"), *(REPO / "webui").glob("*.js"), *(REPO / "webui").glob("*.py")]:
        assert "smooth_path" not in src.read_text(errors="replace"), src


def test_the_real_overlay_names_only_nodes_the_sim_file_configures():
    """A node key the overlay gets wrong (`/**/colision_monitor`) merges in as a new block
    that no node reads: every value under it silently does nothing."""
    over = yaml.safe_load((REPO / "configs" / "nav2_real.yaml").read_text())
    assert set(over) <= set(_params(False))
    for node, block in over.items():
        assert node.startswith("/**/"), node         # a bare name no-ops under a namespace
        assert isinstance(block, dict) and block


def test_the_real_collision_sweep_is_no_coarser_in_distance_than_the_sims():
    """The real robot halves the monitor's passes per command by doubling the time step.
    That is only the same check while a step is still a shorter distance than the sim's,
    and the look-ahead, the action and the point threshold are the sim's own."""
    sim = _params(False)
    real = _params(True)
    cm = lambda p: p["/**/collision_monitor"]["ros__parameters"]["FootprintApproach"]
    top = lambda p: p["/**/velocity_smoother"]["ros__parameters"]["max_velocity"][0]
    assert cm(real)["simulation_time_step"] * top(real) <= cm(sim)["simulation_time_step"] * top(sim)
    for same in ("time_before_collision", "action_type", "min_points", "footprint_topic", "enabled"):
        assert cm(real)[same] == cm(sim)[same], same
    assert cm(real)["time_before_collision"] / cm(real)["simulation_time_step"] >= 10


def test_the_real_smoother_runs_at_the_controllers_rate_inside_the_deadman():
    real = _params(True)
    hz = real["/**/velocity_smoother"]["ros__parameters"]["smoothing_frequency"]
    assert hz == real["/**/controller_server"]["ros__parameters"]["controller_frequency"]
    # base_driver zeroes the wheels when cmd_vel stops arriving: several ticks must fit
    drive = yaml.safe_load((REPO / "configs" / "drive_base.yaml").read_text())
    assert 3.0 / hz <= drive["ros"]["watchdog_s"]
    # and Nav2's own: the smoother gives up on a controller that went quiet
    assert 1.0 / hz < real["/**/velocity_smoother"]["ros__parameters"]["velocity_timeout"]


def test_the_speed_planner_sits_between_the_controller_and_the_smoother():
    """speed_plan:=true only renames the controller's output; nodes/speed_planner.py turns
    cmd_vel_ctrl back into the cmd_vel_nav velocity_smoother reads, so the chain's last two
    hops (and the off case) are what they were."""
    src = LAUNCH.read_text()
    assert '("cmd_vel", "cmd_vel_ctrl" if speed_plan else "cmd_vel_nav")' in src
    assert src.count('("cmd_vel", "cmd_vel_nav")') == 1          # velocity_smoother's input
    assert '"speed_plan",\n            default_value="false"' in src
    node = (REPO / "nodes" / "speed_planner.py").read_text()
    assert 'default="cmd_vel_ctrl"' in node and 'default="cmd_vel_nav"' in node
    bringup = (REPO / "launch" / "sortbots_bringup.launch.py").read_text()
    assert '"speed_plan": "true" if speed_plan else "false"' in bringup
    assert 'if speed_plan and as_bool(nav2):' in bringup          # never the remap without the node
    demo = (REPO / "scripts" / "run_demo.sh").read_text()
    assert "speed_plan:=$SPEED_PLAN" in demo and "--speed-plan) SPEED_PLAN=true" in demo
    assert "speed_planner.py" in demo                             # torn down with the rest
