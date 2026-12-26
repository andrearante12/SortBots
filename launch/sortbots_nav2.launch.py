"""Nav2 navigation stack for the SortBots warehouse demo.

No map_server / amcl: RTAB-Map (`sortbots_rtabmap_robot.launch.py`, run
first) owns SLAM and publishes the `map` topic + map->odom TF. This launch
file brings up only the planning/control/behavior layer, namespaced to
match RTAB-Map's topics.

Multi-robot: `configs/nav2_params.yaml` hardcodes a few TF frame ids and one
absolute topic to `robot_0` (see the file's own header). At launch time this
file rewrites `configs/nav2_params.yaml` for the ACTUAL `robot_id` before
handing it to any Nav2 node — see `_rewrite_robot_0()` below for why that's
plain string substitution rather than nav2_common's RewrittenYaml (the usual
tool for this): RewrittenYaml matches by leaf KEY name across the whole
file, but `global_frame` appears 4 times here wanting 3 DIFFERENT outcomes
(one per-robot rewrite, three left as the shared `map` frame) — a key-name
match would stomp all four identically.

Run after RTAB-Map is already publishing (see docs/isaac_sim_phase4.md@6501799),
from a shell with system ROS 2 Jazzy sourced (NOT the Isaac venv):

    source /opt/ros/jazzy/setup.bash
    ros2 launch ./launch/sortbots_nav2.launch.py robot_id:=robot_0

Requires (installed by the docs/setup.md ROS 2 step):
    sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \\
        ros-jazzy-depth-image-proc
"""
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode

# Order is activation order. collision_monitor MUST be listed (and listed
# last, downstream of velocity_smoother): it is the final hop of the velocity
# chain, cmd_vel_smoothed -> cmd_vel, and an unmanaged nav2 lifecycle node
# stays in the UNCONFIGURED state forever — publishing nothing. Omitting it
# does not fail loudly; it silently severs Nav2 from the robot, because
# controller_server/velocity_smoother keep running and the only log line is
# collision_monitor's own "Waiting on external lifecycle transitions to
# activate" at startup. Diagnosed live 2026-08-09 on explore_fleet: both
# robots sent frontier goals, MPPI logged "Passing new path to controller" at
# 4 Hz for the whole run, and every goal still died in the explorer's stuck
# watchdog at <0.15 m in 15 s. What made it look like a frontier-selection
# bug instead of a plumbing one: behavior_server publishes cmd_vel DIRECTLY,
# unremapped, so recovery spins reached Isaac normally — the robots visibly
# rotated on the spot and never drove anywhere.
LIFECYCLE_NODES = [
    "controller_server",
    "planner_server",
    "smoother_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
    "collision_monitor",
]


def managed_nodes(smoother: bool) -> list:
    """LIFECYCLE_NODES for this run, in order. Without smoother_server when it isn't
    started: lifecycle_manager aborts the whole bringup at the first node it can't reach."""
    return [n for n in LIFECYCLE_NODES if smoother or n != "smoother_server"]


def _substitute_robot_0(node, robot_id: str):
    if isinstance(node, dict):
        return {k: _substitute_robot_0(v, robot_id) for k, v in node.items()}
    if isinstance(node, list):
        return [_substitute_robot_0(v, robot_id) for v in node]
    if isinstance(node, str) and "robot_0" in node:
        return node.replace("robot_0", robot_id)
    return node


def _deep_merge(base, over):
    """`over` merged into `base`, dicts recursively, anything else replaced."""
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            out[k] = _deep_merge(base.get(k), v) if k in base else v
        return out
    return over


def _rewrite_robot_0(params_path: str, robot_id: str, overlay_path: str = "") -> str:
    """Return a copy of `params_path` with every "robot_0" substring in a
    string VALUE replaced by `robot_id`. A value-level substring replace,
    not a key-name substitution — see the module docstring for why: it only
    ever touches the handful of values that actually hardcode robot_0
    (`robot_0/base_link`, `robot_0/odom`, `/robot_0/camera/depth/points`),
    and structurally cannot touch `global_frame: map` or `map_topic: /map`
    since "robot_0" isn't a substring of "map" — no matter how the
    surrounding yaml keys are nested, renamed, or reordered. `/map` is the
    merged world-anchored grid (nodes/map_merge.py) and is deliberately the
    SAME topic for every robot, so this is correct, not an oversight.

    Always writes a fresh temp file, even for robot_id == "robot_0" (a
    no-op replace) — one code path, no special-casing the default robot.
    """
    with open(params_path) as f:
        data = yaml.safe_load(f)
    # A platform's overrides (configs/nav2_real.yaml) over the shared file, before the
    # robot_0 rewrite, so the overlay's own robot_0 values are rewritten too.
    if overlay_path:
        with open(overlay_path) as f:
            data = _deep_merge(data, yaml.safe_load(f) or {})
    data = _substitute_robot_0(data, robot_id)
    out = tempfile.NamedTemporaryFile(
        mode="w", suffix=".yaml", prefix=f"nav2_params_{robot_id}_", delete=False
    )
    yaml.dump(data, out)
    out.close()
    return out.name


def _make_nav2_group(context, use_sim_time, params_file, overlay_file):
    robot_id = LaunchConfiguration("robot_id").perform(context)
    # On the real robot (sortbots_bringup.launch.py): "nice -n 10", so Nav2 waits behind the
    # wheel driver, rosbridge and odometry. At load 11 on the Orin's 6 cores (2026-11-19) the
    # drive pad lagged until it did. And no depth_to_cloud: only the sim publishes its input.
    prefix = LaunchConfiguration("node_prefix").perform(context) or None
    depth_to_cloud = LaunchConfiguration("depth_to_cloud").perform(context).lower() in ("true", "1")
    smoother = LaunchConfiguration("smoother").perform(context).lower() in ("true", "1")
    # nodes/speed_planner.py sits between the controller and velocity_smoother
    # (started by sortbots_bringup.launch.py). Only the topic name changes here:
    # off, the controller publishes cmd_vel_nav itself, as it always has.
    speed_plan = LaunchConfiguration("speed_plan").perform(context).lower() in ("true", "1")
    rewritten_params = _rewrite_robot_0(params_file.perform(context), robot_id,
                                        overlay_file.perform(context))
    # The launch's use_sim_time, over nav2_params.yaml's `use_sim_time: true` (written for
    # Isaac's /clock). Every server gets it, not just lifecycle_manager: on the real robot
    # there is no /clock publisher, and with the file's true each server's clock sat at 0
    # forever. The controller loop runs on a wall rate so it still drove, but the progress
    # checker's 20 s allowance never elapsed, so a robot pinned by collision_monitor never
    # failed into the recoveries (clear, spin, wait, back up): stalled indefinitely
    # beside a chair, 2026-11-21. A dict param applies to every node in the process (/**),
    # so the costmaps inside controller_server and planner_server get it too.
    sim_time = {"use_sim_time": use_sim_time.perform(context).lower() in ("true", "1")}
    params = [rewritten_params, sim_time]

    # Reactive-replanning BT (see the file's header for what it changes vs
    # the stock tree). Injected as a parameter override rather than written
    # into nav2_params.yaml so no machine-specific absolute path lands in
    # configs. The path contains no "robot_0" substring for _rewrite_robot_0
    # to mangle, and the XML's relative topic/service names resolve under
    # each robot's namespace — one file serves all robots.
    bt_xml = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "configs", "bt", "navigate_to_pose_reactive.xml",
    )

    return [GroupAction([
            PushRosNamespace(robot_id),
            *([
            # Isaac publishes raw depth Image; Nav2 needs PointCloud2.
            # depth_static (movers stripped by dynamic_obstacle_filter) feeds
            # the static obstacle source; dynamic_obstacles is a separate cloud.
            ComposableNodeContainer(
                name="depth_to_cloud_container",
                namespace="",
                package="rclcpp_components",
                executable="component_container",
                composable_node_descriptions=[
                    ComposableNode(
                        package="depth_image_proc",
                        plugin="depth_image_proc::PointCloudXyzNode",
                        name="depth_static_to_cloud",
                        remappings=[
                            ("image_rect", "camera/depth_static"),
                            ("camera_info", "camera/camera_info"),
                            ("points", "camera/depth_static/points"),
                        ],
                        parameters=[{"use_sim_time": use_sim_time}],
                    ),
                ],
                output="screen",
            ),
            ] if depth_to_cloud else []),

            Node(
                prefix=prefix,
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=params,
                # Raw output goes to velocity_smoother first, not the robot
                # (through nodes/speed_planner.py with speed_plan:=true).
                remappings=[("cmd_vel", "cmd_vel_ctrl" if speed_plan else "cmd_vel_nav")],
            ),
            Node(
                prefix=prefix,
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=params,
            ),
            # Nothing calls smoother_server: neither behavior tree has a SmoothPath node
            # (ours, configs/bt/navigate_to_pose_reactive.xml, and Jazzy's default
            # navigate_through_poses tree) and no node or page sends smooth_path. Up, it
            # still holds a copy of the global costmap at its publish rate and decodes
            # /tf. smoother:=false leaves it out (the real robot, 2026-12-07).
            *([Node(
                prefix=prefix,
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=params,
            )] if smoother else []),
            Node(
                prefix=prefix,
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=params,
            ),
            Node(
                prefix=prefix,
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                # Later dicts override the params file.
                parameters=[*params, {"default_nav_to_pose_bt_xml": bt_xml}],
            ),
            Node(
                prefix=prefix,
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=params,
            ),
            Node(
                prefix=prefix,
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=params,
                # Smoother -> collision_monitor -> robot cmd_vel.
                remappings=[
                    ("cmd_vel", "cmd_vel_nav"),
                    ("cmd_vel_smoothed", "cmd_vel_smoothed"),
                ],
            ),
            Node(
                prefix=prefix,
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                parameters=params,
            ),
            Node(
                prefix=prefix,
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": managed_nodes(smoother),
                }],
            ),
        ])]


def generate_launch_description():
    default_params = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "configs",
        "nav2_params.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_id",
            default_value="robot_0",
            description=(
                "Which spawned robot to navigate. Controls both ROS topic "
                "namespacing AND the per-robot frame ids rewritten into "
                "nav2_params.yaml at launch time — see module docstring."
            ),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use /clock sim time. Must match sortbots_rtabmap_robot.launch.py.",
        ),
        DeclareLaunchArgument(
            "speed_plan",
            default_value="false",
            description=(
                "The controller publishes cmd_vel_ctrl instead of cmd_vel_nav, for "
                "nodes/speed_planner.py to cap and pass on. Set by sortbots_bringup.launch.py, "
                "which starts that node; true without it leaves the robot with no commands."
            ),
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Full path to the Nav2 params file (rewritten per-robot before use).",
        ),
        DeclareLaunchArgument(
            "node_prefix",
            default_value="",
            description="Command prefix for every Nav2 node, e.g. 'nice -n 10' on the real robot.",
        ),
        DeclareLaunchArgument(
            "depth_to_cloud",
            default_value="true",
            description="The sim's depth_static -> PointCloud2 container; false on the real robot.",
        ),
        DeclareLaunchArgument(
            "smoother",
            default_value="true",
            description="Start smoother_server. Nothing uses it; false on the real robot to save its CPU.",
        ),
        DeclareLaunchArgument(
            "overlay_file",
            default_value="",
            description="Optional YAML merged over params_file first (configs/nav2_real.yaml on the real robot).",
        ),
        OpaqueFunction(
            function=_make_nav2_group,
            args=[LaunchConfiguration("use_sim_time"), LaunchConfiguration("params_file"),
                  LaunchConfiguration("overlay_file")],
        ),
    ])
