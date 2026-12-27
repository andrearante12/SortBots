"""Unified ROS-2-side bringup for the SortBots warehouse demo.

Brings up everything the browser dashboard needs, in one launch, by
including the three existing launch files plus the task-dispatch node:

  1. RTAB-Map SLAM        (sortbots_rtabmap_robot.launch.py) — map + TF
  2. Nav2 planning/control (sortbots_nav2.launch.py)         — navigate_to_pose
  3. Web dashboard stack  (sortbots_webui.launch.py)         — rosbridge +
                                                               web_video_server +
                                                               serve.py
  4. nodes/task_manager.py — the pickup->dropoff dispatch FSM
  5. nodes/fleet_tasks.py  — the fleet task auction feeding it (per robot),
                             plus one gateway taking /fleet/task_request

This does NOT start Isaac Sim (`scripts/spawn_warehouse.py`) — that runs in
its own Python venv and must stay a separate process. Launch the sim first
(or use `scripts/run_demo.sh`, which starts the sim and then this file).

Run from a shell with system ROS 2 Jazzy sourced (NOT the Isaac venv or
conda), AND with conda's bin dirs off the front of PATH — same env-hygiene
rule as sortbots_webui.launch.py: if `which python3` resolves into
`miniconda3/...` instead of `/usr/bin`, rosbridge_websocket's
`#!/usr/bin/env python3` shebang grabs conda's Python and crashes with
`ModuleNotFoundError: No module named 'rclpy._rclpy_pybind11'`.

    source /opt/ros/jazzy/setup.bash
    which python3   # must print /usr/bin/python3, not .../miniconda3/...
    ros2 launch ./launch/sortbots_bringup.launch.py

Then open http://localhost:8081/ (or the tailnet URL it prints). Toggle
pieces off for partial bringups, e.g. SLAM + webui only:

    ros2 launch ./launch/sortbots_bringup.launch.py nav2:=false task_manager:=false

Startup ordering is tolerant by design: Nav2's lifecycle manager autostarts
and retries until RTAB-Map's map + TF are up, and task_manager only touches
the navigate_to_pose action once a task is dispatched — so no explicit
sequencing between the includes is needed.

Multi-robot: pass `robot_ids:=robot_0,robot_1` (comma-separated) to bring up
a full independent RTAB-Map + Nav2 + task_manager stack per robot — TF is
already multi-robot-safe (see scripts/_ros2_graphs.py's frame-prefixing) and
configs/nav2_params.yaml is rewritten per-robot at launch time (see
sortbots_nav2.launch.py). The dashboard (webui) stays singular regardless of
robot count. `localization`/`database_path` apply to the robot named by
`robot_id` (default robot_0); other robots in `robot_ids` get their own map
path (~/.ros/sortbots_<rid>.db) and, by default, map from empty. With
`shared_map:=true` (what run_demo.sh passes for a multi-robot run on a saved
map) every robot opens its own copy of that map instead, localizes on it, and
in resume mode then extends it — see nodes/map_handoff.py.

Each robot's RTAB-Map owns its own SLAM at `<rid>/map`, unrelated to any
other robot's. This file anchors every robot into a shared `map` frame with a
static `map -> <rid>/map` transform published from that robot's known spawn
pose (configs/robots.yaml, keyed by the `scene` arg — must match
scripts/spawn_warehouse.py --scene), then runs nodes/map_merge.py once to
fuse all the anchored grids into one world-anchored `/map`. That fused `/map`
is what Nav2's global_frame and every explorer plan against by default — see
nodes/map_merge.py's docstring for the full picture.

Real robot: `platform:=real` (what scripts/run_robot.sh passes, inside
docker/jetson's container) adds the RealSense driver per robot
(sortbots_realsense.launch.py, which publishes the sim's camera topic names),
switches RTAB-Map to visual odometry with no IMU wait, and anchors each robot
with its `real` spawn entry in configs/robots.yaml. Everything else is the
same graph. run_robot.sh starts Nav2, the explorer and task_manager only
with --nav (CPU on the Orin), and never magnet_pick: the real arm's pick is
nodes/arm_driver.py's.
"""
import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(LAUNCH_DIR)


def _include(filename):
    return PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, filename))


def _spawn_pose(scene: str, robot_id: str) -> tuple[float, float, float]:
    """(x, y, z) for `robot_id` in `scene`, from configs/robots.yaml — the
    same roster scripts/spawn_warehouse.py reads to place the robot in Isaac.
    Read directly (not imported) since this launch file has no Python
    dependency on scripts/.
    """
    import yaml

    with open(os.path.join(REPO_ROOT, "configs", "robots.yaml")) as f:
        roster = yaml.safe_load(f)
    for r in roster["robots"]:
        if r["id"] == robot_id:
            return tuple(r["spawn"][scene])
    raise KeyError(f"{robot_id!r} not in configs/robots.yaml")


def _make_per_robot_actions(
    context,
    use_sim_time,
    rviz,
    nav2,
    task_manager,
    scripted_pick,
    localization,
    database_path,
    delete_db_on_start,
    explore,
    explore_autostart,
    robot_id_cfg,
    robot_ids_cfg,
    scene_cfg,
    platform_cfg,
    slam_role_cfg,
    shared_map_cfg,
    robot_stagger_cfg,
    perception_cfg,
    dynamic_seg_cfg,
    seg_policy_cfg,
    recon_source_cfg,
):
    primary_robot_id = robot_id_cfg.perform(context)
    perception = perception_cfg.perform(context)
    if perception not in ("camera", "oracle"):
        raise ValueError(f"perception:={perception!r} — expected camera or oracle")
    dynamic_seg = dynamic_seg_cfg.perform(context)
    if dynamic_seg not in ("off", "model", "oracle", "query"):
        raise ValueError(f"dynamic_seg:={dynamic_seg!r} — expected off, model, oracle or query")
    seg_policy = seg_policy_cfg.perform(context)
    if seg_policy not in ("open", "strict"):
        raise ValueError(f"seg_policy:={seg_policy!r} — expected open or strict")
    recon_source = recon_source_cfg.perform(context)
    if recon_source not in ("cloud_map", "octomap"):
        raise ValueError(f"recon_source:={recon_source!r} — expected cloud_map or octomap")
    # Real only (the sim's head TF comes from Isaac): live = arm_driver publishes the camera mount
    # from the head's angles, so the head can turn while mapping (2026-11-20).
    head_tf = context.launch_configurations.get("head_tf", "live")
    if head_tf not in ("static", "live"):
        raise ValueError(f"head_tf:={head_tf!r} — expected static or live")
    fleet_radio = context.launch_configurations.get("fleet_radio", "false")
    share_tracks = context.launch_configurations.get("share_tracks", "true")
    # Real only: what tracks the camera (sortbots_rtabmap_robot.launch.py's odometry).
    odometry = context.launch_configurations.get("odometry", "rtabmap")
    if odometry not in ("rtabmap", "cuvslam"):
        raise ValueError(f"odometry:={odometry!r} — expected rtabmap or cuvslam")
    raw = robot_ids_cfg.perform(context).strip()
    robot_ids = [r.strip() for r in raw.split(",") if r.strip()] if raw else [primary_robot_id]
    platform = platform_cfg.perform(context)
    if platform not in ("sim", "real"):
        raise ValueError(f"platform:={platform!r} — expected sim or real")
    # lean (real only): a mapping run's CPU goes to SLAM. The Orin ran at 448% of 600% with every
    # core near 78% and the GPU idle (2026-12-08, 60 s profile), and a starved stack costs SLAM
    # frames: the late obstacle cloud stopped the base and Nav2 restarted its own servers mid-
    # explore. Kept at full quality: the camera, odometry, RTAB-Map, base_driver (the wheel
    # guess) and arm_driver (the head's live TF), plus Nav2, obstacle_cloud and the explorer
    # when nav is on. Dropped: what only draws on the page (depth colours, keypoints, obstacle
    # boxes, the 3D cloud) and the task stack (run_robot.sh --lean passes task_manager:=false).
    lean = platform == "real" and context.launch_configurations.get("lean", "false").lower() in ("true", "1")
    # The mover filter in front of RTAB-Map (see the per-robot block): every sim, and a real
    # robot only with the segmenter masking movers.
    depth_filter_on = platform != "real" or dynamic_seg in ("model", "oracle")
    if dynamic_seg == "oracle" and platform == "real":
        raise ValueError("dynamic_seg:=oracle is the simulator's ground truth; "
                         "use model on platform:=real")
    # A real robot has no warehouse scene; its anchor is the `real` spawn
    # entry. Forced rather than trusted so a forgotten scene:= can't anchor
    # hardware at a sim spawn pose (the fused /map would be offset by it).
    scene = "real" if platform == "real" else scene_cfg.perform(context)
    slam_role = slam_role_cfg.perform(context)
    if slam_role not in ("all", "robot"):
        # "workstation" is its own launch (sortbots_slam_workstation.launch.py):
        # it has no camera, no obstacles and no fleet radio to start.
        raise ValueError(f"slam_role:={slam_role!r} — expected all or robot")
    if slam_role == "robot" and platform != "real":
        raise ValueError("slam_role:=robot is for platform:=real (sim has no Jetson budget)")
    as_bool = lambda cfg: cfg.perform(context).lower() in ("true", "1")
    # Shared map: every robot opens its OWN copy of one saved map (run_demo.sh
    # makes the copies) instead of only the primary. See nodes/map_handoff.py for
    # the frame argument; in short, all their <rid>/map frames are then the
    # primary's, each robot starts read-only, and map_handoff switches an extend
    # session to mapping once that robot has localized.
    shared = as_bool(shared_map_cfg) and len(robot_ids) > 1
    localize_only = as_bool(localization)
    primary_spawn = _spawn_pose(scene, primary_robot_id)
    stagger_s = float(robot_stagger_cfg.perform(context))

    actions = []
    for idx, rid in enumerate(robot_ids):
        first = len(actions)
        # Anchors this robot's SLAM into the shared world frame: RTAB-Map
        # publishes its OWN map at <rid>/map (sortbots_rtabmap_robot.launch.py
        # sets map_frame_id), starting from wherever its odom happened to
        # init — which is this robot's known spawn pose. nodes/map_merge.py
        # looks this transform up to resample every robot's grid into one
        # `/map`; get it wrong and two robots' grids fuse at the wrong offset.
        spawn = _spawn_pose(scene, rid)
        # Shared map: the map was built in the primary's frame, so EVERY robot's
        # <rid>/map sits at the primary's spawn. Anchoring each at its own spawn
        # would draw the same shelves twice, offset by the spawns' difference.
        x, y, z = primary_spawn if shared else spawn
        actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"{rid}_map_anchor",
            output="screen",
            arguments=[
                "--x", str(x), "--y", str(y), "--z", str(z),
                "--frame-id", "map", "--child-frame-id", f"{rid}/map",
            ],
            parameters=[{"use_sim_time": use_sim_time}],
        ))

        # Real hardware: the D435 driver, publishing under the sim's topic
        # names so nothing below needs to know which platform this is.
        if platform == "real":
            actions.append(IncludeLaunchDescription(
                _include("sortbots_realsense.launch.py"),
                launch_arguments={"robot_id": rid, "head_tf": head_tf,
                                  "camera_fps": context.launch_configurations.get("camera_fps", "")}.items(),
            ))

        # On the real robot the dashboard extras and the obstacle tracker run at nice 10 (as
        # RTAB-Map does): at load 11 on the Orin with Nav2 up (2026-11-19) they starved the wheel
        # driver and rosbridge, and the drive pad lagged.
        low = ["nice", "-n", "10"] if platform == "real" else []

        # Dashboard camera tiles: a colourised depth view (any platform, it
        # only needs camera/depth) and, on real hardware, RTAB-Map's tracked
        # keypoints as JSON for the canvas overlay (sim never runs
        # rgbd_odometry, so there is no odom_info to reduce). Page-only: not in a lean run.
        if not lean: actions.append(ExecuteProcess(
            cmd=low + [
                "python3",
                os.path.join(REPO_ROOT, "nodes", "depth_colorizer.py"),
                "--robot-id", rid,
            ],
            output="screen",
        ))
        # Both platforms: RTAB-Map's keypoints on real hardware, an ORB stand-in
        # on camera/rgb in sim (no odom_info there). On demand either way.
        if not lean: actions.append(ExecuteProcess(
            cmd=low + [
                "python3",
                os.path.join(REPO_ROOT, "nodes", "feature_overlay.py"),
                "--robot-id", rid,
            ] + ([] if platform == "real" else ["--sim"]),
            output="screen",
        ))

        # Obstacles in front of the robot, from geometry rather than frame
        # differencing: clusters in base_link plus a `moving` flag from odom
        # tracks (docs/architecture.md). Every platform — it reads raw
        # camera/depth, so it doesn't depend on the depth filter below, and the
        # sensors view draws its boxes over the head camera. On the real robot only the page
        # and the mover filter read it (Nav2's obstacles are obstacle_cloud's, nav2_real.yaml),
        # so a lean run, whose filter is off without dynamic_seg, skips it.
        if not (lean and not depth_filter_on): actions.append(ExecuteProcess(
            cmd=low + [
                "python3",
                os.path.join(REPO_ROOT, "nodes", "obstacle_detector.py"),
                "--robot-id", rid,
            ] + (["--overlay", os.path.join(REPO_ROOT, "configs", "obstacle_detector_real.yaml")]
                 if platform == "real" else [])
            # ...and with no mover filter reading the tracks, only the page's boxes do: 2 Hz, not
            # the filter's 5 (2026-12-14): at 5 Hz it was ~23% of an Orin core (the 2026-12-04 bags).
            + (["--rate-hz", "2.0"] if platform == "real" and not depth_filter_on else []),
            output="screen",
        ))
        # The magnet plates in front of the robot, in the map frame (/<id>/packages):
        # what the pick controller aims at in `perception:=camera`. Sim only for now:
        # the real arm has no magnet yet (hardware/magnet_effector's URDF link is still
        # to do) and the Orin Nano's CPU budget is spoken for. Idle cost in the sim is
        # one HSV threshold per frame at 10 Hz.
        if platform != "real":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "package_detector.py"),
                    "--robot-id", rid, "--platform", platform,
                ],
                output="screen",
            ))
        # The omni base on /<id>/cmd_vel, the same Twist the sim's base takes, so the
        # drive pad (and later Nav2) drive both platforms. Real only: Isaac drives the sim's
        # wheels itself. It opens the wheel board only while commands arrive, so the Robot
        # view's drive bridge can still have it the rest of the time (nodes/base_driver.py).
        # With Nav2 on, the base is driving itself, so its wheel odometry becomes
        # rgbd_odometry's motion guess (the TF <id>/wheel_odom -> base_link; see
        # base_driver.py and sortbots_rtabmap_robot.launch.py's wheel_odometry). Without it
        # the pose was visual odometry alone, 0.3-0.9 s late (Nav2 overshot its turns) and
        # lost whenever the head looked at bare floor (Jetson 2026-11-29).
        wheel_odom = platform == "real" and as_bool(nav2)
        if platform == "real":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "base_driver.py"),
                    "--robot-id", rid,
                ] + (["--odom-tf"] if wheel_odom else []),
                output="screen",
            ))
        # The arm's board: the pan/tilt head on /<id>/head_cmd (the camera tile's sliders),
        # the arm next. One process owns that board (nodes/arm_driver.py). Real only: Isaac
        # moves the sim's head itself.
        if platform == "real":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "arm_driver.py"),
                    "--robot-id", rid, "--head-tf", head_tf,
                ],
                output="screen",
            ))
        # Live obstacles from raw depth, at camera rate, in base_link: what is
        # in front of the robot NOW, independent of odometry and SLAM (and of
        # where SLAM runs). Real robot only for now — sim's Nav2 reads the
        # dynamic_obstacle_filter's clouds below.
        # Nav2's costmaps and collision monitor are its only readers, so a lean run without
        # nav skips it.
        if platform == "real" and not (lean and not as_bool(nav2)):
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "obstacle_cloud.py"),
                    "--robot-id", rid,
                    # 12 cm, not 5: a 1 deg camera-pitch error lifts the floor ~5 cm at 3 m,
                    # and ~6k floor points a frame (1.5-4.4 m out) were marked as obstacles
                    # (2026-11-19). Matches configs/nav2_real.yaml's min_obstacle_height.
                    "--min-height-m", "0.12",
                ] + (["--live-mount"] if head_tf == "live" else []),   # the mount moves with the head
                output="screen",
            ))

        # Before RTAB-Map: strip movers from depth so SLAM never sees them.
        # Skipped on the real robot unless dynamic_seg is on: one robot means
        # no peer to paint into the map, Nav2 (the other consumer) is off, and
        # on the Orin Nano the filter was ~1 core plus a 1.6 MB republish per
        # frame (measured 2026-10-02) — SLAM reads raw camera/depth instead.
        # People and carts are the reason to pay that on hardware: with
        # dynamic_seg the filter is what keeps them out of the map.
        # query: the segmenter only answers the place's surface queries, masks no movers, so no
        # filter on hardware for it (2026-12-07)
        depth_filter = depth_filter_on
        if depth_filter:
            filter_cmd = [
                "python3",
                os.path.join(REPO_ROOT, "nodes", "dynamic_obstacle_filter.py"),
                "--robot-id", rid,
            ]
            if dynamic_seg in ("model", "oracle"):
                filter_cmd += ["--dynamic-seg", "--map-conflict", "--seg-policy", seg_policy]
            actions.append(ExecuteProcess(cmd=filter_cmd, output="screen"))
        # Open-vocab detector + SAM over the motion/conflict prompts →
        # camera/dynamic_seg, which the filter above unions into its mask.
        if dynamic_seg != "off":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "dynamic_segment.py"),
                    "--robot-id", rid, "--platform", platform,
                    "--mode", "model" if dynamic_seg == "query" else dynamic_seg,
                ] + (["--query-only"] if dynamic_seg == "query" else []),
                output="screen",
            ))

        rtabmap_args = {"robot_id": rid, "use_sim_time": use_sim_time, "rviz": rviz,
                        "depth_filter": "true" if depth_filter else "false",
                        "recon_source": recon_source}
        if platform == "real":
            # Camera-only hardware: no odom publisher and no IMU yet, so
            # RTAB-Map supplies odom itself and must not wait on /imu.
            rtabmap_args["camera_odometry"] = "true"
            rtabmap_args["wait_imu_to_init"] = "false"
            rtabmap_args["slam_role"] = slam_role
            rtabmap_args["wheel_odometry"] = "true" if wheel_odom else "false"
            rtabmap_args["odometry"] = odometry
        # Map-lifecycle overrides (localization / an explicit --map path /
        # delete_db_on_start) are a single-robot concept today — see module
        # docstring; every OTHER robot in a multi-robot robot_ids list falls
        # through to sortbots_rtabmap_robot.launch.py's own per-robot default
        # for THOSE.
        #
        # database_path is different and must be set EXPLICITLY for every
        # robot, never omitted: IncludeLaunchDescription does not isolate a
        # launch-configuration name the PARENT already declared, and this
        # file's own top-level `database_path` argument (for the primary
        # robot) already occupies that name in the shared launch context by
        # the time a secondary robot's Include runs — so
        # sortbots_rtabmap_robot.launch.py's `DeclareLaunchArgument` sees it
        # as already-set and silently reuses the PRIMARY robot's resolved
        # path instead of recomputing its own default. Verified live: with
        # this omitted, robot_1's rtabmap opened robot_0's sqlite database
        # ("Deleted database ...sortbots_robot_0.db"), collided with robot_0
        # actually writing it, and crashed FATAL ("attempt to write a
        # readonly database") — which then meant robot_1 never published its
        # map -> odom TF, so its whole tree was disconnected from `map`.
        #
        # localization and delete_db_on_start leak the same way, so they are now
        # set explicitly for every robot too. Before 2026-10-21 they weren't: a
        # resume run's delete_db_on_start=false reached robot_1, which then
        # resumed whatever ~/.ros/sortbots_robot_1.db earlier runs had left
        # (a stale 2.2 GB map, fused over the real one as ghost shelving).
        if shared:
            # Read-only until localized; map_handoff flips an extend run to mapping.
            rtabmap_args["localization"] = "true"
            rtabmap_args["delete_db_on_start"] = "false"
        elif rid == primary_robot_id:
            rtabmap_args["localization"] = localization
            rtabmap_args["delete_db_on_start"] = delete_db_on_start
        else:
            # Not sharing the map: a secondary robot always maps from empty.
            rtabmap_args["localization"] = "false"
            rtabmap_args["delete_db_on_start"] = "true"
        rtabmap_args["database_path"] = (database_path if rid == primary_robot_id
                                         else ["~/.ros/sortbots_", rid, ".db"])
        # Set for every robot, for the same leak reason. On a shared map it is the
        # robot's spawn in the PRIMARY's frame, which is the map's frame.
        rtabmap_args["initial_pose"] = (
            f"{spawn[0] - primary_spawn[0]:.3f} {spawn[1] - primary_spawn[1]:.3f} 0 0 0 0" if shared else "")
        actions.append(IncludeLaunchDescription(
            _include("sortbots_rtabmap_robot.launch.py"),
            launch_arguments=rtabmap_args.items(),
        ))

        if shared:
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "map_handoff.py"),
                    "--robot-id", rid,
                    "--then", "localize" if localize_only else "mapping",
                    *(["--explore"] if as_bool(explore) and as_bool(explore_autostart) else []),
                ],
                output="screen",
            ))

        # Speed planning against predicted movers (nodes/speed_planner.py): the
        # controller's cmd_vel goes through it on the way to velocity_smoother.
        # Off unless asked for: not yet run live (2026-12-25).
        speed_plan = LaunchConfiguration("speed_plan").perform(context).lower() in ("true", "1")
        if speed_plan and as_bool(nav2):
            actions.append(ExecuteProcess(
                cmd=low + [
                    "python3", os.path.join(REPO_ROOT, "nodes", "speed_planner.py"),
                    "--robot-id", rid,
                    "--ros-args", "-p", ["use_sim_time:=", use_sim_time],
                ],
                output="screen",
            ))
        nav2_args = {"robot_id": rid, "use_sim_time": use_sim_time,
                     "speed_plan": "true" if speed_plan else "false"}
        if platform == "real":
            # Slow, CPU-light, on the real obstacle cloud: configs/nav2_real.yaml says why.
            nav2_args["overlay_file"] = os.path.join(REPO_ROOT, "configs", "nav2_real.yaml")
            nav2_args["node_prefix"] = "nice -n 10"
            nav2_args["depth_to_cloud"] = "false"
            # No smoother_server: nothing calls it (sortbots_nav2.launch.py says where that
            # was checked), and idle it still cost the Orin a costmap copy and a /tf decode.
            nav2_args["smoother"] = "false"
        actions.append(IncludeLaunchDescription(
            _include("sortbots_nav2.launch.py"),
            launch_arguments=nav2_args.items(),
            condition=IfCondition(nav2),
        ))

        # fleet_tasks:="" follows task_manager: the sim, and the real robot under
        # run_robot.sh --nav. Without --nav the real robot runs no task_manager,
        # which also kept it out of the auction: alive on the gateway's board,
        # never bidding (2026-11-14). run_robot.sh --fleet-tasks starts it anyway.
        fleet_flag = context.launch_configurations.get("fleet_tasks", "")
        fleet_cond = IfCondition(fleet_flag) if fleet_flag else IfCondition(task_manager)

        # Mesh status broadcaster (self-reported pose — peers must not TF-eavesdrop). Its readers
        # (fleet_tasks' liveness, explorer keepouts, the depth filter's peer mask) are all about
        # OTHER robots, so a lone real robot skips it: ~15% of an Orin core, mostly its Python TF
        # listener (2026-11-20). fleet_radio:=true (run_robot.sh --fleet) when it has peers, and
        # an explicit fleet_tasks:=true brings it too: the gateway's board counts a robot alive
        # by its /fleet/status heartbeat, so an auction bidder without one would read as dead.
        if platform != "real" or fleet_radio == "true" or fleet_flag == "true":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "fleet_radio.py"),
                    "--robot-id", rid,
                ],
                output="screen",
            ))

        # Moving-obstacle tracks to and from peers (issue #62): what lets a
        # robot slow for a worker round a corner it can't see past. Sim only:
        # real robots have no map alignment between them yet, and a shared
        # track in the wrong place is worse than none. With it off, the
        # costmap's shared_scan source (configs/nav2_params.yaml) simply never
        # gets a message. Needs fleet_radio above for the peer poses.
        # use_sim_time is REQUIRED: a track's stamp is the depth frame's (sim
        # time) and the node ages it against its own clock. On the wall clock
        # every track read 1.8e9 s old and expired on arrival, so nothing was
        # ever shared (first live run, 2026-12-06).
        if platform != "real" and share_tracks == "true":
            actions.append(ExecuteProcess(
                cmd=low + [
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "track_share.py"),
                    "--robot-id", rid,
                    "--ros-args", "-p", ["use_sim_time:=", use_sim_time],
                ],
                output="screen",
            ))

        actions.append(ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(REPO_ROOT, "nodes", "task_manager.py"),
                # the platform picks the waypoint set AND the package task's shape (the real
                # pick's marker + Unload, or the sim's magnet_pick): never left to the env alone
                "--robot-id", rid, "--platform", platform,
            ],
            output="screen",
            condition=IfCondition(task_manager),
        ))

        # The zone survey: task_manager's look round a pick or drop zone, head tilted down,
        # before the real pick's own base moves go to work there (nodes/zone_survey.py). Real
        # only for now: it hands the head back by asking arm_driver for nav mode, and the sim
        # has no arm_driver, so its head would stay down. task_manager skips the survey when
        # this isn't running. Idle it is one 5 Hz head_state subscription.
        if platform == "real":
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "zone_survey.py"),
                    "--robot-id", rid,
                ],
                output="screen",
                condition=IfCondition(task_manager),
            ))

        # Fleet auction (commsim's allocator): wins tasks for this robot and
        # hands them to task_manager as `fleet-<id>`. Every robot bids: tasks
        # are nav-only, so any robot can finish any of them. --platform picks
        # the same waypoint set task_manager resolves against, so a bid prices
        # the pose the robot will actually drive to.
        actions.append(ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(REPO_ROOT, "nodes", "fleet_tasks.py"),
                "--robot-id", rid, "--platform", platform,
                # The quorum is the whole fleet: every robot here plus the
                # gateway. A real robot's launch holds only itself, so it
                # reads its bundle instead (SORTBOTS_FLEET_BUNDLE).
                *([] if platform == "real" else ["--fleet-nodes", str(len(robot_ids) + 1)]),
            ],
            output="screen",
            condition=fleet_cond,
        ))

        # The other half of a PACKAGE task (task_manager.py): it publishes pick_request
        # and waits on pick_result while the magnet pick controller finds the plate,
        # docks, reaches, picks and places. Nothing is asked of it by a plain
        # pickup/dropoff or goto task, which are still nav-only. Primary robot only:
        # spawn_warehouse.py only applies arm commands to robot_0, so starting it for a
        # secondary robot would publish into a void. (The launch argument is still
        # called `scripted_pick`: it predates the magnet effector and nothing else
        # passes it; scripted_pick.py itself is now only the --play iteration tool.)
        if rid == primary_robot_id:
            actions.append(ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(REPO_ROOT, "nodes", "magnet_pick.py"),
                    "--robot-id", rid, "--perception", perception,
                ],
                output="screen",
                condition=IfCondition(scripted_pick),
            ))

        # Every robot in robot_ids explores, not just the primary — with
        # /map fused across robots (nodes/map_merge.py) and fleet mesh
        # intent/status (nodes/fleet_radio.py + explorer /fleet/intent),
        # this is what makes a multi-robot run collaborative.
        # use_sim_time is REQUIRED, not cosmetic: every timeout in
        # configs/explorer.yaml (goal_timeout_s, stuck_window_s, blacklist
        # TTLs) is really a distance budget, and the robot covers those metres
        # in SIM time. On the wall clock they are worth ~45% of their configured
        # value — see nodes/explorer.py's _now() for the live failure that caused.
        explorer_cmd = lambda autostart: [
            "python3", os.path.join(REPO_ROOT, "nodes", "explorer.py"), "--robot-id", rid,
            *(["--autostart"] if autostart else []),
            # Wall-clock budgets for the real base's speed (configs/explorer_real.yaml).
            *(["--overlay", os.path.join(REPO_ROOT, "configs", "explorer_real.yaml")] if platform == "real" else []),
            "--ros-args", "-p", ["use_sim_time:=", use_sim_time],
        ]
        if shared:
            # Never autostart on a shared map: map_handoff sends explore_cmd=start
            # once this robot is localized (and mapping), because an unlocalized
            # robot exploring is exactly what draws a second, offset map.
            explorers = [ExecuteProcess(cmd=explorer_cmd(False), output="screen")]
        else:
            explorers = [
                ExecuteProcess(cmd=explorer_cmd(True), output="screen",
                               condition=IfCondition(explore_autostart)),
                ExecuteProcess(cmd=explorer_cmd(False), output="screen",
                               condition=UnlessCondition(explore_autostart)),
            ]
        actions.append(GroupAction(condition=IfCondition(explore), actions=explorers))

        # Each robot's stack starts robot_stagger_s after the previous one's.
        # All at once, six robots meant ~140 processes importing, discovering
        # each other over DDS and walking Nav2's lifecycle together: load
        # average 178 on 32 threads (2026-10-24), and Nav2 lifecycle managers
        # timed out on bt_navigator/controller_server and aborted: 1 robot's
        # Nav2 in one run, 2 in the next. Staggered by 8 s: 0, then 1. It
        # softens the spike but doesn't make six full stacks fit a 32-thread
        # laptop. Four come up either way.
        if idx and stagger_s > 0:
            mine = actions[first:]
            del actions[first:]
            actions.append(TimerAction(period=idx * stagger_s, actions=mine))

    # Fleet gateway: takes /fleet/task_request, announces, keeps
    # /fleet/task_board. Once per bringup, like the operator's laptop it stands
    # in for. Sim only: a real robot's bringup is one of several on the mesh,
    # and each starting a gateway would put several wire-id-0 senders on
    # /fleet/tasks. The real gateway is the laptop (docs/commsim.md).
    if platform != "real":
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "fleet_tasks.py"), "--gateway",
                 "--platform", platform, "--fleet-nodes", str(len(robot_ids) + 1)],
            output="screen",
            condition=IfCondition(task_manager),
        ))

    # Fuses every robot's own /<rid>/map into the world-anchored /map (see
    # that node's docstring). Once per bringup, not per robot — it needs the
    # full roster to fuse anything.
    actions.append(ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(REPO_ROOT, "nodes", "map_merge.py"),
            "--robot-ids", ",".join(robot_ids),
            # Every spawn stays inside /map even before its robot maps
            # anything — see spawn_margin_m in configs/map_merge.yaml. One
            # `--keep-in=` token: as a separate argument, a negative first x
            # ("-7.15,...") parses as an option and map_merge exits at
            # startup, leaving every costmap without a map (2026-10-25).
            "--keep-in=" + ";".join(
                f"{x},{y}" for x, y, _ in (_spawn_pose(scene, rid) for rid in robot_ids)),
            # An unchanged /map less often on the Orin (configs/map_merge_real.yaml).
            *(["--overlay", os.path.join(REPO_ROOT, "configs", "map_merge_real.yaml")]
              if platform == "real" else []),
            # Required, not cosmetic: this node rebroadcasts a TF edge onto
            # /tf (see its own _tick()), so its clock must agree with the
            # rest of the sim-time-stamped tree — see nodes/map_merge.py's
            # main() for what broke without this.
            "--ros-args", "-p", ["use_sim_time:=", use_sim_time],
        ],
        output="screen",
    ))
    # Same anchors, 3D: fuse /<rid>/recon_cloud -> /fleet/recon_cloud for the
    # dashboard (collaborative fusion, not collaborative SLAM). Page-only: not in a lean run
    # (splats and the drop model read the saved RTAB-Map db, not this).
    if not lean: actions.append(ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(REPO_ROOT, "nodes", "recon_cloud_merge.py"),
            "--robot-ids", ",".join(robot_ids),
            # octomap relays also publish each robot's empty space, which lets
            # one robot's look clear another robot's ghost (recon_fuse).
            *(["--clear-with-free"] if recon_source == "octomap" else []),
            "--ros-args", "-p", ["use_sim_time:=", use_sim_time],
        ],
        output="screen",
    ))
    return actions


def generate_launch_description():
    robot_id = LaunchConfiguration("robot_id")
    robot_ids = LaunchConfiguration("robot_ids")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    nav2 = LaunchConfiguration("nav2")
    webui = LaunchConfiguration("webui")
    task_manager = LaunchConfiguration("task_manager")
    scripted_pick = LaunchConfiguration("scripted_pick")
    dashboard_port = LaunchConfiguration("dashboard_port")
    localization = LaunchConfiguration("localization")
    database_path = LaunchConfiguration("database_path")
    delete_db_on_start = LaunchConfiguration("delete_db_on_start")
    explore = LaunchConfiguration("explore")
    explore_autostart = LaunchConfiguration("explore_autostart")
    scene = LaunchConfiguration("scene")
    platform = LaunchConfiguration("platform")
    slam_role = LaunchConfiguration("slam_role")
    shared_map = LaunchConfiguration("shared_map")
    robot_stagger_s = LaunchConfiguration("robot_stagger_s")
    perception = LaunchConfiguration("perception")
    dynamic_seg = LaunchConfiguration("dynamic_seg")
    seg_policy = LaunchConfiguration("seg_policy")
    recon_source = LaunchConfiguration("recon_source")

    return LaunchDescription([
        DeclareLaunchArgument(
            "share_tracks",
            default_value="true",
            description=(
                "Sim: start nodes/track_share.py per robot (moving-obstacle tracks shared "
                "over /fleet/tracks). false is the control arm of the sharing tests."
            ),
        ),
        DeclareLaunchArgument(
            "fleet_radio",
            default_value="false",
            description=(
                "Real robot: start nodes/fleet_radio.py (the mesh status heartbeat other robots "
                "read). Off for a lone robot; true when it has peers. The sim always runs it."
            ),
        ),
        DeclareLaunchArgument(
            "head_tf",
            default_value="live",
            description=(
                "Real robot: live (nodes/arm_driver.py publishes base_link -> camera_link "
                "from the head's angles, so the head can turn while mapping) or static (the "
                "fixed mount in configs/sensors/d435_real.yaml; a head turned in nav pauses "
                "mapping)."
            ),
        ),
        DeclareLaunchArgument(
            "recon_source",
            default_value="cloud_map",
            description=(
                "3D reconstruction source: cloud_map (grows forever, the default "
                "until octomap clearing is verified live) or octomap (clears space "
                "seen through, and fuses robots with each other's free space). "
                "See nodes/recon_cloud_relay.py and nodes/recon_fuse.py."
            ),
        ),
        DeclareLaunchArgument(
            "dynamic_seg",
            default_value="off",
            description=(
                "Keep people and other movers out of the map with segment masks "
                "(nodes/dynamic_segment.py): `off`, `query` (only the place's table queries), `model` (open-vocab detector + "
                "SAM over the depth filter's motion and map-conflict prompts), or "
                "`oracle` (the simulator's instance segmentation of its actors; sim "
                "only, separates the depth-filter half from the model). Anything but "
                "off also runs the depth filter on platform:=real."
            ),
        ),
        DeclareLaunchArgument(
            "seg_policy",
            default_value="open",
            description=(
                "dynamic_seg only. open: a frame with no fresh mask goes to SLAM "
                "unmasked (as without dynamic_seg). strict: depth_static waits for "
                "each frame's own mask, so fewer frames reach SLAM but none "
                "unmasked; use it when recording a map to keep."
            ),
        ),
        DeclareLaunchArgument(
            "perception",
            default_value="camera",
            description=(
                "What the magnet pick controller aims at: `camera` (the head "
                "camera's plate detections, nodes/package_detector.py) or `oracle` "
                "(the simulator's ground truth for the requested package; sim only, "
                "a diagnostic that separates perception failures from dock or arm "
                "ones)."
            ),
        ),
        DeclareLaunchArgument(
            "robot_stagger_s",
            default_value="8.0",
            description=(
                "Seconds between one robot's stack starting and the next's (wall "
                "clock). Staggering keeps a large fleet's startup from timing out "
                "Nav2's lifecycle managers; 0 starts every robot at once."
            ),
        ),
        DeclareLaunchArgument(
            "shared_map",
            default_value="false",
            description=(
                "Every robot in robot_ids opens its own copy of the saved map "
                "(run_demo.sh makes them: ~/.ros/sortbots_<rid>.db), localizes on "
                "it, and with localization:=false then extends it. Without this "
                "only the primary uses the map and the others map from empty. "
                "Ignored for a single robot. See nodes/map_handoff.py."
            ),
        ),
        DeclareLaunchArgument(
            "platform",
            default_value="sim",
            description=(
                "sim (Isaac publishes sensors + odom) or real (RealSense "
                "driver + RTAB-Map visual odometry; scene forced to 'real'). "
                "See the module docstring."
            ),
        ),
        DeclareLaunchArgument(
            "robot_id",
            default_value="robot_0",
            description=(
                "The 'primary' robot: which map/localization/explore settings "
                "below apply to. Also the sole robot brought up if robot_ids "
                "is left empty."
            ),
        ),
        DeclareLaunchArgument(
            "robot_ids",
            default_value="",
            description=(
                "Comma-separated robot ids to bring up, e.g. 'robot_0,robot_1'. "
                "Empty (default) means just [robot_id] — the original "
                "single-robot behavior, unchanged."
            ),
        ),
        DeclareLaunchArgument(
            "scene",
            default_value="nvidia",
            description=(
                "Which warehouse scene each robot spawned in — must match "
                "scripts/spawn_warehouse.py --scene. Selects the spawn pose "
                "(configs/robots.yaml) used to anchor each robot's SLAM frame "
                "into the shared `map` frame; wrong value here misaligns the "
                "fused /map (nodes/map_merge.py) even though each robot's own "
                "SLAM still works fine."
            ),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use /clock sim time. Must be true against spawn_warehouse.py.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Open RTAB-Map's rviz. Default false — the web dashboard replaces it.",
        ),
        DeclareLaunchArgument(
            "nav2",
            default_value="true",
            description="Start the Nav2 stack (sortbots_nav2.launch.py).",
        ),
        DeclareLaunchArgument(
            "speed_plan",
            default_value="false",
            description=(
                "Run nodes/speed_planner.py between Nav2's controller and velocity_smoother: "
                "it caps the commanded speed for where tracked movers are predicted to be "
                "(yield, slow, or go first). Needs nav2 and the obstacle detector."
            ),
        ),
        DeclareLaunchArgument(
            "webui",
            default_value="true",
            description="Start the dashboard stack (rosbridge + web_video_server + serve.py).",
        ),
        DeclareLaunchArgument(
            "task_manager",
            default_value="true",
            description=(
                "Start nodes/task_manager.py, the pickup->dropoff dispatch FSM, "
                "and the fleet auction that feeds it (nodes/fleet_tasks.py: one "
                "per robot plus the gateway)."
            ),
        ),
        DeclareLaunchArgument(
            "fleet_tasks",
            default_value="",
            description=(
                "Start each robot's nodes/fleet_tasks.py (the auction) on its "
                "own: true/false. Empty = follow task_manager."
            ),
        ),
        DeclareLaunchArgument(
            "scripted_pick",
            default_value="true",
            description=(
                "Start nodes/magnet_pick.py, which answers task_manager's "
                "pick_request for a package task: find the magnet plate, dock, "
                "reach, pick, place. Primary robot only. (The name predates the "
                "magnet effector; nodes/scripted_pick.py is no longer launched.)"
            ),
        ),
        DeclareLaunchArgument(
            "dashboard_port",
            default_value="8081",
            description="Port for the dashboard's HTTP server (webui/serve.py).",
        ),
        DeclareLaunchArgument(
            "localization",
            default_value="false",
            description=(
                "Localize against the saved map instead of building one. "
                "Nav2 is unaffected — it reads the same `map` topic either way."
            ),
        ),
        DeclareLaunchArgument(
            "database_path",
            # Mirrors the default in sortbots_rtabmap_robot.launch.py; kept in
            # both because IncludeLaunchDescription passes a concrete value and
            # can't defer to the includee's own default.
            default_value=["~/.ros/sortbots_", robot_id, ".db"],
            description="Where the map is saved to / loaded from.",
        ),
        DeclareLaunchArgument(
            "delete_db_on_start",
            default_value="true",
            description=(
                "Start mapping from an empty database. Set false (with "
                "localization:=false) to RESUME mapping into an existing "
                "database instead of wiping it — 'keep exploring from where "
                "a prior session left off', as opposed to localization:=true "
                "which is read-only and never grows the map. Ignored when "
                "localization:=true (never deletes what you're localizing "
                "against — see sortbots_rtabmap_robot.launch.py)."
            ),
        ),
        DeclareLaunchArgument(
            "odometry",
            default_value="rtabmap",
            description=(
                "platform:=real only — rtabmap: rgbd_odometry on the CPU. cuvslam: "
                "nodes/gpu_odometry.py, tracked on the Jetson's GPU by "
                "scripts/cuvslam_server.py on the host (scripts/jetson.sh vo start)."
            ),
        ),
        DeclareLaunchArgument(
            "lean",
            default_value="false",
            description=(
                "platform:=real only — true: the CPU goes to SLAM. Skips the page-only nodes "
                "(depth colours, keypoints, obstacle boxes, the 3D cloud merge) and "
                "obstacle_cloud when nav2 is off; run_robot.sh --lean also turns task_manager off."
            ),
        ),
        DeclareLaunchArgument(
            "camera_fps",
            default_value="",
            description=(
                "platform:=real only — the D435's frame rate for this run (6, 15 or 30); "
                "empty keeps configs/sensors/d435_real.yaml's (15)."
            ),
        ),
        DeclareLaunchArgument(
            "slam_role",
            default_value="all",
            description=(
                "all: odometry + RTAB-Map mapping here. robot (platform:=real "
                "only): odometry, live obstacles and a compressed keyframe "
                "stream; mapping runs on a workstation via "
                "launch/sortbots_slam_workstation.launch.py. See "
                "tasks/slam_offload.md@6501799."
            ),
        ),
        DeclareLaunchArgument(
            "explore",
            default_value="false",
            description=(
                "Start nodes/explorer.py — frontier-based autonomous mapping. "
                "Arbitrates with task_manager over the shared navigate_to_pose "
                "action server; see task_manager.py's module docstring."
            ),
        ),
        DeclareLaunchArgument(
            "explore_autostart",
            default_value="true",
            description=(
                "Whether the explorer starts exploring immediately on launch "
                "(true, the 'hands off' default used by run_demo.sh --explore) "
                "or waits for an explicit explore_cmd=start (false, for "
                "dashboard-driven start/stop). Ignored if explore:=false."
            ),
        ),

        # Dashboard stack (rosbridge 9090 + web_video_server 8080 + serve.py).
        # Singular regardless of robot count — see module docstring.
        IncludeLaunchDescription(
            _include("sortbots_webui.launch.py"),
            launch_arguments={"dashboard_port": dashboard_port}.items(),
            condition=IfCondition(webui),
        ),

        # Per-robot stack: RTAB-Map SLAM, Nav2, task_manager, and (primary
        # robot only) the explorer. Built by _make_per_robot_actions() via
        # OpaqueFunction because robot_ids needs to be resolved (split on
        # comma) at launch time, not at generate_launch_description() time.
        OpaqueFunction(
            function=_make_per_robot_actions,
            args=[
                use_sim_time, rviz, nav2, task_manager, scripted_pick,
                localization, database_path, delete_db_on_start,
                explore, explore_autostart, robot_id, robot_ids, scene, platform,
                slam_role,
                shared_map,
                robot_stagger_s,
                perception,
                dynamic_seg,
                seg_policy,
                recon_source,
            ],
        ),
    ])
