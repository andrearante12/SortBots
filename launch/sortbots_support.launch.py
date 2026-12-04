"""The support robot's camera-less stack (scripts/run_robot.sh --sensors none).

    ros2 launch ./launch/sortbots_support.launch.py robot_id:=robot_1 [fleet_radio:=true] [fleet_tasks:=true]

sortbots_bringup.launch.py is built round the D435: RealSense, RTAB-Map, the obstacle cloud,
Nav2. The support robot (configs/robots.yaml role: support, a Waveshare UGV) has no depth
camera yet, so it gets this instead:
  * nodes/base_driver.py on /<id>/cmd_vel, picking the UGV backend from robots.yaml's
    base_config, with --odom-tf: <id>/wheel_odom -> <id>/base_link
  * static map -> <id>/map (the robot's `real` spawn), <id>/map -> <id>/odom and
    <id>/odom -> <id>/wheel_odom (identity): no SLAM to correct the wheels, so the chain is
    fixed and map -> <id>/base_link is wheel odometry. That is the pose fleet_radio reports
    and fleet_tasks bids from; it drifts, which is fine for comms tests and not for tasks.
  * nodes/csi_camera.py with camera:=true: its CSI colour camera on /<id>/camera/rgb, from
    the host's `scripts/jetson.sh cam` stream (run_robot.sh --sensors color)
  * with mapping:=true (needs camera:=true; run_robot.sh --mono-map), the monocular mapping
    prototype: nodes/mono_depth.py turns the colour frames into estimated depth, and the
    worker's own RTAB-Map launch (sortbots_rtabmap_robot.launch.py) maps with it, its motion
    from the wheels and gyro (the odom TF above), never from the estimated depth. RTAB-Map then
    owns <id>/map -> <id>/odom, so the identity above is not published; nodes/map_merge.py
    puts the grid on /map for the operator view. The camera hangs off base_link at
    configs/mono_depth.yaml's mount.
  * nodes/fleet_radio.py (the mesh heartbeat) with fleet_radio:=true or fleet_tasks:=true,
    nodes/fleet_tasks.py (the auction) with fleet_tasks:=true, as on the worker without Nav2.
The dashboard console is NOT started here: scripts/jetson.sh console owns it, and runs this
through the Scenarios tab (real_support_drive, real_support_comms).
"""
import importlib.util
import math
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _real_spawn(robot_id: str):
    with open(os.path.join(REPO_ROOT, "configs", "robots.yaml")) as f:
        for r in yaml.safe_load(f)["robots"]:
            if r["id"] == robot_id:
                return (r.get("spawn") or {}).get("real") or [0.0, 0.0, 0.0]
    raise ValueError(f"robot_id:={robot_id!r} is not in configs/robots.yaml")


def _static(name, parent, child, xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    x, y, z = xyz
    roll, pitch, yaw = rpy
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, output="screen",
                arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                           "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw),
                           "--frame-id", parent, "--child-frame-id", child],
                parameters=[{"use_sim_time": False}])


# The grid from estimated depth, layered over the worker's GRID_ARGS (later flags win in
# RTAB-Map's CLI parsing, as sortbots_rtabmap_robot.launch.py's REAL_GRID_ARGS rely on):
#   Grid/RangeMax 3.0       mono_depth.py clips there too; the estimate is worst far out
#   Grid/MaxObstacleHeight  1.0: the UGV's camera is ~15 cm up; above a metre is noise and ceiling
#   Reg/Force3DoF true      a ground robot: no roll/pitch/z from a bad loop-closure registration
#   RGBD/*Update 0.05       a node every 5 cm / 0.05 rad, the real worker's tuning
MONO_GRID_ARGS = (
    " --Grid/RangeMax 3.0"
    " --Grid/MaxObstacleHeight 1.0"
    " --Reg/Force3DoF true"
    " --RGBD/LinearUpdate 0.05"
    " --RGBD/AngularUpdate 0.05"
)


def _worker_grid_args() -> str:
    """sortbots_rtabmap_robot.launch.py's GRID_ARGS, read from the file so the two robots'
    grids stay tuned alike."""
    spec = importlib.util.spec_from_file_location(
        "sortbots_rtabmap_robot", os.path.join(REPO_ROOT, "launch", "sortbots_rtabmap_robot.launch.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.GRID_ARGS


def _mount():
    with open(os.path.join(REPO_ROOT, "configs", "mono_depth.yaml")) as f:
        return yaml.safe_load(f)["mount"]


def _setup(context):
    rid = context.launch_configurations["robot_id"]
    fleet_tasks = context.launch_configurations.get("fleet_tasks", "false").lower() == "true"
    fleet_radio = fleet_tasks or context.launch_configurations.get("fleet_radio", "false").lower() == "true"
    camera = context.launch_configurations.get("camera", "false").lower() == "true"
    mapping = context.launch_configurations.get("mapping", "false").lower() == "true"
    if mapping and not camera:
        raise ValueError("mapping:=true needs camera:=true: the grid comes from the camera")
    spawn = _real_spawn(rid)
    actions = [
        _static(f"{rid}_map_anchor", "map", f"{rid}/map", spawn),
        _static(f"{rid}_odom_wheel_odom", f"{rid}/odom", f"{rid}/wheel_odom"),
        ExecuteProcess(cmd=["python3", os.path.join(REPO_ROOT, "nodes", "base_driver.py"),
                            "--robot-id", rid, "--odom-tf"], output="screen"),
    ]
    if not mapping:
        # No SLAM to correct the wheels: the pose is wheel odometry, fixed into the map.
        actions.append(_static(f"{rid}_map_odom", f"{rid}/map", f"{rid}/odom"))
    if camera:
        # The camera on the robot (configs/mono_depth.yaml mount), then the optical frame
        # (x right, y down, z forward) that csi_camera.py stamps its images in.
        m = _mount()
        actions += [
            _static(f"{rid}_camera_mount", f"{rid}/base_link", f"{rid}/camera_link",
                    (m["x"], m["y"], m["z"]), (0.0, math.radians(float(m["pitch_deg"])), 0.0)),
            _static(f"{rid}_camera_optical", f"{rid}/camera_link", f"{rid}/camera_optical_frame",
                    rpy=(-math.pi / 2, 0.0, -math.pi / 2)),
        ]
    if mapping:
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "mono_depth.py"), "--robot-id", rid],
            output="screen"))
        db = os.path.expanduser(f"~/.ros/sortbots_{rid}.db")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(REPO_ROOT, "launch", "sortbots_rtabmap_robot.launch.py")),
            launch_arguments={
                "robot_id": rid, "use_sim_time": "false", "rviz": "false",
                "localization": "false", "database_path": db, "delete_db_on_start": "true",
                # The pose is the wheels' (TF <id>/odom -> base_link), not rgbd_odometry's.
                "camera_odometry": "false", "wheel_odometry": "false",
                "depth_filter": "false", "wait_imu_to_init": "false", "slam_role": "all",
                "rtabmap_args": _worker_grid_args() + MONO_GRID_ARGS,
            }.items()))
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "map_merge.py"), "--robot-ids", rid,
                 f"--keep-in={spawn[0]},{spawn[1]}", "--ros-args", "-p", "use_sim_time:=false"],
            output="screen"))
    if camera:
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "csi_camera.py"), "--robot-id", rid],
            output="screen"))
    if fleet_radio:
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "fleet_radio.py"), "--robot-id", rid],
            output="screen"))
    if fleet_tasks:
        actions.append(ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "fleet_tasks.py"),
                 "--robot-id", rid, "--platform", "real"],
            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_id", default_value="robot_1"),
        DeclareLaunchArgument("fleet_radio", default_value="false",
                              description="the mesh heartbeat (nodes/fleet_radio.py)"),
        DeclareLaunchArgument("fleet_tasks", default_value="false",
                              description="the task auction (nodes/fleet_tasks.py); brings fleet_radio"),
        DeclareLaunchArgument("camera", default_value="false",
                              description="its CSI colour camera (nodes/csi_camera.py)"),
        DeclareLaunchArgument("mapping", default_value="false",
                              description="map from estimated depth (nodes/mono_depth.py + RTAB-Map); needs camera"),
        OpaqueFunction(function=_setup),
    ])
