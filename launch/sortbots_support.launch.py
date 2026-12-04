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
  * nodes/fleet_radio.py (the mesh heartbeat) with fleet_radio:=true or fleet_tasks:=true,
    nodes/fleet_tasks.py (the auction) with fleet_tasks:=true, as on the worker without Nav2.
The dashboard console is NOT started here: scripts/jetson.sh console owns it, and runs this
through the Scenarios tab (real_support_drive, real_support_comms).
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _real_spawn(robot_id: str):
    with open(os.path.join(REPO_ROOT, "configs", "robots.yaml")) as f:
        for r in yaml.safe_load(f)["robots"]:
            if r["id"] == robot_id:
                return (r.get("spawn") or {}).get("real") or [0.0, 0.0, 0.0]
    raise ValueError(f"robot_id:={robot_id!r} is not in configs/robots.yaml")


def _static(name, parent, child, xyz=(0.0, 0.0, 0.0)):
    x, y, z = xyz
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, output="screen",
                arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                           "--frame-id", parent, "--child-frame-id", child],
                parameters=[{"use_sim_time": False}])


def _setup(context):
    rid = context.launch_configurations["robot_id"]
    fleet_tasks = context.launch_configurations.get("fleet_tasks", "false").lower() == "true"
    fleet_radio = fleet_tasks or context.launch_configurations.get("fleet_radio", "false").lower() == "true"
    camera = context.launch_configurations.get("camera", "false").lower() == "true"
    actions = [
        _static(f"{rid}_map_anchor", "map", f"{rid}/map", _real_spawn(rid)),
        _static(f"{rid}_map_odom", f"{rid}/map", f"{rid}/odom"),
        _static(f"{rid}_odom_wheel_odom", f"{rid}/odom", f"{rid}/wheel_odom"),
        ExecuteProcess(cmd=["python3", os.path.join(REPO_ROOT, "nodes", "base_driver.py"),
                            "--robot-id", rid, "--odom-tf"], output="screen"),
    ]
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
        OpaqueFunction(function=_setup),
    ])
