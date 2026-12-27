"""Brings up the SortBots web dashboard stack: rosbridge + web_video_server
+ the dashboard's own static file server (`webui/serve.py`).

Doesn't start Nav2, RTAB-Map, `nodes/task_manager.py`, or Isaac — those run
separately (see docs/setup.md and the other launch files in this dir). This
file only owns the three processes the browser talks to directly.

Run from a shell with system ROS 2 Jazzy sourced (NOT the Isaac venv or
conda), AND with conda's bin dirs off the front of PATH — verified live:
if `which python3` resolves into `miniconda3/...` instead of `/usr/bin`,
`rosbridge_websocket`'s `#!/usr/bin/env python3` shebang grabs conda's
Python (e.g. 3.13) instead of the system 3.12 that ROS 2 Jazzy's compiled
`_rclpy_pybind11` extension is built for, and it crashes on launch with
`ModuleNotFoundError: No module named 'rclpy._rclpy_pybind11'`. `conda
deactivate` alone does NOT fix this if conda's init hook unconditionally
prepends its bin dirs to PATH in `.bashrc` — check `which python3` first:

    source /opt/ros/jazzy/setup.bash
    which python3   # must print /usr/bin/python3, not .../miniconda3/...
    # if it doesn't:
    export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$PATH"
    ros2 launch ./launch/sortbots_webui.launch.py

Then open http://localhost:8081/. Requires (see docs/setup.md):
    sudo apt install ros-jazzy-rosbridge-suite ros-jazzy-web-video-server
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _console_robot() -> dict | None:
    """This real console's robots.yaml entry: the same lookup as webui/session.py
    console_robot (SORTBOTS_ROBOT_ID, else SORTBOTS_HOST in `hosts:`), kept dependency-free.
    None off the robot, or for a host no entry names (the worker, as before)."""
    if os.environ.get("SORTBOTS_PLATFORM") != "real":
        return None
    try:
        import yaml
        with open(os.path.join(REPO_ROOT, "configs", "robots.yaml")) as f:
            robots = (yaml.safe_load(f) or {}).get("robots") or []
    except (OSError, ImportError, ValueError):
        return None
    real = [r for r in robots if isinstance(r, dict) and "real" in (r.get("spawn") or {})]
    want, host = os.environ.get("SORTBOTS_ROBOT_ID"), os.environ.get("SORTBOTS_HOST")
    return next((r for r in real if want and r.get("id") == want), None) \
        or next((r for r in real if host and host in (r.get("hosts") or [])), None)


def _video_settings() -> tuple[bool, str]:
    """(serve video, the topic web_video_watchdog probes). A support robot with no camera
    (no robots.yaml `camera:`) gets none: its watchdog probed a topic nobody published, failed
    every probe and SIGKILLed web_video_server every ~25 s, and the killed Fast DDS participants
    piled up until new ROS processes on the robot discovered nothing (2026-12-04). Otherwise the
    watchdog probes this console's own robot's camera, not always robot_0's."""
    robot = _console_robot()
    if robot is None:
        return True, "/robot_0/camera/rgb"
    if robot.get("role") == "support" and not robot.get("camera"):
        return False, ""
    return True, f"/{robot['id']}/camera/rgb"


def generate_launch_description():
    dashboard_port = LaunchConfiguration("dashboard_port")
    serve = LaunchConfiguration("serve")
    # No camera = no camera tiles to serve, and a camera watchdog that can only ever fail.
    serve_video, probe_topic = _video_settings()
    video = "true" if serve_video else "false"

    return LaunchDescription([
        DeclareLaunchArgument(
            "dashboard_port",
            default_value="8081",
            description="Port for webui/serve.py (the dashboard's own HTTP server).",
        ),
        DeclareLaunchArgument(
            "serve",
            default_value="true",
            description=(
                "Start webui/serve.py here. scripts/run_console.sh passes false and "
                "runs it itself, from a shell with NO ROS 2 sourced: in console mode "
                "serve.py launches scripts/run_demo.sh, which refuses to run when "
                "AMENT_PREFIX_PATH is set. Anything started by this launch file "
                "inherits the sourced environment, hence the split."
            ),
        ),

        Node(
            package="rosbridge_server",
            executable="rosbridge_websocket",
            name="rosbridge_websocket",
            output="screen",
            # Respawned: nodes/rosbridge_watchdog.py kills it when it stops forwarding.
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                "port": 9090,
                # RTAB-Map's cloud_map (3D reconstruction panel) easily exceeds
                # rosbridge's 1MB default: ~900KB raw -> ~1.2MB once base64'd for
                # JSON, and it only grows as the robot explores. Past that default,
                # rosbridge silently fragments the message (op: "fragment") instead
                # of sending it whole; the vendored webui/vendor/roslib.min.js has
                # no fragment-reassembly support, so the browser just never
                # receives a usable message — no error, the panel simply never
                # updates. Room for a much bigger map before hitting this again.
                "max_message_size": 20_000_000,
            }],
        ),
        Node(
            condition=IfCondition(video),
            package="web_video_server",
            executable="web_video_server",
            name="web_video_server",
            output="screen",
            # use_sim_time stays False here even though every other node in the
            # demo runs on sim time: with use_sim_time=true this node repeatedly
            # livelocked (~90% CPU spin, accepts TCP connections but never
            # handles the request or sends a byte, SIGINT ignored — needs
            # SIGKILL) within minutes of serving MJPEG streams. It only
            # re-encodes frames as they arrive, so wall-clock time is fine.
            # (It later livelocked without sim time too — see the watchdog
            # below and the snapshot-polling rationale in webui/app.js.)
            parameters=[{"port": 8080, "use_sim_time": False}],
        ),
        # Kills and relaunches web_video_server whenever it livelocks (a
        # recurring jazzy bug under long-lived MJPEG streams — see the script's
        # header). The dashboard now polls /snapshot instead of streaming,
        # which avoids the main trigger, but the watchdog stays as a backstop
        # for anything else (rviz plugins, curl, old tabs) opening streams.
        ExecuteProcess(
            condition=IfCondition(video),
            cmd=["bash", os.path.join(REPO_ROOT, "nodes", "web_video_watchdog.sh")]
                + ([probe_topic] if probe_topic else []),
            output="screen",
        ),
        # Restarts rosbridge when it is up but forwards nothing while the robot pipeline runs
        # (seen twice on the Jetson, 2026-11-16: the page waited on robots that were publishing).
        ExecuteProcess(
            cmd=["python3", os.path.join(REPO_ROOT, "nodes", "rosbridge_watchdog.py")],
            output="screen",
        ),
        ExecuteProcess(
            condition=IfCondition(serve),
            cmd=[
                "python3",
                os.path.join(REPO_ROOT, "webui", "serve.py"),
                "--port", dashboard_port,
            ],
            output="screen",
        ),
        # Print the tailnet URL (+ QR) to open the dashboard from a phone. All
        # three servers above bind 0.0.0.0, so any tailnet device can reach
        # them — see scripts/webui_url.py and docs/running.md.
        ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(REPO_ROOT, "scripts", "webui_url.py"),
                "--port", dashboard_port,
            ],
            output="screen",
        ),
    ])
