#!/usr/bin/env python3
"""Open the warehouse, spawn 2 XLeRobot instances, publish per-robot ROS 2.

End state (one terminal):
    source scripts/activate_isaac.sh
    python scripts/spawn_warehouse.py --duration 30

Both robots curve gently in the warehouse, each one publishing:

    /<robot>/odom              nav_msgs/Odometry
    /<robot>/camera/rgb        sensor_msgs/Image
    /<robot>/camera/depth      sensor_msgs/Image (32FC1, meters)
    /<robot>/camera/chase/rgb   sensor_msgs/Image (3rd-person chase cam; first N robots)
    /<robot>/camera/chase/depth sensor_msgs/Image (32FC1, meters; first N robots)
    /<robot>/tf                tf2_msgs/TFMessage  (full articulation tree)

plus, once for the whole sim (see _WorldRuntime):

    /sim/ground_truth          std_msgs/String JSON, 10 Hz sim: true robot + actor + package
                                                     poses, and what the magnet holds
    /sim/world                 std_msgs/String JSON, latched: the --world layout
    /sim/view/rgb              sensor_msgs/Image, the operator view's "Sim" view
                                                     (configs/sim_view.yaml); ONLY while watched

and subscribing:

    /sim/world_cmd             std_msgs/String JSON {"cmd": "reset"|"start"|"pause"}
    /sim/teleport              std_msgs/String JSON {"robot", "x", "y", "yaw"} in the map frame
                                                     (operator view's Teleport tool; see _teleport)
    /sim/view_cmd              std_msgs/String JSON {"on": bool, "eye"/"target": [x, y, z],
                                                     "follow": robot | null, "reset": true}: the
                                                     operator's Sim view heartbeat + camera moves
    /<robot>/cmd_vel           geometry_msgs/Twist  (--drive cmd_vel; holonomic x/y/yaw)
    /<robot>/arm_joint_cmd     sensor_msgs/JointState (the six arm joints by name; robot_0
                                                      only, from nodes/magnet_pick.py)
    /<robot>/pick_cmd          std_msgs/String      ("attach" = magnet on, "detach" = off;
                                                      robot_0 only, nodes/magnet_pick.py)
    /<robot>/head_cmd          sensor_msgs/JointState (head_pan_joint/head_tilt_joint
                                                      position targets, radians; robot_0 only)

The magnet is simtest/magnet.py's MagnetSim, stepped every physics step (see
_WorldRuntime.magnet_step): a package within capture range of the energized magnet
face is snapped to it and rides the arm until the magnet is turned off.

pick_cmd/head_cmd are plain rclpy subscribers, not OmniGraph — see
`_start_extra_ros_subscribers`. `<robot>` ∈ {robot_0, robot_1}. From a
separate shell with ROS 2 Jazzy
in scope (or the bundled-lib env-var recipe in docs/isaac_sim_phase3.md@6501799),
`ros2 topic list` and `ros2 topic echo /robot_0/odom` confirm liveness.

Use `--no-headless` for the GUI viewport (slow on hybrid graphics; the
Phase 3 test runs headless). `--forever` disables the watchdog timeout
and runs until the window closes or you Ctrl+C.

Exit codes: 0 OK, 1 exception, 2 timeout. Per-script result file at
``/tmp/isaac_spawn_warehouse_result.txt``.
"""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

# Sibling for shared helpers and the warehouse spawn-position table.
SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from _isaac_utils import (  # noqa: E402
    cancel_timeout,
    emit_factory,
    gpu_name,
    guard_against_ros2,
    install_timeout,
)

guard_against_ros2()

# `kill -USR1 <pid>` dumps every Python thread's stack into the sim log
# (/tmp/sortbots_demo_sim.log). The only way to see where a stalled step loop
# is stuck on a machine with ptrace_scope=1, where gdb/py-spy can't attach.
import faulthandler  # noqa: E402

faulthandler.register(signal.SIGUSR1, all_threads=True)

REPO_ROOT = SCRIPTS_DIR.parent

XLEROBOT_USD = REPO_ROOT / "assets" / "generated" / "xlerobot.usd"
WAREHOUSE_USD = REPO_ROOT / "scenes" / "warehouse_v0.usd"

# NVIDIA's fully-assetted warehouse, streamed from the Isaac asset server
# (resolved via get_assets_root_path() after SimulationApp boots). The
# `full_warehouse` variant is stocked shelves + props; `warehouse` is the
# bare shell fallback if the full variant can't be reached.
NVIDIA_WAREHOUSE_REL = "Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
NVIDIA_WAREHOUSE_FALLBACK_REL = "Isaac/Environments/Simple_Warehouse/warehouse.usd"

D435_CONFIG = REPO_ROOT / "configs" / "sensors" / "d435.json"
# Perf experiments: point at an alternate intrinsics file (e.g. a lower
# resolution with K scaled to match) without editing the canonical one.
if os.environ.get("SORTBOTS_D435_CONFIG"):
    D435_CONFIG = Path(os.environ["SORTBOTS_D435_CONFIG"])
MPU6050_CONFIG = REPO_ROOT / "configs" / "sensors" / "mpu6050.json"
ROBOTS_CONFIG = REPO_ROOT / "configs" / "robots.yaml"
RESULT_FILE = os.environ.get(
    "ISAAC_SPAWN_WAREHOUSE_RESULT", "/tmp/isaac_spawn_warehouse_result.txt"
)

# The link the magnet effector mounts on: the first arm's `Fixed_Jaw`, the link motor 5
# (wrist roll) turns (third_party/XLeRobot/simulation/Maniskill/assets/xlerobot/
# xlerobot.urdf). The magnet's TCP is simtest.magnet.TCP_OFFSET_M from its origin along
# the roll axis, not the stock jaw tip (`Fixed_Jaw_tip`, 97 mm out), which is the old
# gripper's. Isaac's URDF importer parents links as flat children of the articulation
# root (as with the head camera and IMU paths above), so this is
# `/World/<robot>/Fixed_Jaw`. NOT yet confirmed against a live session: main() dumps
# the robot's children at startup and says whether it resolved, so the first live run
# settles it. Single-robot (robot_0) scope only.
ARM_TCP_LINK = "Fixed_Jaw"

# Height of the arm's shoulder (the `Rotation` joint) above base_link, summed
# straight out of xlerobot.urdf: arm_base_joint z=+0.7600 then Rotation
# z=+0.0165. The arm is mounted on a mast, NOT at chassis height — which is the
# single most important number for placing anything the robot has to pick from.
#
# Everything reachable lives in a sphere of roughly 0.40-0.50 m around this
# point, so a pick surface wants to be somewhat BELOW it (reach forward and
# slightly down), not near the floor. A deck at 0.30 m asks the arm to reach
# half a metre straight down, which is the edge of its envelope pointing the
# wrong way.
ARM_SHOULDER_Z_ABOVE_BASE_M = 0.7765

# First arm's 6 non-fixed joints. `nodes/scripted_pick.py` commands these
# by name. DOF INDICES ARE NOT HARDCODED — Isaac's actual articulation DOF
# order does NOT follow xlerobot.urdf's declaration order (verified live:
# it interleaves arm1/arm2 by joint type — Rotation, Rotation_2, head_pan,
# Pitch, Pitch_2, head_tilt, Elbow, ... — not arm1-then-arm2-then-head as
# the raw URDF text would suggest). A prior version of this file hardcoded
# `ARM_JOINT_INDICES = [3,4,5,6,7,8]` and `HEAD_JOINT_INDICES = [15,16]`
# from the URDF's file order; [15,16] turned out to be Jaw/Jaw_2 (the
# GRIPPER), not the head, which is why head_cmd silently did nothing —
# no error, it was just moving the wrong joints. See `_dof_indices` below;
# indices are looked up from `robot.dof_names` at runtime instead.
ARM_JOINT_NAMES = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
HEAD_JOINT_NAMES = ["head_pan_joint", "head_tilt_joint"]
HEAD_JOINT_LIMITS = {"head_pan_joint": (-1.57, 1.57), "head_tilt_joint": (-0.76, 1.45)}

# From xlerobot.urdf. head_cmd has always been clipped against its limits
# below, but arm commands went straight into ArticulationAction unclamped —
# so the dashboard's arm pad was the ONLY thing enforcing them, and a UI bug
# could drive a joint past its stop with nothing reporting it. Clamp here too.
ARM_JOINT_LIMITS = {
    "Rotation": (-2.1, 2.1),
    "Pitch": (-0.1, 3.45),
    "Elbow": (-0.2, 3.14159),
    "Wrist_Pitch": (-1.8, 1.8),
    "Wrist_Roll": (-3.14159, 3.14159),
    "Jaw": (0.0, 1.7),
}


def _dof_indices(dof_names: list[str], joint_names: list[str]) -> list[int]:
    """Map joint names to their actual DOF index in this articulation.

    Isaac's URDF import order is importer-specific, not the URDF file's
    declaration order — don't hardcode indices, look them up. See the
    ARM_JOINT_NAMES comment above for how this bit us once already.
    """
    return [dof_names.index(n) for n in joint_names]


def _load_sensor_configs():
    import json

    with open(D435_CONFIG) as f:
        d435 = json.load(f)
    with open(MPU6050_CONFIG) as f:
        mpu = json.load(f)
    return d435, mpu


def _load_spawn_positions(scene: str) -> dict[str, tuple[float, float, float]]:
    """Fleet roster spawn poses for `scene`, in configs/robots.yaml order.

    configs/robots.yaml is the single source of truth for robot ids + spawn
    poses — also read by build_warehouse.py (primitive-scene authoring) and
    launch/sortbots_bringup.launch.py (static map -> <id>/map anchors, which
    must match this pose for RTAB-Map's per-robot frame to align with the
    merged /map).
    """
    import yaml

    with open(ROBOTS_CONFIG) as f:
        roster = yaml.safe_load(f)
    return {r["id"]: tuple(r["spawn"][scene]) for r in roster["robots"]}


def _roster_size() -> int:
    import yaml

    with open(ROBOTS_CONFIG) as f:
        return len(yaml.safe_load(f)["robots"])


def parse_args() -> argparse.Namespace:
    max_robots = _roster_size()
    p = argparse.ArgumentParser(
        description=(
            f"Spawn up to {max_robots} XLeRobots (configs/robots.yaml) in the "
            "warehouse and publish per-robot ROS 2 topics."
        )
    )
    p.add_argument("--headless", dest="headless", action="store_true")
    p.add_argument("--no-headless", dest="headless", action="store_false")
    p.set_defaults(headless=True)
    p.add_argument(
        "--scene",
        choices=("nvidia", "primitive"),
        default="nvidia",
        help=(
            "Which warehouse to load. `nvidia` (default) streams NVIDIA's "
            "fully-assetted Simple_Warehouse from the Isaac asset server; "
            "`primitive` uses the hand-built scenes/warehouse_v0.usd."
        ),
    )
    p.add_argument(
        "--warehouse-url",
        default=None,
        help=(
            "Override the warehouse USD path/URL outright (skips asset-server "
            "resolution). Useful for an offline Nucleus mirror."
        ),
    )
    p.add_argument(
        "--robots",
        type=int,
        default=min(2, max_robots),
        choices=tuple(range(1, max_robots + 1)),
        help=f"How many XLeRobots to spawn, in configs/robots.yaml order "
        f"(default {min(2, max_robots)}, max {max_robots}). Use 1 to save "
        "VRAM for the single-robot teleop + RTAB-Map demo.",
    )
    g = p.add_mutually_exclusive_group()
    g.add_argument(
        "--duration",
        type=float,
        default=30.0,
        help="Sim seconds to run before clean shutdown (default 30)",
    )
    g.add_argument(
        "--forever",
        action="store_true",
        help="Run until Ctrl+C or window close. Disables the watchdog timeout.",
    )
    p.add_argument(
        "--drive",
        choices=("cmd_vel", "circle", "straight", "still"),
        default="cmd_vel",
        help=(
            "Per-robot motion model. `cmd_vel` (default) waits for external "
            "ROS 2 Twist messages on /robot_<n>/cmd_vel. The other modes are "
            "for ROS-2-free smoke tests."
        ),
    )
    p.add_argument(
        "--no-sim-view",
        dest="sim_view",
        action="store_false",
        help=(
            "Don't build the operator view's Sim camera (configs/sim_view.yaml). It "
            "renders nothing until a page opens that view, so this only matters for "
            "isolating render-product problems."
        ),
    )
    p.add_argument(
        "--no-chase-cam",
        action="store_true",
        help="Shorthand for --chase-cam-robots 0.",
    )
    p.add_argument(
        "--chase-cam-robots",
        type=int,
        default=None,
        metavar="N",
        help=(
            "How many robots (first N in configs/robots.yaml order) get a "
            "3rd-person chase camera. Purely cosmetic (the dashboard's main/"
            "PiP view) but each one costs a second render product per robot "
            "on top of its own head camera — useful for isolating "
            "render-product problems, or on a GPU that's already saturated. "
            "Default: every spawned robot (matches --robots)."
        ),
    )
    p.add_argument(
        "--render-every",
        type=int,
        default=1,
        metavar="N",
        help=(
            "Render (and therefore evaluate every OnPlaybackTick OmniGraph) "
            "only on every Nth physics step; physics always steps at 60 Hz "
            "regardless. Whether it's a speedup depends on the machine — see "
            "scripts/bench_sim.sh's header: N=2 bought 0.33x -> 0.36x on a "
            "CPU-bound 16-core desktop, but 0.47x -> 0.91x on a GPU-bound "
            "RTX 4070 laptop (2026-10-06). It always halves /clock, odom, TF "
            "and cmd_vel, which ride OnPlaybackTick; at N=2 the D435's 30 Hz "
            "still gets a render every frame. A huge N (600) renders "
            "essentially never and isolates physics from rendering."
        ),
    )
    p.add_argument(
        "--lite-render",
        action="store_true",
        help=(
            "Turn off the RTX effects SLAM doesn't need (reflections, "
            "translucency, indirect diffuse, AO, sampled lighting; DLSS to "
            "performance). Direct light and shadows stay, so the head cams "
            "still look like a lit warehouse. 0.47x -> 0.73x on a GPU-bound "
            "RTX 4070 laptop (scripts/bench_sim.sh, 2026-10-06)."
        ),
    )
    p.add_argument(
        "--half-res-cams",
        action="store_true",
        help=(
            "Render every robot camera at 424x240 instead of the D435's "
            "848x480: a quarter of the pixels to render, read back and "
            "publish per camera. For larger fleets. Four idle robots on the "
            "RTX 4070 laptop (render_every 2, lite_render): 0.40x -> 0.46x "
            "real time, GPU 48%% -> 28%% (2026-10-24). It does not make six "
            "full robots fit that machine: there the CPU is the limit, and "
            "each camera got ~1 image/s wall-clock either way. Intrinsics "
            "follow from the prim's focal length and aperture, so camera_info "
            "stays consistent; SLAM gets fewer features per frame."
        ),
    )
    p.add_argument(
        "--instance-seg",
        action="store_true",
        help=(
            "Publish instance segmentation of the world's actors on each robot's "
            "head camera (<robot>/camera/instance_seg, ids -> prim paths on "
            "<robot>/camera/instance_seg_labels), for dynamic_seg:=oracle "
            "(nodes/dynamic_segment.py). An extra annotator on the existing "
            "render product, not a new one; measure with scripts/bench_sim.sh."
        ),
    )
    p.add_argument(
        "--world",
        default=None,
        metavar="NAME",
        help=(
            "A configs/worlds/NAME.yaml layout to add to the scene: static "
            "props (colliders) and scripted movers (visual only, driven on a "
            "resettable world clock — see simtest/world.py). By name only, "
            "never a path."
        ),
    )
    return p.parse_args()


args = parse_args()

# Validate --world BEFORE SimulationApp: a typo'd name or a bad layout should
# cost a second, not Isaac's 60 s startup plus an asset stream.
WORLD = None
CAMERA_ZERO = {}    # robot -> base_link -> camera_optical as measured with the head at 0
if args.world:
    sys.path.insert(0, str(REPO_ROOT))
    from simtest import world as world_lib  # noqa: E402

    try:
        WORLD = world_lib.load(args.world)
    except world_lib.WorldError as e:
        print(f"ERROR: --world {args.world}: {e}", file=sys.stderr, flush=True)
        sys.exit(1)
    if args.scene not in WORLD["scenes"]:
        print(f"ERROR: --world {args.world} is laid out for scenes {WORLD['scenes']}, "
              f"not --scene {args.scene}", file=sys.stderr, flush=True)
        sys.exit(1)

# 0 would render nothing at all (and divide the modulo by zero); negatives are
# meaningless. Clamp rather than exit — this is a perf knob, not a correctness
# one, and a typo here shouldn't cost a 60 s Isaac startup to find out.
if args.render_every < 1:
    print(f"--render-every {args.render_every} is invalid; using 1", flush=True)
    args.render_every = 1

# SimulationApp MUST be constructed before any other isaacsim / omni / pxr imports.
from isaacsim import SimulationApp  # noqa: E402

# --lite-render's preset. Each of these is a render pass per camera per frame;
# none of them changes depth, and the RGB that RTAB-Map extracts features from
# keeps its direct lighting and shadows.
LITE_RENDER_KIT_ARGS = [
    "--/rtx/reflections/enabled=false",
    "--/rtx/translucency/enabled=false",
    "--/rtx/indirectDiffuse/enabled=false",
    "--/rtx/ambientOcclusion/enabled=false",
    "--/rtx/directLighting/sampledLighting/enabled=false",
    "--/rtx-transient/dlssg/enabled=false",
    "--/rtx/post/dlss/execMode=0",
]
# SORTBOTS_KIT_ARGS: extra Kit settings, whitespace-separated, appended after
# the preset — for render-cost experiments without another flag.
simulation_app = SimulationApp(
    {"headless": args.headless, "renderer": "RayTracedLighting",
     "extra_args": (LITE_RENDER_KIT_ARGS if args.lite_render else [])
                   + os.environ.get("SORTBOTS_KIT_ARGS", "").split()}
)

# The ROS 2 bridge does NOT auto-load on pip-install Isaac Sim 5.1 — enable
# it explicitly AND tick the app several times so its OmniGraph node types
# (ROS2PublishOdometry, ROS2CameraHelper, ...) finish registering before
# the first og.Controller.edit that references them.
import omni.kit.app  # noqa: E402

_ext_manager = omni.kit.app.get_app().get_extension_manager()
_ext_manager.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
for _ in range(10):
    simulation_app.update()

emit = emit_factory(RESULT_FILE)

if not args.forever:
    # The NVIDIA warehouse streams ~hundreds of MB from the asset server on
    # the first run (cached locally afterward), so give it a much higher
    # floor than the primitive scene's local load.
    _timeout_floor = 600 if args.scene == "nvidia" else 240
    install_timeout(
        seconds=max(int(args.duration * 6), _timeout_floor),
        hint=(
            "Spawn loop took too long. Common causes: Kit fell back to llvmpipe,\n"
            "asset reference failed to resolve, or one of the ROS 2 publisher\n"
            "nodes raised silently. Inspect /tmp/isaac_spawn_warehouse_result.txt."
        ),
        close_app=simulation_app.close,
    )


def _ctrlc(signum, frame):  # noqa: ARG001
    print("\nCtrl+C — closing SimulationApp...", flush=True)
    try:
        simulation_app.close()
    finally:
        sys.exit(0)


signal.signal(signal.SIGINT, _ctrlc)


def _ensure_xlerobot_usd() -> Path:
    if XLEROBOT_USD.is_file():
        return XLEROBOT_USD
    urdf = (
        REPO_ROOT
        / "third_party"
        / "XLeRobot"
        / "simulation"
        / "Maniskill"
        / "assets"
        / "xlerobot"
        / "xlerobot.urdf"
    )
    overrides = REPO_ROOT / "configs" / "physics_overrides" / "xlerobot.json"
    cmd = [
        sys.executable,
        str(SCRIPTS_DIR / "import_urdf.py"),
        "--urdf",
        str(urdf),
        "--out",
        str(XLEROBOT_USD),
        "--physics-overrides",
        str(overrides),
        "--fix-base",
    ]
    emit(f"  XLeRobot USD missing; subprocess: {' '.join(cmd)}")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    if r.returncode != 0 or not XLEROBOT_USD.is_file():
        raise RuntimeError(
            f"import_urdf.py failed (rc={r.returncode}).\n"
            f"stdout:\n{r.stdout}\nstderr:\n{r.stderr}"
        )
    return XLEROBOT_USD


def _ensure_warehouse_usd() -> Path:
    if WAREHOUSE_USD.is_file():
        return WAREHOUSE_USD
    cmd = [
        sys.executable,
        str(SCRIPTS_DIR / "build_warehouse.py"),
        "--out",
        str(WAREHOUSE_USD),
    ]
    emit(f"  warehouse USD missing; subprocess: {' '.join(cmd)}")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
    if r.returncode != 0 or not WAREHOUSE_USD.is_file():
        raise RuntimeError(
            f"build_warehouse.py failed (rc={r.returncode}).\n"
            f"stdout:\n{r.stdout}\nstderr:\n{r.stderr}"
        )
    return WAREHOUSE_USD


def _resolve_nvidia_warehouse() -> str:
    """Resolve NVIDIA's Simple_Warehouse USD URL on the Isaac asset server.

    Must be called AFTER `SimulationApp` constructs (needs the Kit runtime).
    Prefers the stocked `full_warehouse`; falls back to the bare `warehouse`
    shell if the full variant can't be reached. Raises with an actionable
    message when the asset root itself is unreachable (no network / no local
    Nucleus) so the failure isn't a silent llvmpipe-style hang.
    """
    import omni.client
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError(
            "Isaac asset root is unreachable — get_assets_root_path() returned "
            "None. The NVIDIA warehouse streams from NVIDIA's S3/Nucleus server, "
            "so this machine needs network access (or a local Omniverse Nucleus "
            "mount). Re-run with `--scene primitive` to use the local "
            "scenes/warehouse_v0.usd instead."
        )
    for rel in (NVIDIA_WAREHOUSE_REL, NVIDIA_WAREHOUSE_FALLBACK_REL):
        url = f"{root}/{rel}"
        res, _ = omni.client.stat(url)
        if str(res) == "Result.OK":
            emit(f"  resolved NVIDIA warehouse: {url}")
            return url
        emit(f"  NVIDIA warehouse not reachable ({res}): {url}")
    raise RuntimeError(
        f"No Simple_Warehouse variant reachable under {root}. "
        "Re-run with `--scene primitive`."
    )


def _spawn_robot(world, name: str, position, xlerobot_usd: Path, d435: dict, mpu: dict):
    import numpy as np
    import omni.kit.commands
    import omni.usd
    from isaacsim.core.api.robots import Robot
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.sensors.camera import Camera
    from pxr import Gf, UsdGeom

    prim_path = f"/World/{name}"
    add_reference_to_stage(usd_path=str(xlerobot_usd), prim_path=prim_path)

    # `Robot(position=...)` doesn't translate fixed-base articulations — the
    # `root` link's USD position takes precedence. Set the prim's USD
    # translate directly. `XformCommonAPI` fails when the referenced USD has
    # a matrix transform op ("incompatible xformable"), so clear the existing
    # op order and add a fresh translate.
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    xformable = UsdGeom.Xformable(prim)
    xformable.ClearXformOpOrder()
    xformable.AddTranslateOp().Set(Gf.Vec3d(*position))

    robot = Robot(prim_path=prim_path, name=name)
    world.scene.add(robot)

    # Camera at the URDF's head optical frame, D435-spec resolution.
    cam_path = f"{prim_path}/head_camera_rgb_optical_frame/cam"
    cam = Camera(
        prim_path=cam_path,
        resolution=(d435["width"], d435["height"]),
        frequency=d435["fps"],
    )

    # D435 intrinsics on the underlying USD Camera prim — the bridge's
    # ROS2CameraInfoHelper derives K/P/R/D from these attributes.
    cam_prim = stage.GetPrimAtPath(cam_path)
    ucam = UsdGeom.Camera(cam_prim)
    ucam.CreateFocalLengthAttr(float(d435["focal_length_mm"]))
    ucam.CreateHorizontalApertureAttr(float(d435["horizontal_aperture_mm"]))
    ucam.CreateVerticalApertureAttr(float(d435["vertical_aperture_mm"]))
    ucam.CreateClippingRangeAttr(
        Gf.Vec2f(*[float(v) for v in d435["clipping_range_m"]])
    )

    # MPU 6050 IMU under base_link. `IsaacSensorCreateImuSensor` authors the
    # IsaacImuSensor schema + sets the sensor period from `sensor_period`
    # (seconds). Translation is the mount offset; rotation is identity by
    # default (overridden via mpu["mount_rotation_wxyz"] if non-identity).
    parent_path = f"{prim_path}/base_link"
    imu_path = f"{parent_path}/imu_sensor"
    sensor_period = 1.0 / float(mpu["internal_rate_hz"])
    ok, _ = omni.kit.commands.execute(
        "IsaacSensorCreateImuSensor",
        path="/imu_sensor",
        parent=parent_path,
        sensor_period=sensor_period,
        translation=Gf.Vec3d(*[float(v) for v in mpu["mount_offset_m"]]),
        orientation=Gf.Quatd(
            float(mpu["mount_rotation_wxyz"][0]),
            float(mpu["mount_rotation_wxyz"][1]),
            float(mpu["mount_rotation_wxyz"][2]),
            float(mpu["mount_rotation_wxyz"][3]),
        ),
        linear_acceleration_filter_size=int(mpu["linear_acceleration_filter_size"]),
        angular_velocity_filter_size=int(mpu["angular_velocity_filter_size"]),
        orientation_filter_size=int(mpu["orientation_filter_size"]),
    )
    if not ok:
        raise RuntimeError(f"IsaacSensorCreateImuSensor failed for {imu_path}")

    return robot, cam, cam_path, imu_path


def _base_to_prim_transform(stage, base_prim_path: str, child_prim_path: str):
    """Fixed transform of `child` expressed in `base`'s frame.

    Returns ((tx, ty, tz), (qx, qy, qz, qw)) — translation + IJKR quaternion,
    the form ROS2PublishRawTransformTree wants. Used to publish
    base_link -> camera_optical so the prefixed frame the camera images are
    stamped with actually exists in the TF tree.
    """
    from pxr import Gf, UsdGeom

    xc = UsdGeom.XformCache()
    base_w = xc.GetLocalToWorldTransform(stage.GetPrimAtPath(base_prim_path))
    child_w = xc.GetLocalToWorldTransform(stage.GetPrimAtPath(child_prim_path))
    # USD is row-vector (p_world = p_local * L2W), so child-in-base = child_w * base_w^-1.
    rel = child_w * base_w.GetInverse()
    t = rel.ExtractTranslation()
    q = rel.ExtractRotationQuat()
    img = q.GetImaginary()
    return (
        (float(t[0]), float(t[1]), float(t[2])),
        (float(img[0]), float(img[1]), float(img[2]), float(q.GetReal())),
    )


EFFECTOR_BODY_RGB = (0.72, 0.74, 0.77)     # printed PETG
EFFECTOR_MAGNET_RGB = (0.16, 0.17, 0.19)   # the electromagnet's steel


def _fit_magnet_effector(robot_path: str) -> None:
    """Swap the first arm's gripper for the magnet effector, as on the real robot.

    The links stay: `Fixed_Jaw` is what simtest/magnet.py measures the TCP from, and the
    importer's joints and the arm's dof order would all move if it went. What goes is what
    the gripper LOOKS like and what it collides with, and the effector's own mesh (from
    hardware/magnet_effector, simtest/stl.py) is authored on the link in its place. Visual
    only, like the packages. The second arm has no magnet, so it keeps its gripper.

    Before world.reset(), never after: taking colliders off a live articulation invalidates
    its physics view, and the next joint read kills the sim ("Failed to get DOF positions
    from backend", 2026-11-05)."""
    import omni.usd
    from pxr import UsdGeom, Vt

    from build_warehouse import _bind, _make_color_material
    from simtest import stl

    stage = omni.usd.get_context().get_stage()
    for link in ("Fixed_Jaw", "Moving_Jaw"):
        prim = stage.GetPrimAtPath(f"{robot_path}/{link}")
        children = [c.GetName() for c in prim.GetChildren()]
        emit(f"  gripper {link}: children {children}")
        for child in prim.GetChildren():
            if child.GetName() == "visuals":
                UsdGeom.Imageable(child).MakeInvisible()
            elif child.GetName() == "collisions":
                child.SetActive(False)
    for name, path, rgb in (("body", stl.BODY_STL, EFFECTOR_BODY_RGB),
                            ("magnet", stl.MAGNET_STL, EFFECTOR_MAGNET_RGB)):
        tri = stl.to_link_frame(stl.read_stl(path))
        mesh = UsdGeom.Mesh.Define(stage, f"{robot_path}/{ARM_TCP_LINK}/magnet_effector_{name}")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(tri.reshape(-1, 3).astype("float32")))
        mesh.CreateFaceVertexCountsAttr([3] * len(tri))
        mesh.CreateFaceVertexIndicesAttr(list(range(3 * len(tri))))
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        _bind(mesh.GetPrim(), _make_color_material(stage, f"{robot_path}/EffectorLooks/{name}", rgb))
    emit(f"  magnet effector mesh on {robot_path}/{ARM_TCP_LINK}")


class _HeadTf:
    """Keeps robot_0's base_link -> camera_optical true while the head moves.

    The extrinsics graph republishes whatever its Tf0 node holds every tick, so this only
    has to rewrite those two inputs. Without it the camera's TF stays at the zero pose
    however far the head has tilted, and RTAB-Map, the obstacle clouds and the plate
    detector all place their points wrongly. simtest/head.py has the geometry."""

    INPUTS = "/World/robot_0/ExtrinsicsTfGraph/Tf0.inputs:"

    def __init__(self, zero):
        from simtest.head import HeadKin

        self.kin, self.zero, self.last = HeadKin(), zero, (0.0, 0.0)

    def update(self, pan: float, tilt: float) -> None:
        if max(abs(pan - self.last[0]), abs(tilt - self.last[1])) < 1e-3:
            return
        import omni.graph.core as og

        translation, rotation = self.kin.extrinsic(pan, tilt, self.zero)
        og.Controller.set(og.Controller.attribute(f"{self.INPUTS}translation"), list(translation))
        og.Controller.set(og.Controller.attribute(f"{self.INPUTS}rotation"), list(rotation))
        self.last = (pan, tilt)


def _orient_camera_to_ros(cam) -> None:
    """Apply a local rotation so the camera's USD axes align with ROS
    optical-frame convention (Z forward, X right, Y down).

    USD Camera defaults to looking toward -Z with +Y up. A pure 180° flip
    about X gives Z-forward/Y-down IF the parent frame's own axes are
    already exactly ROS-optical (which `head_camera_rgb_optical_frame`
    should be — the URDF's `head_camera_rgb_optical_joint` already applies
    the standard camera_link->optical_frame rpy).

    `camera_axes` MUST be "usd" here. `Camera.set_local_pose`'s default
    (`camera_axes="world"`, i.e. omitting the kwarg entirely) silently
    runs the supplied quaternion through a hidden `W_U_TRANSFORM`
    conversion before applying it — found by reading
    isaacsim.sensors.camera.camera.py's source after two live tests with
    that default produced wrong results in different ways (one rolled
    ~90°, one pointed straight up), neither matching what the raw
    quaternion math below predicts. `camera_axes="usd"` is the only mode
    that applies the quaternion as a plain local-to-parent rotation with
    no hidden conversion, matching this function's derivation.
    """
    import numpy as np

    # (w, x, y, z). 180° about X: right(+X) unchanged, up(+Y)->down,
    # forward(-Z)->+Z — converts USD's (-Z fwd, +Y up) default to ROS
    # optical (+Z fwd, +Y down) when the parent is already ROS-optical.
    q_x180 = np.array([0.0, 1.0, 0.0, 0.0])
    cam.set_local_pose(orientation=q_x180, camera_axes="usd")


CHASE_CAM_OFFSET_M = (-2.2, 0.0, 1.5)  # behind + above, in base_link's local frame
# Orientation quaternion (w,x,y,z), camera_axes="usd" (see _orient_camera_to_ros
# for why "usd" and not the misleading default). base_link's axes (X
# forward matching root_x_axis_joint's forward-drive convention, Y left
# per REP-103, Z up) verified live across three iterations: level (robot
# only a sliver at the bottom edge) -> 25° tilt at 1.3m/1.1m (whole cart
# visible but the head/camera-mast cropped off the top) -> this one,
# pulled back further (2.2m) and higher (1.5m) with a gentler 16° tilt so
# the taller head mast fits in frame too. Verified by explicit
# rotation-matrix construction + reconstruction + orthonormality check
# (not hand-waved) each time; only the distance/tilt magnitude needed
# empirical tuning against a live snapshot, not the axis mapping itself.
CHASE_CAM_ORIENTATION = (0.5647, 0.4255, -0.4255, -0.5647)


SIM_VIEW_CONFIG = REPO_ROOT / "configs" / "sim_view.yaml"
# Follow mode: the camera rides this far behind and above the followed robot, looking
# down at a point a little ahead of it (base_link frame, metres). Steep, nearly overhead,
# on purpose: a chase-cam 3 m back at 2.2 m sat INSIDE a rack whenever the robot was in
# an aisle (live 2026-10-24, a frame of nothing but boxes), and a PhysX raycast can't
# pull it clear because the NVIDIA warehouse racks have no colliders. The robot stands in
# free aisle space, so a camera almost straight above it is in the aisle too.
SIM_VIEW_FOLLOW_BACK_M, SIM_VIEW_FOLLOW_UP_M, SIM_VIEW_FOLLOW_AHEAD_M = 1.2, 5.0, 0.8
# Floor markers in the Sim view (_WorldRuntime._update_markers): kind -> (how many,
# radius m, colour). Dots: one per MARKER_DOT_S of predicted path. A shared track's disc
# is person-sized, so it reads as "something is here" behind whatever hides it.
MARKERS = {"pred": (36, 0.07, (1.0, 0.72, 0.0)), "shared": (6, 0.40, (0.95, 0.10, 0.75))}
MARKER_DOT_S, MARKER_THICK_M, MARKER_PARKED_Z = 0.25, 0.02, -5.0
# Wall clock: a track message older than this is no longer drawn. Tracks arrive at
# ~3 Hz of wall time at a typical real-time factor, so this is a few missed messages.
MARKER_STALE_S = 2.0


def _look_at(eye, target):
    """Camera prim transform looking from `eye` at `target`, +Z up. SetLookAt builds
    world->camera with the camera looking down -Z and +Y up, which is a USD camera's
    own convention; its inverse is the prim's transform."""
    from pxr import Gf

    return Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()


def _spawn_sim_view(scene: str, build_graph, view: dict | None = None):
    """The operator view's Sim camera: a look-at camera from configs/sim_view.yaml,
    and its (disabled) RGB graph. Returns {attr: the graph's `enabled` attribute path,
    path: the camera prim, eye, target: its default pose}, or None when the scene has
    no entry."""
    import yaml
    from pxr import Gf, UsdGeom
    import omni.usd

    cfg = yaml.safe_load(SIM_VIEW_CONFIG.read_text()) or {}
    sc = (cfg.get("scenes") or {}).get(scene)
    if not sc:
        emit(f"  sim view: no camera for scene {scene!r} in {SIM_VIEW_CONFIG.name}")
        return None
    sc = {**sc, **(view or {})}     # a world can aim it at what it is about
    stage = omni.usd.get_context().get_stage()
    path = "/World/sim_view_cam"
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(float(cfg.get("focal_length_mm", 14.0)))
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 200.0))
    # SetLookAt builds world->camera with the camera looking down -Z and +Y up,
    # which is a USD camera's own convention; its inverse is the prim's transform.
    UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(_look_at(sc["eye"], sc["target"]))
    attr = build_graph(graph_path="/World/SimViewGraph", camera_prim_path=path, topic="/sim/view/rgb",
                       width=int(cfg.get("width", 640)), height=int(cfg.get("height", 360)),
                       frame_id="sim_view")
    emit(f"  sim view camera at {tuple(sc['eye'])} -> {tuple(sc['target'])} (off until watched)")
    return {"attr": attr, "path": path, "eye": tuple(sc["eye"]), "target": tuple(sc["target"])}


def _spawn_chase_camera(robot_prim_path: str, d435: dict):
    """3rd-person 'chase cam' rigidly mounted behind+above base_link.

    Unlike the head camera (a pre-existing URDF-authored prim,
    `head_camera_rgb_optical_frame`, whose parent orientation already does
    most of the work), this is a brand new child prim under `base_link`
    with no inherited pose — both translation AND orientation must be set
    explicitly, or it defaults to sitting at base_link's own origin
    looking along base_link's local -Z.
    """
    from isaacsim.sensors.camera import Camera
    from pxr import Gf, UsdGeom
    import omni.usd

    cam_path = f"{robot_prim_path}/base_link/chase_cam"
    cam = Camera(
        prim_path=cam_path,
        resolution=(d435["width"], d435["height"]),
        frequency=d435["fps"],
    )

    stage = omni.usd.get_context().get_stage()
    cam_prim = stage.GetPrimAtPath(cam_path)
    ucam = UsdGeom.Camera(cam_prim)
    ucam.CreateFocalLengthAttr(float(d435["focal_length_mm"]))
    ucam.CreateHorizontalApertureAttr(float(d435["horizontal_aperture_mm"]))
    ucam.CreateVerticalApertureAttr(float(d435["vertical_aperture_mm"]))
    ucam.CreateClippingRangeAttr(
        Gf.Vec2f(*[float(v) for v in d435["clipping_range_m"]])
    )
    return cam, cam_path


def _orient_chase_camera(cam) -> None:
    import numpy as np

    cam.set_local_pose(
        translation=np.array(CHASE_CAM_OFFSET_M),
        orientation=np.array(CHASE_CAM_ORIENTATION),
        camera_axes="usd",
    )


def _drive_velocities(name: str, mode: str, n_dof: int):
    """Return an np.ndarray of length n_dof with velocity targets.

    XLeRobot DOFs are ordered with the holonomic base first:
        idx 0: root_x_axis_joint     (prismatic, m/s)
        idx 1: root_y_axis_joint     (prismatic, m/s)
        idx 2: root_z_rotation_joint (continuous, rad/s)
        idx 3..16: arm + head joints (locked by xlerobot.json overrides)

    `cmd_vel` mode returns zeros — the step loop overrides these from the
    OG SubscribeTwist outputs.
    """
    import numpy as np

    v = np.zeros(n_dof)
    if mode in ("still", "cmd_vel"):
        return v
    v[0] = 0.15  # forward
    if mode == "circle":
        v[2] = 0.10 if name == "robot_0" else -0.10
    return v


def _read_cmd_vel(robot_name: str):
    """Read the most recent Twist from `/World/<robot>/CmdVelGraph`.

    Returns (linear: np.ndarray[3], angular: np.ndarray[3]). Defaults to
    zeros before the first message lands.
    """
    import numpy as np
    import omni.graph.core as og

    base = f"/World/{robot_name}/CmdVelGraph/SubscribeTwist.outputs"
    try:
        lin = og.Controller.attribute(f"{base}:linearVelocity").get()
        ang = og.Controller.attribute(f"{base}:angularVelocity").get()
    except Exception:
        return np.zeros(3), np.zeros(3)
    return np.array([float(lin[0]), float(lin[1]), float(lin[2])]), np.array(
        [float(ang[0]), float(ang[1]), float(ang[2])]
    )


def _start_extra_ros_subscribers(robot_name: str):
    """Plain rclpy subscribers for topics with no working OmniGraph node,
    or where a rock-solid tested path was worth more than another
    speculative OmniGraph attribute name (see below).

    `/<robot_name>/pick_cmd` (std_msgs/String) is NOT an OmniGraph node:
    verified live against Isaac Sim 5.1 (isaacsim.ros2.bridge 4.12.4) that
    `ROS2SubscribeString` doesn't exist in this build (unlike
    `ROS2SubscribeTwist`/`ROS2SubscribeJointState`, both confirmed present
    in the bridge extension's own test suite).

    `/<robot_name>/head_cmd` (sensor_msgs/JointState: head_pan_joint,
    head_tilt_joint) COULD go through the same ArmCmdGraph/ROS2SubscribeJointState
    mechanism as arm_joint_cmd, but that graph's exact output attribute
    names (`outputs:jointNames`/`outputs:positionCommand`) are still
    unverified against a live session (only confirmed the *node type*
    exists, not `_read_arm_cmd`'s attribute names) — added here instead to
    reuse the pick_cmd path already proven end-to-end live.

    Isaac's Python process already has `rclpy` loaded for the bridge
    extension's own internal use, so plain subscribers work without a
    separate ROS 2 install inside the Isaac venv — just poll them each
    tick the same way the OmniGraph-attribute reads elsewhere in this file
    are polled.

    Returns (node, pick_state, head_state):
      - pick_state["data"]: last pick_cmd string, "" before the first one.
      - pick_state["seq"]: message counter, so the caller can distinguish a
        newly-arrived "detach" from one it already acted on.
      - head_state["pan"]/["tilt"]: last head_cmd values, 0.0 before the
        first one (matches the physics_overrides default of held-at-0).
    Call `rclpy.spin_once(node, timeout_sec=0.001)` once per sim tick — NOT
    `timeout_sec=0.0`; that's a known rclpy/rmw flakiness trap where a
    literal zero can skip actually polling the middleware depending on the
    executor, so pending messages don't reliably get processed. Verified
    live: `head_cmd` worked once right after this mechanism was first
    written, then silently stopped moving the head on a later restart with
    no code change in between — exactly the signature of relying on a
    zero timeout's undefined-ish polling behavior rather than a real bug
    in the callback logic itself.
    """
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    try:
        rclpy.init()
    except RuntimeError:
        pass  # already initialized (e.g. by Isaac's own bridge internals)

    node = Node(f"{robot_name}_extra_ros_bridge")
    # `seq` makes the release edge-triggerable. "attach" wants to be level-
    # triggered (re-teleport the package every tick while held), but "detach"
    # is a one-shot event — the main loop fires the drop only when `seq`
    # changes, so it can't re-place the box every tick afterwards.
    pick_state = {"data": "", "seq": 0}
    head_state = {"pan": 0.0, "tilt": 0.0}

    def _on_pick_cmd(msg):
        pick_state["data"] = msg.data
        pick_state["seq"] += 1

    node.create_subscription(String, f"/{robot_name}/pick_cmd", _on_pick_cmd, 10)

    def _on_head_cmd(msg):
        by_name = dict(zip(msg.name, msg.position))
        if "head_pan_joint" in by_name:
            head_state["pan"] = float(by_name["head_pan_joint"])
        if "head_tilt_joint" in by_name:
            head_state["tilt"] = float(by_name["head_tilt_joint"])

    node.create_subscription(JointState, f"/{robot_name}/head_cmd", _on_head_cmd, 10)

    return node, pick_state, head_state


def _read_arm_cmd(robot_name: str):
    """Read the last JointState from `/World/<robot>/ArmCmdGraph`.

    Returns an np.ndarray of length `len(ARM_JOINT_NAMES)`, ordered to
    match `ARM_JOINT_NAMES`, or None before the first message lands / if
    the received `jointNames` don't match what we expect / on bridge error.
    """
    import numpy as np
    import omni.graph.core as og

    base = f"/World/{robot_name}/ArmCmdGraph/SubscribeJointState.outputs"
    try:
        names = list(og.Controller.attribute(f"{base}:jointNames").get())
        positions = list(og.Controller.attribute(f"{base}:positionCommand").get())
    except Exception:
        return None
    if not names or len(names) != len(positions):
        return None
    by_name = dict(zip(names, positions))
    if not all(n in by_name for n in ARM_JOINT_NAMES):
        return None
    # Clamp: nothing else on this path enforces the URDF limits (see
    # ARM_JOINT_LIMITS). A teleop pad is exactly the thing that will one day
    # send a joint past its stop.
    return np.array([
        float(np.clip(by_name[n], *ARM_JOINT_LIMITS[n])) for n in ARM_JOINT_NAMES
    ])


def _set_op(xform, kind: str, value, suffix: str = ""):
    """Author one xform op on a referenced prim at whatever precision the ASSET
    already uses for it. ClearXformOpOrder() drops the order, not the
    attributes: the NVIDIA characters ship `xformOp:rotateXYZ` as double3, and
    AddRotateXYZOp()'s float default then raises "typeName 'double3' does not
    match the requested precision" (first live run of a usd actor, 2026-11-06).
    """
    from pxr import Gf, UsdGeom

    attr = xform.GetPrim().GetAttribute(f"xformOp:{kind}" + (f":{suffix}" if suffix else ""))
    double = not (attr and attr.IsValid() and str(attr.GetTypeName()).startswith("float"))
    prec = UsdGeom.XformOp.PrecisionDouble if double else UsdGeom.XformOp.PrecisionFloat
    add = {"translate": xform.AddTranslateOp, "rotateXYZ": xform.AddRotateXYZOp,
           "scale": xform.AddScaleOp}[kind]
    op = add(prec, suffix) if suffix else add(prec)
    op.Set((Gf.Vec3d if double else Gf.Vec3f)(*value))
    return op


def _asset_url(ref: str):
    """A ref relative to the Isaac asset root -> its full URL; an absolute
    URL/filesystem path passes through. None when the root can't be resolved."""
    if "://" in ref or ref.startswith("/"):
        return ref
    try:
        from isaacsim.storage.native import get_assets_root_path

        root = get_assets_root_path()
    except Exception:
        root = None
    if not root:
        return None
    return f"{root.rstrip('/')}/{ref.lstrip('/')}"


def _spawn_usd_prop(stage, prim_path: str, x: float, y: float, yaw_rad: float,
                    ref: str, scale: float = 1.0, z: float = 0.0) -> bool:
    """Reference a real USD asset (an NVIDIA warehouse prop) at the station.

    `ref` is either a path relative to the Isaac asset root — e.g.
    `Isaac/Props/KLT_Bin/small_KLT_visual_collision.usd` — or an absolute
    URL/filesystem path, which is passed through untouched. Relative refs
    resolve through the same get_assets_root_path() the warehouse itself uses,
    so they stream and cache exactly like full_warehouse.usd and add no new
    dependency beyond what `--scene nvidia` already needs.

    Assets worth knowing about (verified present on the 5.0 asset server, and
    whether they ship colliders):

      Isaac/Props/KLT_Bin/small_KLT_visual_collision.usd   collider  tote/bin
      Isaac/Environments/Simple_Warehouse/Props/SM_RackShelf_01.usd
                                                          collider  rack shelf
      Isaac/Props/PackingTable/packing_table.usd           collider  (14 MB)
      Isaac/Props/Pallet/pallet.usd                                  pallet
      Isaac/Props/Blocks/red_block.usd                    NO physics graspable
      Isaac/Props/YCB/Axis_Aligned/061_foam_brick.usd                graspable

    HEIGHTS ARE NOT VERIFIED. These were authored for human-scale warehouses
    and Franka-class arms; this arm's shoulder is at ~0.83 m above the floor
    with a ~0.45 m envelope around it. Check what a prop actually looks like
    next to the robot before trusting it — `deck_height_m` in waypoints.yaml
    stays the pick height regardless of what the asset's own geometry does,
    so a mismatched prop is a cosmetic problem, not a silent wrong-pose one.

    Returns False if the asset root can't be resolved, so the caller can fall
    back to the hand-built shelf rather than spawning nothing.
    """
    import math

    from isaacsim.core.utils.stage import add_reference_to_stage
    from pxr import Gf, UsdGeom

    ref = _asset_url(ref)
    if ref is None:
        return False

    add_reference_to_stage(usd_path=ref, prim_path=prim_path)
    xform = UsdGeom.Xformable(stage.GetPrimAtPath(prim_path))
    xform.ClearXformOpOrder()
    _set_op(xform, "translate", (float(x), float(y), float(z)))
    _set_op(xform, "rotateXYZ", (0.0, 0.0, float(math.degrees(yaw_rad))))
    if scale != 1.0:
        _set_op(xform, "scale", (float(scale),) * 3)
    return True


# ---------------------------------------------------------------------------
# --world: props + scripted movers (configs/worlds/*.yaml, simtest/world.py)
# ---------------------------------------------------------------------------

WORLD_ROOT = "/World/SimTest"
GROUND_TRUTH_EVERY = 6  # physics steps -> 10 Hz in sim time
WORLD_REPUBLISH_S = 2.0  # wall seconds between /sim/world re-sends (see tick)


def _world_color_material(stage, cache: dict, rgb):
    """One OmniPBR colour material per distinct colour, shared across prims."""
    from build_warehouse import _make_color_material

    key = tuple(round(c, 3) for c in rgb)
    if key not in cache:
        cache[key] = _make_color_material(
            stage, f"{WORLD_ROOT}/Looks/c{len(cache)}", key)
    return cache[key]


def _author_world_shape(stage, path: str, item: dict, *, collider: bool):
    """The item's geometry under `path`, standing on the floor at the parent's
    origin — so moving an actor is just its parent Xform's translate/yaw."""
    from build_warehouse import _author_box, _author_cylinder

    if item["shape"] == "box":
        sx, sy, sz = item["size"]
        return _author_box(stage, f"{path}/geom", (sx, sy, sz), (0.0, 0.0, sz / 2.0),
                           collider=collider)
    return _author_cylinder(stage, f"{path}/geom", item["radius"], item["height"],
                            (0.0, 0.0, item["height"] / 2.0), collider=collider)


def _fallback_item(item: dict) -> dict:
    """The primitive a usd item degrades to when its asset can't be referenced:
    the SAME footprint the metrics score against (simtest/world.py PRESETS)."""
    h = item["height"]
    if item.get("fallback") == "cylinder" or ("radius" in item and item.get("fallback") != "box"):
        from simtest import world as wl

        return {**item, "shape": "cylinder", "radius": item.get("radius") or wl.half_extent(item)}
    if "radius" in item:
        r = item["radius"]
        return {**item, "shape": "box", "size": (2 * r, 2 * r, h)}
    fx, fy = item["footprint"]
    return {**item, "shape": "box", "size": (fx, fy, h)}


def _strip_physics(stage, root_path: str) -> int:
    """Turn a referenced asset into a visual-only prop: no colliders, no rigid
    bodies, no articulations, joints, cameras or graphs. Returns how many prims
    were touched.

    World actors must not be colliders (see _spawn_world), but the NVIDIA
    characters, the forklift and the AMRs all ship physics — the robots even
    ship sensors and OmniGraphs. Composing `*Enabled = false` overrides over
    the reference is what PhysX honours; RemoveAPI on a referenced prim would
    only remove the local opinion and leave the asset's. Instanceable
    subtrees can't be authored on through their proxies, so they are made
    un-instanceable first (visual cost: none, these are single copies).
    """
    from pxr import Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        return 0
    for prim in Usd.PrimRange(root):
        if prim.IsInstanceable():
            prim.SetInstanceable(False)
    touched = 0
    for prim in Usd.PrimRange(root):
        tn = prim.GetTypeName()
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            touched += 1
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
            touched += 1
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            # UsdPhysics.ArticulationRootAPI has no enabled attribute (the call
            # here raised AttributeError and Isaac never started: amr_head_on,
            # 2026-12-12), so the root is removed instead.
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            touched += 1
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
            touched += 1
        # Sensors and graphs on a robot asset would publish, render or tick on
        # their own; a scripted mover needs none of that. Deactivating keeps
        # the asset's meshes (they are siblings, not children, of these).
        if prim.IsA(UsdGeom.Camera) or tn.startswith("OmniGraph") or "Lidar" in tn \
                or tn.startswith("Isaac") or tn.startswith("PhysxScene"):
            prim.SetActive(False)
            touched += 1
    return touched


# actor id -> {"rot", "trans", "frames", "stride_s", "phase", "idx"}: the
# walkers _WorldRuntime.step poses every physics step. The stride is driven
# from the WORLD clock, not baked into time samples on the USD timeline: a
# 420 s bake froze every walker on its last pose once a live demo outlived it
# (seen 2026-11-09 at sim t=5563 s), and the timeline knows nothing about the
# actor dwelling or the world clock being paused/reset — so the legs walked
# on the spot at every waypoint. Here the phase only advances while the actor
# is actually moving, and loops forever.
WALKERS: dict = {}


def _find_skeleton(stage, under_path: str):
    from pxr import Usd, UsdSkel

    prim = stage.GetPrimAtPath(under_path)
    if not prim.IsValid():
        return None
    for q in Usd.PrimRange(prim):
        if q.IsA(UsdSkel.Skeleton):
            return q
    return None


def _pose_walker(walker: dict, dt: float, moving: bool) -> None:
    """Advance one walker's stride by dt seconds of world clock (only while it
    moves) and author the matching pose if the frame changed."""
    if moving and dt > 0.0:
        walker["phase"] = (walker["phase"] + dt / walker["stride_s"]) % 1.0
    frames = walker["frames"]
    idx = int(walker["phase"] * len(frames)) % len(frames)
    if idx == walker["idx"]:
        return
    walker["idx"] = idx
    rot, trans = frames[idx]
    walker["rot"].Set(rot)
    if walker["trans"] is not None:
        walker["trans"].Set(trans)


# (character ref, clip) -> retargeted stride: two actors sharing both share
# the work (a few hundred ms per stride).
_STRIDE_CACHE: dict = {}


def _spawn_walk_actor(stage, model: str, actor: dict) -> bool:
    """A person/worker actor: a dressed NVIDIA character (the CC-rig *_new
    characters) actually walking — one stride of Isaac's walk library
    retargeted onto its skeleton (scripts/walk_retarget.py), looped off the
    world clock by _WorldRuntime.step (see WALKERS). False when the asset
    root is unreachable or the asset's structure isn't what we expect (the
    caller falls back to a primitive)."""
    # zlib.crc32, not hash(): PYTHONHASHSEED randomizes str hash() per
    # process, so the same actor id would pick a different clip on every
    # sim restart.
    import zlib

    from pxr import Sdf, Usd, UsdGeom, UsdSkel

    import walk_retarget as wr

    names = tuple(wr.WALK_CLIPS)
    clip_name = names[zlib.crc32(actor["id"].encode()) % len(names)]
    window = wr.WALK_CLIPS[clip_name]
    ref, src_url, clip_url = (_asset_url(r) for r in (
        actor["ref"], wr.WALK_SRC_SKEL, wr.WALK_SRC_CLIP.format(clip_name)))
    if None in (ref, src_url, clip_url):
        return False
    # `model` must be DEFINED as an Xform, not left as the typeless ancestor
    # Define(char_path) would create: the renderer ignores xform ops on an
    # untyped prim, so yaw_offset_deg and z silently never applied (live
    # 2026-11-09 the walker faced 90 deg off its path; plain usd actors get
    # their typed model prim from add_reference_to_stage).
    UsdGeom.Xform.Define(stage, model)
    char_path = f"{model}/character"
    # Referenced DIRECTLY, not through isaacsim's add_reference_to_stage: for
    # an asset whose upAxis/metersPerUnit differ from the stage, that helper
    # hands it to omni.metrics.assembler, whose change listener re-adds its
    # own up-axis correction on every resync — on top of ours (2026-11-09:
    # the Y-up mannequin rendered upside down). These characters are Z-up
    # metres like the stage, but a plain reference composes exactly what we
    # author either way.
    UsdGeom.Xform.Define(stage, char_path).GetPrim().GetReferences().AddReference(ref)
    skel_prim = _find_skeleton(stage, char_path)
    if skel_prim is None:
        emit(f"  world actor {actor['id']}: no Skeleton in {actor['ref']} — falling back")
        return False
    key = (actor["ref"], clip_name)
    if key not in _STRIDE_CACHE:
        try:
            src_stage, clip_stage = Usd.Stage.Open(src_url), Usd.Stage.Open(clip_url)
            src_skel = next(UsdSkel.Skeleton(q) for q in src_stage.Traverse()
                            if q.IsA(UsdSkel.Skeleton))
            clip = UsdSkel.Animation(clip_stage.GetDefaultPrim())
            _STRIDE_CACHE[key] = wr.retarget_stride(src_skel, clip, window,
                                                    UsdSkel.Skeleton(skel_prim))
        except Exception as exc:   # asset moved/changed shape: a primitive still scores
            emit(f"  world actor {actor['id']}: retargeting {clip_name} failed ({exc}) — "
                 f"falling back")
            return False
    frames, clip_stride_s, seam = _STRIDE_CACHE[key]
    anim_path = f"{model}/WalkAnim"
    anim = UsdSkel.Animation.Define(stage, anim_path)
    anim.CreateJointsAttr(UsdSkel.Skeleton(skel_prim).GetJointsAttr().Get())
    rot0, trans0, scales = frames[0]
    rot_attr = anim.CreateRotationsAttr(rot0)
    trans_attr = anim.CreateTranslationsAttr(trans0)
    anim.CreateScalesAttr(scales)
    UsdSkel.BindingAPI.Apply(skel_prim)
    UsdSkel.BindingAPI(skel_prim).CreateAnimationSourceRel().SetTargets([Sdf.Path(anim_path)])
    # Play the stride at the actor's own speed so the feet keep pace with the
    # floor instead of sliding (clips walk 1.0-1.16 m/s).
    speed = float((actor.get("path") or {}).get("speed_mps") or 0.0)
    rate = min(2.0, max(0.5, speed / window[2])) if speed > 0 else 1.0
    WALKERS[actor["id"]] = {"rot": rot_attr, "trans": trans_attr,
                            "frames": [(r, t) for r, t, _s in frames],
                            "stride_s": clip_stride_s / rate, "phase": 0.0, "idx": 0}

    xf = UsdGeom.Xformable(stage.GetPrimAtPath(model))
    xf.ClearXformOpOrder()
    _set_op(xf, "translate", (0.0, 0.0, float(actor["z"])))
    _set_op(xf, "rotateXYZ", (0.0, 0.0, float(actor["yaw_offset_deg"])))
    if actor["scale"] != 1.0:
        _set_op(xf, "scale", (float(actor["scale"]),) * 3)
    ox, oy = actor["origin_offset"]
    if ox or oy:
        _set_op(xf, "translate", (float(ox), float(oy), 0.0), suffix="origin")
    n = _strip_physics(stage, model)
    emit(f"  world actor {actor['id']}: {actor['ref']} walk={clip_name} retargeted, "
         f"stride {clip_stride_s / rate:.2f}s at rate {rate:.2f} (seam {seam:.4f}), "
         f"physics stripped on {n} prim(s)")
    return True


def _spawn_usd_actor(stage, path: str, actor: dict) -> bool:
    """Reference a usd actor's asset under its Xform. The parent Xform keeps
    the translate/rotate ops _WorldRuntime.step drives; the model sits in a
    child with the asset's own yaw offset, floor offset and scale, so turning
    the asset to face its direction of travel never touches the kinematics.
    False when the asset root is unreachable (the caller falls back)."""
    from pxr import UsdGeom

    model = f"{path}/model"
    if actor.get("anim") == "walk_cycle":
        return _spawn_walk_actor(stage, model, actor)
    if not _spawn_usd_prop(stage, model, 0.0, 0.0, 0.0, ref=actor["ref"], scale=1.0):
        return False
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(model))
    xf.ClearXformOpOrder()
    # Ops compose right to left: lift, then face the heading, then (innermost,
    # in the model's own frame) move its body centre onto the actor's pose.
    _set_op(xf, "translate", (0.0, 0.0, float(actor["z"])))
    _set_op(xf, "rotateXYZ", (0.0, 0.0, float(actor["yaw_offset_deg"])))
    if actor["scale"] != 1.0:
        _set_op(xf, "scale", (float(actor["scale"]),) * 3)
    ox, oy = actor["origin_offset"]
    if ox or oy:
        _set_op(xf, "translate", (float(ox), float(oy), 0.0), suffix="origin")
    n = _strip_physics(stage, model)
    emit(f"  world actor {actor['id']}: {actor['ref']} (physics stripped on {n} prim(s), "
         f"yaw offset {actor['yaw_offset_deg']:.0f} deg)")
    return True


TABLE_TOP_M, TABLE_LEG_M, TABLE_LEG_INSET_M = 0.04, 0.05, 0.03
TABLE_LEG_RGB = (0.16, 0.17, 0.19)


def _author_table(stage, path: str, prop: dict, materials: dict) -> None:
    """A table's looks for a box prop: its top in the prop's colour on four legs, filling the
    same volume. Visual only, so the pick's geometry is the box's, as it always was."""
    from build_warehouse import _author_box, _bind

    sx, sy, sz = prop["size"]
    top = _author_box(stage, f"{path}/table_top", (sx, sy, TABLE_TOP_M), (0.0, 0.0, sz - TABLE_TOP_M / 2),
                      collider=False)
    _bind(top, _world_color_material(stage, materials, prop["color"]))
    legs = _world_color_material(stage, materials, TABLE_LEG_RGB)
    h = sz - TABLE_TOP_M
    dx, dy = sx / 2 - TABLE_LEG_INSET_M - TABLE_LEG_M / 2, sy / 2 - TABLE_LEG_INSET_M - TABLE_LEG_M / 2
    for i, (ax, ay) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        _bind(_author_box(stage, f"{path}/table_leg{i}", (TABLE_LEG_M, TABLE_LEG_M, h),
                          (ax * dx, ay * dy, h / 2), collider=False), legs)


def _author_quads(stage, path: str, quads: list):
    """One mesh of flat four-cornered faces, seen from both sides, nothing to collide with."""
    from pxr import UsdGeom

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([tuple(float(v) for v in p) for q in quads for p in q])
    mesh.CreateFaceVertexCountsAttr([4] * len(quads))
    mesh.CreateFaceVertexIndicesAttr(list(range(4 * len(quads))))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    return mesh.GetPrim()


def _author_marker(stage, path: str, pkg: dict, materials: dict) -> None:
    """The ArUco marker on a package's plate, as children of the package so it rides along."""
    from build_warehouse import _bind
    from simtest import aruco

    size, face = pkg["size"], pkg["magnet_face"]
    _bind(_author_quads(stage, f"{path}/marker_backing", [aruco.backing(size, face)]),
          _world_color_material(stage, materials, (0.95, 0.95, 0.95)))
    _bind(_author_quads(stage, f"{path}/marker_cells", aruco.dark_cells(size, face, pkg["marker"])),
          _world_color_material(stage, materials, (0.01, 0.01, 0.01)))
    emit(f"  world package {pkg['id']}: ArUco marker {pkg['marker']}")


def _label_actor(prim, actor_id: str) -> None:
    """Semantic label on an actor, so instance segmentation (--instance-seg)
    reports it: Replicator only lists prims that carry semantics. Harmless
    without the annotator. The API moved between Isaac releases, hence both."""
    try:
        from isaacsim.core.utils.semantics import add_labels
        add_labels(prim, labels=[f"actor:{actor_id}"], instance_name="class")
    except ImportError:
        try:
            from isaacsim.core.utils.semantics import add_update_semantics
            add_update_semantics(prim, f"actor:{actor_id}")
        except Exception as exc:  # noqa: BLE001 - optional; oracle runs only
            emit(f"  world actor {actor_id}: no semantic label ({exc})")


def _measured(stage, path: str) -> str:
    """What a spawned asset really measures, for the run log: an asset's own
    geometry is opaque to the world file, so its `footprint`/`height` are
    typed by hand, and stacking one prop on another (`z:`) needs the true
    height of the one below. World-aligned box, metres, as placed and scaled."""
    try:
        from pxr import Usd, UsdGeom

        box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]) \
            .ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
        lo, hi = box.GetMin(), box.GetMax()
        return (f", measures {hi[0] - lo[0]:.2f} x {hi[1] - lo[1]:.2f} x {hi[2] - lo[2]:.2f} m, "
                f"z {lo[2]:.2f}..{hi[2]:.2f}")
    except Exception as exc:  # noqa: BLE001 - a log line must never stop a spawn
        return f" (not measured: {exc})"


def _spawn_world(stage, w: dict) -> tuple[dict, dict]:
    """Author a world's props, actors and packages.

    Returns ({actor_id: (translate_op, rotate_op)}, {package_id: (translate_op, rotate_op)}).

    Props are static colliders (CollisionAPI, no RigidBodyAPI — they never move
    and cost the solver nothing), so a robot that drives into a crate stops.

    Actors are VISUAL ONLY. They still show up in RGB and depth, which is all
    perception sees, but a kinematic collider pushing an articulation around
    would make the robot's trajectory depend on contact solver details and
    turn a fixed-path test into a different run every time. Contact with an
    actor is scored from ground truth instead (simtest clearance metric).
    Moved by authoring their parent Xform's ops each physics step.

    Packages are visual only too, and for a stronger reason: the magnet SNAPS them
    (simtest/magnet.py, scripts/_magnet_runtime.py), so nothing may push a package around but
    that. Each is an Xform at (x, y, BOTTOM z) with the cardboard body and, on the
    magnet's face, the near-black plate the camera looks for
    (simtest.world.plate_geometry). They are moved by writing the Xform's two ops.
    """
    import math

    from pxr import Gf, UsdGeom

    UsdGeom.Scope.Define(stage, WORLD_ROOT)
    UsdGeom.Scope.Define(stage, f"{WORLD_ROOT}/Looks")
    materials: dict = {}
    from build_warehouse import _bind

    for prop in w["props"]:
        path = f"{WORLD_ROOT}/props/{prop['id']}"
        x, y, yaw = prop["pose"]
        if prop["shape"] == "usd":
            ok = _spawn_usd_prop(stage, path, x, y, yaw + math.radians(prop["yaw_offset_deg"]),
                                 ref=prop["ref"], scale=prop["scale"], z=prop["z"])
            if not ok:
                # Asset root unreachable: keep the obstacle where the metrics
                # think it is, as a primitive of the declared footprint.
                emit(f"  world prop {prop['id']}: asset root unreachable, using a primitive")
                prop = _fallback_item(prop)
            else:
                if not prop["collider"]:
                    _strip_physics(stage, path)
                emit(f"  world prop {prop['id']}: {prop['ref']} at ({x}, {y}){_measured(stage, path)}")
                continue
        xf = UsdGeom.Xform.Define(stage, path)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
        xf.AddRotateXYZOp().Set(Gf.Vec3f(0.0, 0.0, math.degrees(yaw)))
        geom = _author_world_shape(stage, path, prop, collider=prop["collider"])
        _bind(geom, _world_color_material(stage, materials, prop["color"]))
        if prop.get("style") == "table":
            UsdGeom.Imageable(geom).MakeInvisible()     # the box stays as the collider
            _author_table(stage, path, prop, materials)
        emit(f"  world prop {prop['id']}: {prop['shape']} at ({x}, {y})")

    actors = {}
    for actor in w["actors"]:
        path = f"{WORLD_ROOT}/actors/{actor['id']}"
        xf = UsdGeom.Xform.Define(stage, path)
        xf.ClearXformOpOrder()
        t_op = xf.AddTranslateOp()
        r_op = xf.AddRotateXYZOp()
        shape = actor
        if actor["shape"] == "usd" and not _spawn_usd_actor(stage, path, actor):
            emit(f"  world actor {actor['id']}: asset root unreachable, using a primitive")
            shape = _fallback_item(actor)
        if shape["shape"] != "usd":
            geom = _author_world_shape(stage, path, shape, collider=False)
            _bind(geom, _world_color_material(stage, materials, actor["color"]))
        actors[actor["id"]] = (t_op, r_op)
        _label_actor(xf.GetPrim(), actor["id"])
        emit(f"  world actor {actor['id']}: {shape['shape']}, {actor['path']['mode']} over "
             f"{len(actor['path']['waypoints'])} waypoints at {actor['path']['speed_mps']} m/s")

    from build_warehouse import _author_box
    from simtest import world as world_lib

    packages = {}
    for pkg in w["packages"]:
        path = f"{WORLD_ROOT}/packages/{pkg['id']}"
        x, y, yaw = pkg["pose"]
        sx, sy, sz = pkg["size"]
        xf = UsdGeom.Xform.Define(stage, path)
        xf.ClearXformOpOrder()
        t_op = xf.AddTranslateOp()
        r_op = xf.AddRotateXYZOp()
        t_op.Set(Gf.Vec3d(x, y, pkg["z"]))
        r_op.Set(Gf.Vec3f(0.0, 0.0, math.degrees(yaw)))
        body = _author_box(stage, f"{path}/body", (sx, sy, sz), (0.0, 0.0, sz / 2.0),
                           collider=False)
        _bind(body, _world_color_material(stage, materials, pkg["color"]))
        psize, pcentre = world_lib.plate_geometry(pkg["size"], pkg["magnet_face"])
        plate = _author_box(stage, f"{path}/plate", psize, pcentre, collider=False)
        _bind(plate, _world_color_material(stage, materials, world_lib.PLATE_COLOR))
        if pkg["marker"] is not None:
            _author_marker(stage, path, pkg, materials)
        packages[pkg["id"]] = (t_op, r_op)
        emit(f"  world package {pkg['id']}: {sx}x{sy}x{sz} at ({x}, {y}) z={pkg['z']} "
             f"plate on {pkg['magnet_face']}")
    for mark in w["marks"]:
        # Paint: 2 mm proud of the surface so it can't z-fight it, and nothing to hit.
        path = f"{WORLD_ROOT}/marks/{mark['id']}"
        x, y, yaw = mark["pose"]
        xf = UsdGeom.Xform.Define(stage, path)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, mark["z"]))
        xf.AddRotateXYZOp().Set(Gf.Vec3f(0.0, 0.0, math.degrees(yaw)))
        paint = _author_box(stage, f"{path}/paint", (*mark["size"], 0.002), (0.0, 0.0, 0.001),
                            collider=False)
        _bind(paint, _world_color_material(stage, materials, mark["color"]))
        emit(f"  world mark {mark['id']}: {mark['size']} at ({x}, {y}) z={mark['z']}")
    return actors, packages


class _WorldRuntime:
    """The world clock, the actors it drives, and the ground-truth topics.

    Runs with or without --world: /sim/ground_truth always carries the true
    robot poses, which is what lets a test score clearance or goal error
    against where a robot actually IS rather than where its own SLAM thinks it
    is. Robot pose = spawn + the base's world-frame prismatic joints (root_x,
    root_y sit before root_z_rotation in the chain — see the cmd_vel comment
    in the step loop), so it costs one get_joint_positions per robot, no
    USD/Fabric read.

    The world clock is NOT sim time: it advances with sim time only while
    running, and /sim/world_cmd resets/starts/pauses it, so a test can put an
    actor's path and a robot's goal on the same t=0 (simtest/world.py's
    "ACTOR TIME"). Commands are applied on the next ground-truth tick.
    """

    def __init__(self, w: dict | None, actor_ops: dict, spawn_positions: dict,
                 sim_view: dict | None = None):
        import json

        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        try:
            rclpy.init()
        except RuntimeError:
            pass  # already initialized (the bridge, or _start_extra_ros_subscribers)
        self._json = json
        self._String = String
        self.world = w
        self.actor_ops = actor_ops
        self.walk_wt = 0.0   # world clock the walkers were last posed at (see WALKERS)
        self.spawn = spawn_positions
        self.running = bool(w and w["autostart"])
        self.wt = 0.0                 # world clock, seconds
        # An actor with `gives_way` runs on its own copy of the world clock,
        # which stands still while a robot is in its way (simtest/world.py
        # blocked_by): that is what makes it wait and then carry on along the
        # same path. `blocked` is refreshed from the true poses in tick().
        self.view_chase = None      # (back, up, ahead) for the follow camera, see _on_view
        self.chase_yaw = None
        self.held: dict[str, float] = {}      # actor id -> seconds spent waiting
        self.blocked: set[str] = set()
        self.last_sim = None
        self.pending: list[str] = []
        self.magnet_rt = None   # scripts/_magnet_runtime.MagnetRuntime, set by main() when there are packages
        self.head_indices = None   # robot_0's [pan, tilt] dof indices, set by main()
        self.arm_indices = None    # ... and the arm's, in ARM_JOINT_NAMES order

        self.node = Node("sim_world")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.gt_pub = self.node.create_publisher(String, "/sim/ground_truth", 10)
        self.world_pub = self.node.create_publisher(String, "/sim/world", latched)
        self.node.create_subscription(String, "/sim/world_cmd", self._on_cmd, 10)
        self.node.create_subscription(String, "/sim/teleport", self._on_teleport, 10)
        self.teleports: list[dict] = []
        self.view = sim_view      # {attr, path, eye, target} from _spawn_sim_view, or None
        self.view_attr = sim_view["attr"] if sim_view else None
        self.view_until = 0.0     # wall clock: render the Sim view until then
        self.view_on = False
        # The camera the viewer is steering: a look-at pose, or a robot to follow.
        self.view_eye = sim_view["eye"] if sim_view else None
        self.view_target = sim_view["target"] if sim_view else None
        self.view_follow: str | None = None
        self.view_dirty = False
        if sim_view:
            self.node.create_subscription(String, "/sim/view_cmd", self._on_view, 10)
        # Floor markers for the Sim view (see _update_markers): {kind: {robot: (wall, msg)}}.
        self.marker_msgs: dict = {"pred": {}, "shared": {}}
        self.marker_ops = None      # {"pred": [translate ops], "shared": [...]}, built on first use
        self.markers_shown = False
        if sim_view:
            for rid in spawn_positions:
                for kind, topic in (("pred", "obstacle_tracks"), ("shared", "shared_tracks")):
                    self.node.create_subscription(
                        String, f"/{rid}/{topic}",
                        lambda m, k=kind, r=rid: self._on_marker_msg(k, r, m), 1)
        self.world_msg = String(data=json.dumps(self._describe()))
        self.world_pub.publish(self.world_msg)
        self.world_sent_at = time.monotonic()

    def _describe(self) -> dict:
        """/sim/world: the static half — what to draw, and the shapes the
        metrics use. Footprints via simtest.world so both agree exactly."""
        if not self.world:
            return {"world": None, "props": [], "actors": [], "packages": [], "marks": []}
        from simtest import world as wl

        def common(i):
            return {"id": i["id"], "label": i["label"], "shape": i["shape"],
                    "color": list(i["color"]),
                    "height": i.get("height") or (i.get("size") or (0, 0, 1.0))[2]}
        return {
            "world": self.world["name"], "title": self.world["title"],
            "props": [{**common(p), "footprint": wl.prop_footprint(p)}
                      for p in self.world["props"]],
            "actors": [{**common(a), "radius": a.get("radius"),
                        "size": a.get("size"), "footprint": a.get("footprint"),
                        "path": list(a["path"]["waypoints"]),
                        "mode": a["path"]["mode"]} for a in self.world["actors"]],
            # Static facts only: where a package IS lives in /sim/ground_truth.
            "packages": [{"id": p["id"], "label": p["label"], "size": list(p["size"]),
                          "color": list(p["color"]), "magnet_face": p["magnet_face"], "marker": p["marker"],
                          "z": p["z"]} for p in self.world["packages"]],
            "marks": [{"id": m["id"], "label": m["label"], "size": list(m["size"]),
                       "pose": list(m["pose"]), "color": list(m["color"])}
                      for m in self.world["marks"]],
        }

    def _on_cmd(self, msg) -> None:
        try:
            cmd = self._json.loads(msg.data).get("cmd")
        except (ValueError, AttributeError):
            cmd = msg.data.strip()
        if cmd in ("reset", "start", "pause", "restart"):
            self.pending.append(cmd)

    def _on_teleport(self, msg) -> None:
        try:
            t = self._json.loads(msg.data)
            self.teleports.append({"robot": str(t["robot"]), "x": float(t["x"]), "y": float(t["y"]),
                                   "yaw": float(t["yaw"])})
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            emit(f"  bad /sim/teleport {msg.data!r}: {exc}")

    def _teleport(self, t: dict, robots: dict) -> None:
        """Put a robot somewhere else, instantly (operator view's Teleport tool, for
        setting a scene up). The target is in the fused `map` frame, which in the sim
        IS this world frame: nodes/map_merge.py anchors each robot's map at its spawn,
        and the robots spawn at those same poses (checked live 2026-10-24: both robots'
        map pose and /sim/ground_truth agreed to the centimetre). So no offset is taken
        from the robot's own map pose. A first version did that, and a robot not yet
        localized (a secondary robot reads the PRIMARY's pose for its first seconds,
        nodes/map_handoff.py) landed 8.6 m off target.

        Localization needs nothing: odometry is IsaacComputeOdometry on base_link's
        world pose (scripts/_ros2_graphs.py), so the jump shows up as one big odom
        step, RTAB-Map's map->odom correction stays valid, and the robot lands where
        it was dropped. The base is three world-frame joints (root_x, root_y,
        root_z_rotation, see the cmd_vel comment in the step loop): set them and
        zero their velocities, or the drive carries the old motion on."""
        import math

        import numpy as np

        entry = robots.get(t["robot"])
        if entry is None:
            emit(f"  teleport: no robot {t['robot']!r}")
            return
        robot = entry[0]
        q = robot.get_joint_positions()
        sx, sy = self.spawn[t["robot"]][:2]
        wx, wy, wyaw = sx + float(q[0]), sy + float(q[1]), float(q[2])
        tx, ty, tyaw = t["x"], t["y"], t["yaw"]
        # Continuous joint: move by the wrapped difference, never a full turn.
        q2 = wyaw + math.atan2(math.sin(tyaw - wyaw), math.cos(tyaw - wyaw))
        idx = np.array([0, 1, 2])
        robot.set_joint_positions(np.array([tx - sx, ty - sy, q2]), joint_indices=idx)
        robot.set_joint_velocities(np.zeros(3), joint_indices=idx)
        emit(f"  teleport {t['robot']}: world ({wx:.2f}, {wy:.2f}) -> ({tx:.2f}, {ty:.2f}), "
             f"yaw {math.degrees(tyaw):.0f} deg")

    # How long one heartbeat keeps the Sim view rendering. The page re-sends every 2 s;
    # a closed tab or a phone gone to sleep sends nothing, and the camera switches off
    # on its own instead of costing a render product until the run ends.
    VIEW_HOLD_S = 6.0

    def _on_view(self, msg) -> None:
        try:
            d = self._json.loads(msg.data)
        except ValueError:
            d = {"on": msg.data.strip() == "on"}
        if not isinstance(d, dict):
            return
        if "on" in d:
            self.view_until = time.monotonic() + self.VIEW_HOLD_S if d["on"] else 0.0
        try:
            if d.get("reset"):
                self.view_eye, self.view_target, self.view_follow = self.view["eye"], self.view["target"], None
                self.view_dirty = True
            elif "eye" in d and "target" in d:
                eye, target = tuple(float(v) for v in d["eye"]), tuple(float(v) for v in d["target"])
                if len(eye) == 3 and len(target) == 3 and eye != target:
                    self.view_eye, self.view_target, self.view_follow = eye, target, None
                    self.view_dirty = True
            if "follow" in d:
                self.view_follow = str(d["follow"]) if d["follow"] else None
            if "chase" in d:
                # [back, up, ahead] metres for the follow camera; null = the
                # near-overhead default. A chase camera sits low behind the
                # robot and looks past it at what it is driving towards.
                c = d["chase"]
                self.view_chase = tuple(float(v) for v in c) if c and len(c) == 3 else None
        except (TypeError, ValueError) as exc:
            emit(f"  bad /sim/view_cmd {msg.data!r}: {exc}")

    def _view(self) -> None:
        want = time.monotonic() < self.view_until
        if want == self.view_on:
            return
        import omni.graph.core as og

        og.Controller.attribute(self.view_attr).set(want)
        self.view_on = want
        self.view_dirty = True
        emit(f"  sim view {'on' if want else 'off'}")

    def _on_marker_msg(self, kind: str, rid: str, msg) -> None:
        try:
            self.marker_msgs[kind][rid] = (time.monotonic(), self._json.loads(msg.data))
        except ValueError:
            pass

    def _build_markers(self) -> dict:
        import omni.usd
        from pxr import Gf, UsdGeom

        from build_warehouse import _author_cylinder, _bind, _make_color_material

        stage = omni.usd.get_context().get_stage()
        for scope in (WORLD_ROOT, f"{WORLD_ROOT}/Looks", f"{WORLD_ROOT}/markers"):
            UsdGeom.Scope.Define(stage, scope)
        ops = {}
        for kind, (count, radius, rgb) in MARKERS.items():
            mat = _make_color_material(stage, f"{WORLD_ROOT}/Looks/marker_{kind}", rgb)
            ops[kind] = []
            for i in range(count):
                path = f"{WORLD_ROOT}/markers/{kind}_{i}"
                xf = UsdGeom.Xform.Define(stage, path)
                xf.ClearXformOpOrder()
                op = xf.AddTranslateOp()
                op.Set(Gf.Vec3d(0.0, 0.0, MARKER_PARKED_Z))
                _bind(_author_cylinder(stage, f"{path}/geom", radius, MARKER_THICK_M,
                                       (0.0, 0.0, MARKER_THICK_M / 2.0), collider=False), mat)
                ops[kind].append(op)
        emit(f"  sim view markers: {', '.join(f'{len(v)} {k}' for k, v in ops.items())}")
        return ops

    def _update_markers(self) -> None:
        """What the robots BELIEVE, drawn on the floor while the Sim view is watched: a
        trail of dots along each moving track's predicted path (the tracker's own
        constant-velocity prediction, /<id>/obstacle_tracks), and a disc where a robot
        has been TOLD an obstacle is by a peer (/<id>/shared_tracks, issue #62). Both
        are otherwise invisible in a clip: the robot just slows, with nothing in frame
        to say why. Drawn from the live topics, so a clip shows what was computed, not
        what the world file scripted.

        Only while watched, and parked under the floor otherwise, so an unrecorded run
        never has them in a robot's own camera. Flat (2 cm), so even while watched they
        sit inside the depth pipeline's floor band and are not obstacles.

        Frames: a track is in <id>/odom, whose origin is the robot's spawn pose with no
        rotation (the base is three world-frame joints from there), so adding the spawn
        xy puts it in the world; shared tracks are in `map`, which IS the world frame
        (see _teleport)."""
        if not self.view_on:
            if self.markers_shown:
                from pxr import Gf

                for ops in self.marker_ops.values():
                    for op in ops:
                        op.Set(Gf.Vec3d(0.0, 0.0, MARKER_PARKED_Z))
                self.markers_shown = False
            return
        from pxr import Gf

        if self.marker_ops is None:
            self.marker_ops = self._build_markers()
        now = time.monotonic()
        pts: dict = {"pred": [], "shared": []}
        for rid, (at, d) in self.marker_msgs["pred"].items():
            if now - at > MARKER_STALE_S or rid not in self.spawn:
                continue
            sx, sy = self.spawn[rid][:2]
            for ob in d.get("obstacles") or []:
                if not (ob.get("moving") and ob.get("confirmed", True)):
                    continue
                try:
                    (px, py), (vx, vy) = ob["pos_w"], ob["vel"]
                    horizon = float(ob["pred"][-1][0])
                except (KeyError, IndexError, TypeError, ValueError):
                    continue
                n = max(1, int(round(horizon / MARKER_DOT_S)))
                pts["pred"] += [(sx + px + vx * MARKER_DOT_S * k, sy + py + vy * MARKER_DOT_S * k)
                                for k in range(1, n + 1)]
        for rid, (at, d) in self.marker_msgs["shared"].items():
            if now - at > MARKER_STALE_S:
                continue
            for tr in d.get("tracks") or []:
                try:
                    pts["shared"].append((float(tr["p"][0]), float(tr["p"][1])))
                except (KeyError, IndexError, TypeError, ValueError):
                    continue
        for kind, ops in self.marker_ops.items():
            for i, op in enumerate(ops):
                if i < len(pts[kind]):
                    op.Set(Gf.Vec3d(pts[kind][i][0], pts[kind][i][1], 0.0))
                else:
                    op.Set(Gf.Vec3d(0.0, 0.0, MARKER_PARKED_Z))
        self.markers_shown = True

    def _steer_view(self, robots: dict | None) -> None:
        """Every physics step while the Sim view is watched: take camera moves straight
        away (the 10 Hz ground-truth tick is ~3 Hz of wall time at this RTF, which a
        viewer dragging the camera would feel) and keep a followed robot in frame."""
        import math

        import rclpy

        rclpy.spin_once(self.node, timeout_sec=0.001)  # see _start_extra_ros_subscribers
        if self.view_follow and robots and self.view_follow in robots:
            q = robots[self.view_follow][0].get_joint_positions()
            sx, sy = self.spawn[self.view_follow][:2]
            x, y, yaw = sx + float(q[0]), sy + float(q[1]), float(q[2])
            back, up, ahead = self.view_chase or (
                SIM_VIEW_FOLLOW_BACK_M, SIM_VIEW_FOLLOW_UP_M, SIM_VIEW_FOLLOW_AHEAD_M)
            target_z = 0.0
            if self.view_chase:
                # A low camera swings with every wiggle of the robot's heading:
                # ease the heading it rides on (about 0.5 s at 60 steps/s).
                if self.chase_yaw is None:
                    self.chase_yaw = yaw
                self.chase_yaw += 0.03 * math.atan2(math.sin(yaw - self.chase_yaw),
                                                    math.cos(yaw - self.chase_yaw))
                yaw, target_z = self.chase_yaw, 0.4
            c, s = math.cos(yaw), math.sin(yaw)
            self.view_eye = (x - back * c, y - back * s, up)
            self.view_target = (x + ahead * c, y + ahead * s, target_z)
            self.view_dirty = True
        if not self.view_dirty:
            return
        from pxr import UsdGeom
        import omni.usd

        prim = omni.usd.get_context().get_stage().GetPrimAtPath(self.view["path"])
        ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
        if ops:
            ops[0].Set(_look_at(self.view_eye, self.view_target))
        self.view_dirty = False

    def _apply(self, cmd: str) -> None:
        if cmd in ("reset", "restart"):
            self.wt = 0.0
            self.held.clear()
            self.blocked.clear()
            self.running = cmd == "restart"
        elif cmd == "start":
            self.running = True
        elif cmd == "pause":
            self.running = False
        emit(f"  world clock: {cmd} -> wt={self.wt:.2f} running={self.running}")

    def _actor_pose(self, actor: dict) -> dict:
        """Where the actor is now: its path at the world clock, less the time
        it has spent waiting for a robot; standing still while it waits."""
        from simtest import world as wl

        p = wl.pose_at(actor["path"], self.wt - self.held.get(actor["id"], 0.0))
        if actor["id"] in self.blocked:
            p = {**p, "vx": 0.0, "vy": 0.0, "moving": False}
        return p

    def step(self, sim_t: float, robots: dict | None = None) -> None:
        """Every physics step: advance the clock, move the actors, steer the Sim view."""
        if self.view_on:
            self._steer_view(robots)
        if self.running and self.last_sim is not None:
            dt = max(0.0, sim_t - self.last_sim)
            self.wt += dt
            for aid in self.blocked:
                self.held[aid] = self.held.get(aid, 0.0) + dt
        self.last_sim = sim_t
        if self.magnet_rt is not None and robots:
            self.magnet_rt.step(robots)
        if not self.actor_ops:
            return
        import math

        from pxr import Gf
        from simtest import world as wl

        walk_dt = max(0.0, self.wt - self.walk_wt)
        self.walk_wt = self.wt
        for actor in self.world["actors"]:
            p = self._actor_pose(actor)
            t_op, r_op = self.actor_ops[actor["id"]]
            # z: an actor that falls (path.drop_m), 0 for everything else.
            t_op.Set(Gf.Vec3d(p["x"], p["y"], p.get("z", 0.0)))
            r_op.Set(Gf.Vec3f(0.0, 0.0, math.degrees(p["yaw"])))
            walker = WALKERS.get(actor["id"])
            if walker is not None:
                _pose_walker(walker, walk_dt, p["moving"])

    def tick(self, sim_t: float, robots: dict) -> None:
        """Every GROUND_TRUTH_EVERY steps: take commands, publish ground truth."""
        import math

        import rclpy

        rclpy.spin_once(self.node, timeout_sec=0.001)  # see _start_extra_ros_subscribers
        while self.pending:
            self._apply(self.pending.pop(0))
        while self.teleports:
            self._teleport(self.teleports.pop(0), robots)
        if self.view_attr:
            self._view()
            self._update_markers()
        out = {"t": round(sim_t, 4), "wt": round(self.wt, 4), "running": self.running,
               "world": self.world["name"] if self.world else None,
               "robots": {}, "actors": {}}
        if self.view:
            # Where the Sim view's camera is, so the page's orbit controls start from it.
            out["view"] = {"on": self.view_on, "follow": self.view_follow,
                           "eye": [round(v, 3) for v in self.view_eye],
                           "target": [round(v, 3) for v in self.view_target]}
        for name, (robot, *_rest) in robots.items():
            q = robot.get_joint_positions()
            sx, sy = self.spawn[name][:2]
            # root_z_rotation is a continuous joint: wrap, or a robot that has
            # turned twice reports yaw 12.6 (seen live as 4.22, 2026-10-21).
            yaw = math.atan2(math.sin(float(q[2])), math.cos(float(q[2])))
            out["robots"][name] = {"x": round(sx + float(q[0]), 4),
                                   "y": round(sy + float(q[1]), 4),
                                   "yaw": round(yaw, 4)}
            if name == "robot_0" and self.head_indices is not None:
                # Where the head IS, for the operator view's readout; the only robot with
                # a head_cmd subscriber.
                pan_i, tilt_i = self.head_indices
                out["head"] = {name: {"pan": round(float(q[pan_i]), 4), "tilt": round(float(q[tilt_i]), 4)}}
                # The arm's measured joints: what the pick controller checks a move against.
                out["arm"] = {name: [round(float(q[i]), 4) for i in self.arm_indices]}
        if self.world:
            from simtest import world as wl

            for actor in self.world["actors"]:
                if actor["gives_way"]:
                    free = wl.pose_at(actor["path"], self.wt - self.held.get(actor["id"], 0.0))
                    if wl.blocked_by(actor, free, out["robots"].values()):
                        self.blocked.add(actor["id"])
                    else:
                        self.blocked.discard(actor["id"])
                p = self._actor_pose(actor)
                out["actors"][actor["id"]] = {k: (round(v, 4) if isinstance(v, float) else v)
                                              for k, v in p.items()}
            if self.world["packages"]:
                if self.magnet_rt is not None:
                    out["packages"], out["magnet"] = self.magnet_rt.truth()
                else:       # no magnet (robot_0 not spawned): they simply stay put
                    out["packages"] = {p["id"]: {"x": p["pose"][0], "y": p["pose"][1],
                                                 "z": p["z"], "yaw": p["pose"][2],
                                                 "held_by": None}
                                       for p in self.world["packages"]}
        self.gt_pub.publish(self._String(data=self._json.dumps(out)))
        # Latched is not enough for the dashboard: rosbridge picks a
        # subscription's QoS when the FIRST browser subscribes, and the console
        # is normally up before the sim, so with no publisher yet it falls back
        # to VOLATILE and never sees a once-at-startup message. The overlay
        # then had live ground truth but no layout and drew nothing (found
        # 2026-10-22). Wall clock, so a slow sim doesn't stretch the wait.
        if time.monotonic() - self.world_sent_at >= WORLD_REPUBLISH_S:
            self.world_pub.publish(self.world_msg)
            self.world_sent_at = time.monotonic()

    def close(self) -> None:
        self.node.destroy_node()


def main() -> int:
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction

    sys.path.insert(0, str(SCRIPTS_DIR))
    from _ros2_graphs import build_chase_camera_graph, build_robot_graphs, build_view_camera_graph

    emit(f"spawn_warehouse | GPU: {gpu_name()}")
    emit(f"  scene={args.scene}  robots={args.robots}")
    emit(f"  headless={args.headless}  drive={args.drive}")
    emit(f"  duration={'forever' if args.forever else args.duration}")
    emit(f"  render_every={args.render_every} (physics 60Hz -> "
         f"{60.0 / args.render_every:.0f}Hz render/OnPlaybackTick)")
    emit(f"  lite_render={args.lite_render}")

    d435, mpu = _load_sensor_configs()
    if args.half_res_cams:
        d435 = dict(d435, width=d435["width"] // 2, height=d435["height"] // 2)
    emit(f"  d435: {d435['width']}x{d435['height']}@{d435['fps']}Hz")
    emit(f"  mpu6050: {mpu['publish_rate_hz']}Hz publish, mount={mpu['mount_offset_m']}")

    xlerobot_usd = _ensure_xlerobot_usd()
    emit(f"  xlerobot_usd={xlerobot_usd}")

    # Pick the warehouse + matching spawn-point table for the chosen scene.
    if args.warehouse_url:
        warehouse_ref = args.warehouse_url
        spawn_positions = _load_spawn_positions("nvidia")
        emit(f"  warehouse_ref={warehouse_ref} (override)")
    elif args.scene == "nvidia":
        warehouse_ref = _resolve_nvidia_warehouse()
        spawn_positions = _load_spawn_positions("nvidia")
    else:
        warehouse_ref = str(_ensure_warehouse_usd())
        spawn_positions = _load_spawn_positions("primitive")
        emit(f"  warehouse_ref={warehouse_ref}")

    # Spawn only the first `--robots` entries (single-robot teleop saves VRAM).
    spawn_positions = dict(list(spawn_positions.items())[: args.robots])

    World.clear_instance()
    omni.usd.get_context().new_stage()
    world = World(stage_units_in_meters=1.0)

    add_reference_to_stage(usd_path=warehouse_ref, prim_path="/World/Warehouse")

    robots: dict[str, tuple] = {}
    for name, pos in spawn_positions.items():
        robot, cam, cam_path, imu_path = _spawn_robot(
            world, name, pos, xlerobot_usd, d435, mpu
        )
        robots[name] = (robot, cam, cam_path, imu_path)
        if name == "robot_0":
            _fit_magnet_effector(f"/World/{name}")
        emit(f"  spawned {name} at {pos}, cam={cam_path}, imu={imu_path}")

    # 3rd-person chase camera for the first N robots (configs/robots.yaml
    # order). Kept out of the `robots` dict tuple — that shape is unpacked at
    # several call sites already and a 5th element would need touching all of
    # them. A real GPU cost (a second render product per robot, on top of its
    # own head camera). --no-chase-cam is shorthand for N=0; default N is
    # every spawned robot. Fleet runs usually want N=1: the dashboard only
    # shows ROBOT_ID's chase feed, so robot_1's chase cam is pure waste.
    if args.no_chase_cam:
        n_chase = 0
    elif args.chase_cam_robots is None:
        n_chase = len(robots)
    else:
        n_chase = max(0, min(args.chase_cam_robots, len(robots)))
    chase_names = list(robots)[:n_chase]
    chase_cams: dict[str, tuple] = {}  # name -> (Camera, prim_path)
    if not chase_names:
        reason = "--no-chase-cam" if args.no_chase_cam else f"--chase-cam-robots {n_chase}"
        emit(f"  chase_cam SKIPPED ({reason})")
    else:
        for name in chase_names:
            cam, cam_path = _spawn_chase_camera(f"/World/{name}", d435)
            chase_cams[name] = (cam, cam_path)
            emit(f"  chase_cam spawned for {name} at {cam_path}")
        skipped = [n for n in robots if n not in chase_cams]
        if skipped:
            emit(f"  chase_cam skipped for {', '.join(skipped)} (--chase-cam-robots {n_chase})")

    world.reset()

    # Camera.initialize() must come after world.reset() so the underlying
    # render product is bindable.
    for name, (_, cam, _, _) in robots.items():
        cam.initialize()
        _orient_camera_to_ros(cam)
    for name, (cam, _) in chase_cams.items():
        cam.initialize()
        _orient_chase_camera(cam)

    # IMU mount is authored relative to base_link from the MPU config, so the
    # base_link -> imu_link transform is exactly (offset, rotation). wxyz -> ijkr.
    imu_wxyz = [float(v) for v in mpu["mount_rotation_wxyz"]]
    base_to_imu = (
        tuple(float(v) for v in mpu["mount_offset_m"]),
        (imu_wxyz[1], imu_wxyz[2], imu_wxyz[3], imu_wxyz[0]),
    )

    # Build per-robot graphs.
    stage = omni.usd.get_context().get_stage()
    for name, (_, _, cam_path, imu_path) in robots.items():
        # TF for the frame the images are stamped with must be the ROS-optical
        # parent prim (head_camera_rgb_optical_frame), NOT the cam prim inside
        # it: _orient_camera_to_ros gives the cam prim an extra 180°-about-X so
        # its USD axes (-Z fwd, +Y up) render correctly, but depth consumers
        # (RTAB-Map) reproject assuming ROS optical axes (+Z fwd, +Y down).
        # Publishing the cam prim's pose here baked that 180° flip into TF and
        # mirrored the whole SLAM cloud about the camera's horizontal plane —
        # floor became a ceiling slab at z≈2.4, walls hung downward.
        optical_path = cam_path.rsplit("/", 1)[0]
        base_to_camera = _base_to_prim_transform(
            stage, f"/World/{name}/base_link", optical_path
        )
        emit(f"  {name} base->optical t={base_to_camera[0]} q={base_to_camera[1]}")
        CAMERA_ZERO[name] = base_to_camera
        build_robot_graphs(
            robot_prim_path=f"/World/{name}",
            chassis_subpath="base_link",
            camera_prim_path=cam_path,
            namespace=name,
            imu_prim_path=imu_path,
            rgb_resolution=(d435["width"], d435["height"]),
            base_to_camera=base_to_camera,
            base_to_imu=base_to_imu,
            instance_seg_topic="camera/instance_seg" if args.instance_seg else None,
        )
        emit(f"  graphs built for {name}")

    for name, (_, cam_path) in chase_cams.items():
        build_chase_camera_graph(
            graph_path=f"/World/{name}/ChaseCameraGraph",
            camera_prim_path=cam_path,
            namespace=name,
            rgb_topic="camera/chase/rgb",
            depth_topic="camera/chase/depth",
            camera_info_topic="camera/chase/camera_info",
            width=d435["width"],
            height=d435["height"],
            frame_id=f"{name}/chase_camera_optical",
        )
        emit(f"  chase_cam graph built (/{name}/camera/chase/*)")

    # The operator view's Sim view: one camera on the whole floor, built DISABLED
    # (build_view_camera_graph) and switched by _WorldRuntime on /sim/view_cmd.
    sim_view = None
    if args.sim_view:
        try:
            sim_view = _spawn_sim_view(args.scene, build_view_camera_graph, WORLD and WORLD["view"])
        except Exception as exc:  # cosmetic: never fail a run over it
            emit(f"  sim view camera skipped: {exc}")

    # robot_0's plain rclpy subscribers: pick_cmd (the magnet on/off) and head_cmd; see
    # _start_extra_ros_subscribers. The magnet itself is _magnet_runtime.MagnetRuntime, built below once
    # the world's packages exist.
    extra_ros_node, pick_cmd_state, head_cmd_state = None, None, None
    if "robot_0" in robots:
        extra_ros_node, pick_cmd_state, head_cmd_state = _start_extra_ros_subscribers("robot_0")
        emit("  pick_cmd/head_cmd rclpy subscriber started")
        if WORLD and WORLD["head"]:
            head_cmd_state.update(WORLD["head"])
            emit(f"  head starts at {WORLD['head']} (the world's head:)")

        # The magnet's link has never been confirmed against a live session (nor was the
        # gripper tip it replaces). The TCP is computed from the joint positions, not read
        # from this prim, so a miss here does not stop it working, but a world with
        # packages cross-checks the two on the first step (MagnetRuntime), and the real
        # link names stay in the log forever.
        tcp_path = f"/World/robot_0/{ARM_TCP_LINK}"
        if stage.GetPrimAtPath(tcp_path).IsValid():
            emit(f"  arm tcp link OK: {tcp_path}")
        else:
            names = [p.GetName() for p in stage.GetPrimAtPath("/World/robot_0").GetChildren()]
            emit(f"  WARNING: arm link {tcp_path} NOT FOUND (the magnet's FK does not need it, "
                 f"but the FK-vs-USD cross-check will be skipped). "
                 f"/World/robot_0 children: {names}")

    actor_ops, package_ops = {}, {}
    if WORLD is not None:
        emit(f"  world={WORLD['name']}: {len(WORLD['props'])} prop(s), "
             f"{len(WORLD['actors'])} actor(s), {len(WORLD['packages'])} package(s), "
             f"autostart={WORLD['autostart']}")
        actor_ops, package_ops = _spawn_world(stage, WORLD)
    world_rt = _WorldRuntime(WORLD, actor_ops, spawn_positions, sim_view)
    if package_ops:
        if pick_cmd_state is None:
            emit("  WARNING: the world has packages but robot_0 is not spawned: no magnet, "
                 "they stay where they are")
        else:
            from _magnet_runtime import MagnetRuntime

            world_rt.magnet_rt = MagnetRuntime(
                stage, WORLD, package_ops, pick_cmd_state, "robot_0", spawn_positions["robot_0"],
                emit=emit, arm_link=ARM_TCP_LINK, arm_joints=ARM_JOINT_NAMES)
            emit(f"  magnet effector up: {world_rt.magnet_rt.describe()}")
    emit("  /sim/ground_truth + /sim/world publishers started")

    # Global /clock publisher so external ROS 2 nodes can `use_sim_time:=true`.
    # Bridges sim time → /clock at every playback tick.
    import omni.graph.core as og  # noqa: E402

    og.Controller.edit(
        {"graph_path": "/World/ClockGraph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ],
        },
    )
    emit("  /clock publisher built")

    # Let the bridge finish registering OG node types — first edit can race.
    for _ in range(3):
        simulation_app.update()

    # OnPlaybackTick fires only when the timeline is playing.
    omni.timeline.get_timeline_interface().play()
    emit("  timeline.play()")

    # Cache DOF counts post-reset.
    dof_counts = {name: len(robot.dof_names) for name, (robot, _, _, _) in robots.items()}
    emit(f"  dof_counts={dof_counts}")
    arm_joint_indices = None
    head_joint_indices = None
    if "robot_0" in robots:
        dof_names = robots["robot_0"][0].dof_names
        emit(f"  robot_0 dof_names={dof_names}")
        arm_joint_indices = _dof_indices(dof_names, ARM_JOINT_NAMES)
        head_joint_indices = _dof_indices(dof_names, HEAD_JOINT_NAMES)
        emit(f"  arm_joint_indices={arm_joint_indices} head_joint_indices={head_joint_indices}")

    world_rt.head_indices, world_rt.arm_indices = head_joint_indices, arm_joint_indices
    head_tf = _HeadTf(CAMERA_ZERO["robot_0"]) if extra_ros_node is not None and "robot_0" in CAMERA_ZERO else None

    dt = 1.0 / 60.0
    n_steps = None if args.forever else int(args.duration / dt)
    step = 0
    while simulation_app.is_running():
        if n_steps is not None and step >= n_steps:
            break
        if extra_ros_node is not None:
            import rclpy

            # Spin BEFORE applying head_cmd this tick, not after — the
            # previous ordering (spin at the bottom of the loop) meant
            # every apply used the PREVIOUS tick's state, a permanent
            # one-tick lag. Also: timeout_sec=0.0 is a known rclpy/rmw
            # flakiness trap — a literal zero can skip actually polling
            # the middleware depending on the executor, so pending
            # messages don't reliably get processed. A tiny positive
            # timeout reliably triggers the check; see
            # reference_isaac_sim_quirks.md-style caveats elsewhere in
            # this file for the same "verify against a live session"
            # lesson.
            rclpy.spin_once(extra_ros_node, timeout_sec=0.001)
        for name, (robot, _, _, _) in robots.items():
            v = _drive_velocities(name, args.drive, dof_counts[name])
            if args.drive == "cmd_vel":
                lin, ang = _read_cmd_vel(name)
                # cmd_vel is BODY-frame (ROS convention), but root_x/root_y are
                # WORLD-frame prismatic joints: they sit BEFORE root_z_rotation in
                # the kinematic chain (root -> x -> y -> yaw -> base_link), so a raw
                # lin[0] drives along world +x regardless of heading — "forward"
                # ignores which way the robot faces. Rotate the body command into
                # the world frame by the current yaw (== root_z_rotation position,
                # DOF idx 2, the only rotation in the base chain) before applying.
                # Fixes manual teleop AND Nav2, which also emits body-frame cmd_vel.
                yaw = float(robot.get_joint_positions()[2])
                cos_y, sin_y = np.cos(yaw), np.sin(yaw)
                v[0] = cos_y * lin[0] - sin_y * lin[1]  # world vx -> root_x_axis_joint
                v[1] = sin_y * lin[0] + cos_y * lin[1]  # world vy -> root_y_axis_joint
                v[2] = ang[2]                           # yaw rate -> root_z_rotation_joint
            robot.apply_action(ArticulationAction(joint_velocities=v))
            # Arm/head joints are position-driven (physics_overrides/xlerobot.json),
            # so velocity commands above are no-ops for them; a second,
            # joint_indices-scoped action carries scripted_pick.py's targets.
            # joint_indices are looked up from the live dof_names, not
            # hardcoded — see _dof_indices' docstring for why.
            if name == "robot_0":
                arm_positions = _read_arm_cmd(name)
                if arm_positions is not None:
                    robot.apply_action(
                        ArticulationAction(
                            joint_positions=arm_positions,
                            joint_indices=np.array(arm_joint_indices),
                        )
                    )
                if extra_ros_node is not None:
                    pan_lo, pan_hi = HEAD_JOINT_LIMITS["head_pan_joint"]
                    tilt_lo, tilt_hi = HEAD_JOINT_LIMITS["head_tilt_joint"]
                    head_positions = np.array([
                        float(np.clip(head_cmd_state["pan"], pan_lo, pan_hi)),
                        float(np.clip(head_cmd_state["tilt"], tilt_lo, tilt_hi)),
                    ])
                    robot.apply_action(
                        ArticulationAction(
                            joint_positions=head_positions,
                            joint_indices=np.array(head_joint_indices),
                        )
                    )
                    if head_tf is not None:
                        q_head = robot.get_joint_positions()[head_joint_indices]
                        head_tf.update(float(q_head[0]), float(q_head[1]))
        # (The magnet is stepped inside world_rt.step below: it needs the arm's pose AFTER
        # the commands above landed, and the packages moved before the frame is rendered.)
        # Physics every step, pixels only every --render-every steps (default
        # 1 = every step, the original behaviour). Rendering is ~85% of the
        # per-step cost here — physics alone benches at 1.20x real time versus
        # 0.33x with the cameras on — but decimating it is NOT the way to buy
        # that back; see --render-every's help. What this gates that isn't
        # obvious: the OnPlaybackTick graphs (/clock, odom, TF, cmd_vel)
        # evaluate on app update, not on the physics step, so a large N stops
        # publishing time itself.
        # Actors move BEFORE the step so the frame rendered below already has
        # them at this step's pose. world.current_time is the same clock
        # /clock publishes (IsaacReadSimulationTime), so ground-truth stamps
        # line up with every other sim-time message.
        world_rt.step(world.current_time, robots)
        world.step(render=(step % args.render_every == 0))
        step += 1
        if step % GROUND_TRUTH_EVERY == 0:
            world_rt.tick(world.current_time, robots)
        if step % 60 == 0:
            elapsed = step * dt
            pose = " ".join(
                f"{n} x={robots[n][0].get_joint_positions()[0]:+.3f} "
                f"yaw={robots[n][0].get_joint_positions()[2]:+.3f}"
                for n in robots
            )
            debug_line = f"  t={elapsed:5.1f}s  {pose}"
            if head_cmd_state is not None:
                qpos = robots["robot_0"][0].get_joint_positions()
                pan_i, tilt_i = head_joint_indices
                debug_line += (
                    f"  head_cmd_state={head_cmd_state}"
                    f" actual[pan,tilt]=({qpos[pan_i]:+.3f},{qpos[tilt_i]:+.3f})"
                )
            emit(debug_line)

    if extra_ros_node is not None:
        extra_ros_node.destroy_node()  # not rclpy.shutdown() — Isaac's own bridge may share the context
    world_rt.close()

    emit(f"spawn_warehouse: ran {step} steps ({step * dt:.1f} sim seconds)")
    emit("spawn_warehouse: OK")
    return 0


try:
    rc = main()
except Exception as e:
    print(f"ERROR: {type(e).__name__}: {e}", file=sys.stderr)
    import traceback

    traceback.print_exc()
    rc = 1
finally:
    if not args.forever:
        cancel_timeout()
    simulation_app.close()

sys.exit(rc)
