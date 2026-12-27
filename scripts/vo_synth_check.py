#!/usr/bin/env python3
"""Check scripts/cuvslam_server.py end to end without a camera: a rendered RGB-D drive with
known ground truth, through the real server and GPU, scored.

A textured box room is ray-cast at the D435's 848x480 and 15 Hz, from the robot's head camera
(1.17 m up, tilted 15 deg down, panning) while the base drives, turns, and stands still under
a head sweep, the case that made rgbd_odometry wander (arm_driver's vo_should_pause). Frames
go through nodes/gpu_odometry.py's own client and pose bookkeeping (VoClient, VoState), so
what is scored is what the node would publish: base_link in odom.

    PYTHONPATH=models/.cuvslam python3 scripts/vo_synth_check.py   # on the Jetson host,
                                                                   # with jetson.sh vo start

Prints drift and the server's CPU per frame (its process, read from /proc), and exits 1 if
the drift is over --max-drift-pct.

--ros plays the same drive as the robot's topics instead (/<id>/camera/{rgb,depth,camera_info}
and the head's base_link -> optical TF, stamped now, reliable like the D435 driver) and
scores whatever publishes /<id>/odom: nodes/gpu_odometry.py or rgbd_odometry, run beside it
in the robot container. --measure PATTERN adds the CPU of the processes whose command line
has PATTERN, so the two can be compared on the same frames:

    python3 scripts/vo_synth_check.py --ros --measure gpu_odometry.py   # in the container A rendered room is easy for a tracker (sharp texture, no
blur, perfect depth): passing says the plumbing, conventions and GPU work, not how it will
track the warehouse. That needs the D435.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "nodes"))
import gpu_odometry as go  # noqa: E402

W, H = 848, 480
FX = FY = 605.0                     # the D435 colour stream at 848x480 (69 deg HFOV)
CX, CY = W / 2 - 0.5, H / 2 - 0.5
HZ = 15.0
ROOM = (-3.0, 5.0, -3.0, 3.0, 0.0, 2.6)   # x0 x1 y0 y1 z0 z1, metres; the base starts at 0,0
OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)
PX_PER_M = 160


def rz(deg, t=(0, 0, 0)):
    a = math.radians(deg)
    return go.mat(t, (0, 0, math.sin(a / 2), math.cos(a / 2)))


def ry(deg):
    a = math.radians(deg)
    return go.mat((0, 0, 0), (0, math.sin(a / 2), 0, math.cos(a / 2)))


def head(pan_deg: float) -> np.ndarray:
    return rz(pan_deg, (-0.12, 0, 1.17)) @ ry(15.0) @ OPT


TEX_PX = 2048   # 12.8 m at PX_PER_M: no wall repeats its texture. At 1024 the 8 m wall did, and
                # the tracker now and then locked onto the repeat: a lasting 8 deg jump in 1 run of 3


def texture(seed: int, n: int = TEX_PX) -> np.ndarray:
    """Random overlapping rectangles of many grey levels: plenty of corners, like posters,
    shelving and boxes, at a few scales."""
    rng = np.random.default_rng(seed)
    t = np.full((n, n), 128, np.uint8)
    for size in (160, 60, 24):
        for _ in range(int(3 * (n / size) ** 2 / 4)):
            x, y = rng.integers(0, n - size, 2)
            w, h = rng.integers(size // 3, size, 2)
            t[y:y + h, x:x + w] = rng.integers(20, 236)
    return t


TEX = [texture(s) for s in range(6)]


def render(T_O_C: np.ndarray):
    """rgb8 HxWx3 and 16UC1 mm depth of the room from camera pose T_O_C (optical axes)."""
    u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    rays = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones_like(u)], -1)   # z = 1: t is depth
    d = rays @ T_O_C[:3, :3].T
    o = T_O_C[:3, 3]
    t_best = np.full(u.shape, np.inf)
    face = np.zeros(u.shape, np.int8)
    for axis in range(3):
        for side, bound in enumerate(ROOM[2 * axis:2 * axis + 2]):
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (bound - o[axis]) / d[..., axis]
            hit = (t > 0) & (t < t_best)
            t_best = np.where(hit, t, t_best)
            face = np.where(hit, 2 * axis + side, face)
    p = o + d * t_best[..., None]
    img = np.zeros(u.shape, np.uint8)
    for f in range(6):
        m = face == f
        a, b = [k for k in range(3) if k != f // 2]
        iu = ((p[m, a] - ROOM[2 * a]) * PX_PER_M).astype(np.int64).clip(0, TEX_PX - 1)
        iv = ((p[m, b] - ROOM[2 * b]) * PX_PER_M).astype(np.int64).clip(0, TEX_PX - 1)
        img[m] = TEX[f][iv, iu]
    depth = np.clip(t_best * 1000.0, 0, 65535).astype(np.uint16)
    return np.repeat(img[..., None], 3, axis=2), depth


def trajectory(seconds: float):
    """(t, base T_O_B, head pan) at 15 Hz: drive, turn, still base under a head sweep, arc."""
    out, x, y, yaw = [], 0.0, 0.0, 0.0
    dt = 1.0 / HZ
    for i in range(int(seconds * HZ)):
        t = i * dt
        if t < 6:            # forward 0.3 m/s
            vx, w, pan = 0.3, 0.0, 0.0
        elif t < 9:          # turn in place, 30 deg/s
            vx, w, pan = 0.0, math.radians(30), 0.0
        elif t < 15:         # still base, head sweeps +-35 deg (the case that made VO wander)
            vx, w, pan = 0.0, 0.0, 35 * math.sin((t - 9) * 2 * math.pi / 3)
        else:                # arc back
            vx, w, pan = 0.25, math.radians(-20), 0.0
        out.append((t, rz(math.degrees(yaw), (x, y, 0)), pan))
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        yaw += w * dt
    return out


def path_m(traj) -> float:
    return sum(float(np.linalg.norm(b[1][:2, 3] - a[1][:2, 3])) for a, b in zip(traj, traj[1:]))


def score(traj, errs, lost) -> float:
    """Print the drive's errors; -> drift, % of the path."""
    path = path_m(traj)
    if not errs:
        print(f"frames {len(traj)}: NO POSES")
        return float("inf")
    sweep = [e for e in errs if 9 <= e[0] < 15]
    final = errs[-1]
    drift = 100 * final[1] / max(path, 1e-6)
    print(f"frames {len(traj)}, poses {len(errs)}, lost {lost}, path {path:.2f} m")
    print(f"final error {final[1] * 100:.1f} cm / {final[2]:.2f} deg ({drift:.2f}% of path), "
          f"max {max(e[1] for e in errs) * 100:.1f} cm")
    if sweep:
        print(f"head sweep over a still base: base moved {max(e[1] for e in sweep) * 100:.1f} cm, "
              f"{max(e[2] for e in sweep):.2f} deg at most (truth: 0)")
    return drift


def pids_matching(pattern: str) -> list[int]:
    out = []
    for d in Path("/proc").iterdir():
        if d.name.isdigit() and int(d.name) != os.getpid():
            try:
                if pattern in (d / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace"):
                    out.append(int(d.name))
            except OSError:
                pass
    return out


def run_ros(a, traj) -> int:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import TransformBroadcaster

    print(f"rendering {len(traj)} frames at {W}x{H}...", flush=True)
    frames = [render(T @ head(pan)) for _, T, pan in traj]
    frames = [(rgb[..., 0].copy(), depth) for rgb, depth in frames]   # grey: a third of the RAM
    rclpy.init()
    node = rclpy.create_node("vo_synth_check")
    rid, cam_frame = a.robot_id, f"{a.robot_id}/camera_color_optical_frame"
    # reliable, like the D435 driver: rgbd_odometry subscribes reliable and would get nothing
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
    pub_rgb = node.create_publisher(Image, f"/{rid}/camera/rgb", qos)
    pub_depth = node.create_publisher(Image, f"/{rid}/camera/depth", qos)
    pub_info = node.create_publisher(CameraInfo, f"/{rid}/camera/camera_info", qos)
    tf = TransformBroadcaster(node)
    got = {}

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        got[(m.header.stamp.sec, m.header.stamp.nanosec)] = (
            go.mat((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)), m.pose.covariance[0] >= 1.0)
    node.create_subscription(Odometry, f"/{rid}/odom", on_odom, 50)

    def head_tf(stamp, pan):
        T = head(pan)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, f"{rid}/base_link", cam_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = T[:3, 3]
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = go.quat(T)
        tf.sendTransform(t)

    print(f"waiting {a.warmup_s:.0f} s for the odometry under test to subscribe...", flush=True)
    end = time.monotonic() + a.warmup_s
    while time.monotonic() < end:
        head_tf(node.get_clock().now().to_msg(), 0.0)
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f"subscribers: rgb {pub_rgb.get_subscription_count()}, depth {pub_depth.get_subscription_count()}",
          flush=True)
    pids = pids_matching(a.measure) if a.measure else []
    cpu0 = sum(proc_cpu_s(p) for p in pids)
    stamps = []
    t_start = time.monotonic()
    for (t, T_gt, pan), (grey, depth) in zip(traj, frames):
        while time.monotonic() < t_start + t:
            rclpy.spin_once(node, timeout_sec=max(0.0, t_start + t - time.monotonic()))
        stamp = node.get_clock().now().to_msg()
        stamps.append((stamp.sec, stamp.nanosec))
        head_tf(stamp, pan)
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, cam_frame
        info.width, info.height, info.distortion_model = W, H, "plumb_bob"
        info.d = [0.0] * 5
        info.k = [FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [FX, 0.0, CX, 0.0, 0.0, FY, CY, 0.0, 0.0, 0.0, 1.0, 0.0]
        for pub, arr, enc in ((pub_rgb, np.repeat(grey[..., None], 3, axis=2), "rgb8"),
                              (pub_depth, depth, "16UC1")):
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, cam_frame
            m.height, m.width, m.encoding = H, W, enc
            m.step = arr.strides[0]
            m.data = arr.tobytes()
            pub.publish(m)
        pub_info.publish(info)
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    wall = time.monotonic() - t_start
    cpu = sum(proc_cpu_s(p) for p in pids if Path(f"/proc/{p}").exists()) - cpu0

    # odometry starts at its own origin = the base's first pose (identity here, by construction)
    errs, lost = [], 0
    for (t, T_gt, pan), k in zip(traj, stamps):
        if k not in got:
            continue
        T, is_lost = got[k]
        if is_lost:
            lost += 1
            continue
        dyaw = math.degrees(abs((go.yaw(T) - go.yaw(T_gt) + math.pi) % (2 * math.pi) - math.pi))
        errs.append((t, float(np.linalg.norm(T[:2, 3] - T_gt[:2, 3])), dyaw, pan))
    if a.dump:
        Path(a.dump).write_text("t,err_m,err_deg,pan\n" + "".join(",".join(f"{v:.4f}" for v in e) + "\n" for e in errs))
    drift = score(traj, errs, lost)
    print(f"odometry answered {len(errs) + lost} of {len(traj)} frames "
          f"({(len(errs) + lost) / (len(traj) / HZ):.1f} Hz of {HZ:.0f})")
    if pids:
        print(f"CPU of '{a.measure}' ({len(pids)} process(es)): {cpu / wall * 100:.0f}% of one core "
              f"over the {wall:.0f} s run")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if drift <= a.max_drift_pct and lost == 0 else 1


def proc_cpu_s(pid: int) -> float:
    f = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=7312)
    ap.add_argument("--seconds", type=float, default=22.0)
    ap.add_argument("--server-pid", type=int, default=None,
                    help="cuvslam_server's pid for its CPU (default: /tmp/sortbots_vo_server.pid)")
    ap.add_argument("--max-drift-pct", type=float, default=2.0)
    ap.add_argument("--ros", action="store_true", help="play the drive as ROS topics, score /<id>/odom")
    ap.add_argument("--robot-id", default="robot_0")
    ap.add_argument("--measure", default="", help="--ros: CPU of processes whose command line has this")
    ap.add_argument("--warmup-s", type=float, default=8.0)
    ap.add_argument("--dump", default="", help="--ros: write the per-frame errors here (CSV)")
    a = ap.parse_args(argv)
    if a.ros:
        return run_ros(a, trajectory(a.seconds))
    pid = a.server_pid
    if pid is None and Path("/tmp/sortbots_vo_server.pid").is_file():
        pid = int(Path("/tmp/sortbots_vo_server.pid").read_text())

    traj = trajectory(a.seconds)
    print(f"rendering {len(traj)} frames at {W}x{H}...", flush=True)
    frames = [render(T @ head(pan)) for _, T, pan in traj]

    c = go.VoClient("synth", port=a.port)
    c.open({"width": W, "height": H, "fx": FX, "fy": FY, "cx": CX, "cy": CY, "depth_scale": 1000.0})
    st = go.VoState()
    cpu0, wall0 = (proc_cpu_s(pid) if pid else None), time.perf_counter()
    errs, ms, lost = [], [], 0
    t0 = 1_000_000_000
    for i, ((t, T_gt, pan), (rgb, depth)) in enumerate(zip(traj, frames)):
        T_W_C, m = c.track(t0 + int(t * 1e9), rgb, depth)
        ms.append(m)
        if T_W_C is None:
            lost += 1
            st.restart()
            continue
        T = st.track(T_W_C, head(pan))
        dyaw = math.degrees(abs((go.yaw(T) - go.yaw(T_gt) + math.pi) % (2 * math.pi) - math.pi))
        errs.append((t, float(np.linalg.norm(T[:3, 3] - T_gt[:3, 3])), dyaw, pan))
    wall = time.perf_counter() - wall0
    cpu = (proc_cpu_s(pid) - cpu0) if pid else None
    c.close()

    drift = score(traj, errs, lost)
    ms.sort()
    print(f"server track median {ms[len(ms) // 2]:.1f} ms, p95 {ms[int(len(ms) * 0.95)]:.1f} ms "
          f"(sent back to back: {len(traj) / wall:.0f} Hz possible)")
    if cpu is not None:
        print(f"server CPU {cpu / len(traj) * 1e3:.1f} ms per frame = {cpu / len(traj) * HZ * 100:.0f}% "
              f"of one core at the D435's {HZ:.0f} Hz")
    return 0 if drift <= a.max_drift_pct and lost == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
