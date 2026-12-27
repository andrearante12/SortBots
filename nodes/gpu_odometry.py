#!/usr/bin/env python3
"""Visual odometry on the Jetson's GPU: rgbd_odometry's drop-in, tracked by cuVSLAM.

rgbd_odometry (RTAB-Map's, CPU) cost ~60% of an Orin core at only ~3 Hz (2026-10-02), and next
to RTAB-Map, Nav2 and the person detector it was part of the CPU that ran out (load 15-18 on
6 cores, Nav2 missing its control rate, 2026-11-30). cuVSLAM tracks on the GPU, but it only
ships for JetPack 6 as a host py3.10 wheel, so the tracking runs in scripts/cuvslam_server.py
on the host (scripts/jetson.sh vo start) and this node keeps the ROS half in the container:

    /<id>/camera/{rgb,depth,camera_info} ─► this node ── /dev/shm ──► cuvslam_server (GPU)
                                               │ ◄── world_from_camera ──┘
                                               ├─► /<id>/odom, TF <id>/odom -> base_link
                                               └─► (wheel guess) TF <id>/odom -> <id>/wheel_odom

Everything that talked to rgbd_odometry still works: the same topic and TF, the same
`/<id>/rgbd_odometry/{pause,resume,reset}_odom` services (arm_driver pauses it while the head
turns, the map actions reset it), and a covariance of 9999 on /odom when tracking is lost
(arm_driver reads covariance[0] >= 1 as "no pose"). What it doesn't publish is odom_info, so
the operator view's feature overlay is empty with this backend.

The camera is on a pan/tilt head, so base_link -> camera moves. cuVSLAM tracks the camera;
the base is the camera pose composed with that frame's head TF (base_from_camera at the
image stamp), so a head sweep over still wheels is a rotating camera on a still base, not a
base that turns. Each time the tracker (re)starts (first frame, lost, resumed after a pause)
its world is re-anchored so odom continues from where the base was: with the wheel guess
(--wheel-guess), the last correction carried by the wheels' motion since; without, the last
pose. odom therefore never jumps on a restart, unlike rgbd_odometry's reset-to-identity.

    python3 nodes/gpu_odometry.py --robot-id robot_0 [--wheel-guess] [--planar]
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dynamic_segment import recv_msg, send_msg  # noqa: E402

LOST_COV = 9999.0      # rgbd_odometry's "no pose" value; arm_driver tests covariance[0] >= 1
POSE_COV = 1e-3        # placeholder on a tracked pose (nothing reads it as more than "tracked")
SHM_DIR = "/dev/shm"


# ---------------------------------------------------------------------------- poses (4x4)

def mat(t, q) -> np.ndarray:
    """4x4 from translation (x, y, z) and quaternion (x, y, z, w)."""
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [float(v) for v in t]
    return T


def quat(T: np.ndarray) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a 4x4's rotation (Shepperd's method: stable at every angle)."""
    R = T[:3, :3]
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)
    return q if q[3] >= 0 else tuple(-v for v in q)


def yaw(T: np.ndarray) -> float:
    return math.atan2(T[1, 0], T[0, 0])


def planar(T: np.ndarray) -> np.ndarray:
    """x, y and yaw only: a robot on its own wheels moves in the floor's plane (rgbd_odometry's
    Reg/Force3DoF; the 6-DoF estimate had base_link 11 cm under the floor, 2026-11-29)."""
    c, s = math.cos(yaw(T)), math.sin(yaw(T))
    P = np.eye(4)
    P[:2, :2] = [[c, -s], [s, c]]
    P[:2, 3] = T[:2, 3]
    return P


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


class VoState:
    """The odometry bookkeeping, free of ROS and of the tracker (tests/gpu_odometry_test.py).

    T_O_B: odom <- base_link, what is published. T_W_C: cuVSLAM's world <- camera. T_B_C: the
    head's base_link <- camera at the frame's stamp. T_WO_B: wheel_odom <- base_link (the
    wheels), None without the wheel guess. With it, `correction` is odom <- wheel_odom, the TF
    published above the wheels, held while odometry is paused or lost."""

    def __init__(self, use_planar: bool = False):
        self.planar = use_planar
        self.T_O_W = None             # None: the next tracked frame re-anchors
        self.last = np.eye(4)         # last published odom <- base_link
        self.correction = np.eye(4)   # odom <- wheel_odom

    def estimate(self, T_WO_B=None) -> np.ndarray:
        """Where the base is without a tracked frame: the held correction over the wheels, or
        (no wheels) the last pose, right for a base that isn't moving."""
        return self.correction @ T_WO_B if T_WO_B is not None else self.last

    def track(self, T_W_C, T_B_C, T_WO_B=None) -> np.ndarray:
        if self.T_O_W is None:
            A = self.estimate(T_WO_B)
            if self.planar:
                A = planar(A)
            # odom <- world such that this frame's base lands exactly on A
            self.T_O_W = A @ T_B_C @ inv(T_W_C)
        T = self.T_O_W @ T_W_C @ inv(T_B_C)
        if self.planar:
            T = planar(T)
        self.last = T
        if T_WO_B is not None:
            self.correction = T @ inv(T_WO_B)
        return T

    def restart(self) -> None:
        """The tracker starts again (lost, or resumed after a pause): re-anchor on its first frame."""
        self.T_O_W = None

    def reset(self, T_WO_B=None) -> None:
        """reset_odom: the base is at the odom origin from here on."""
        self.last = np.eye(4)
        self.correction = inv(T_WO_B) if T_WO_B is not None else np.eye(4)
        self.T_O_W = None


def body_twist(T0: np.ndarray, T1: np.ndarray, dt: float) -> tuple[float, float, float]:
    """(vx, vy, wz) in the base frame between two planar-ish poses dt apart."""
    if dt <= 0:
        return 0.0, 0.0, 0.0
    D = inv(T0) @ T1
    return D[0, 3] / dt, D[1, 3] / dt, yaw(D) / dt


# ---------------------------------------------------------------------------- server client

class ShmFrame:
    """One rgb + depth buffer in /dev/shm the server maps (scripts/cuvslam_server.py). Requests
    are synchronous, so a single buffer is reused for every frame."""

    def __init__(self, robot_id: str):
        self.path = os.path.join(SHM_DIR, f"sortbots_vo_{robot_id}_{os.getpid()}")
        self.buf = None

    def write(self, rgb: np.ndarray, depth: np.ndarray) -> dict:
        n_rgb = rgb.nbytes
        size = n_rgb + depth.nbytes
        if self.buf is None or self.buf.size != size:
            with open(self.path, "wb") as f:
                f.truncate(size)
            self.buf = np.memmap(self.path, dtype=np.uint8, mode="r+", shape=(size,))
        self.buf[:n_rgb] = rgb.reshape(-1).view(np.uint8)
        self.buf[n_rgb:] = depth.reshape(-1).view(np.uint8)
        return {"path": self.path,
                "rgb": [0, rgb.dtype.str, list(rgb.shape)],
                "depth": [n_rgb, depth.dtype.str, list(depth.shape)]}

    def close(self) -> None:
        self.buf = None
        try:
            os.unlink(self.path)
        except OSError:
            pass


class VoClient:
    def __init__(self, robot_id: str, host: str = "127.0.0.1", port: int = 7312,
                 timeout_s: float = 10.0, use_shm: bool = True):
        try:
            self.sock = socket.create_connection((host, int(port)), timeout=timeout_s)
        except OSError as e:
            raise RuntimeError(f"no cuvslam_server at {host}:{port} ({e}): start it on the Jetson host "
                               "with scripts/jetson.sh vo start") from e
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.shm = ShmFrame(robot_id) if use_shm else None

    def _call(self, header: dict, arrays: dict | None = None) -> dict:
        send_msg(self.sock, header, arrays)
        reply, _ = recv_msg(self.sock)
        if "error" in reply:
            raise RuntimeError(f"cuvslam_server: {reply['error']}")
        return reply

    def open(self, camera: dict) -> dict:
        return self._call({"op": "open", "camera": camera})

    def reset(self) -> dict:
        return self._call({"op": "reset"})

    def track(self, t_ns: int, rgb: np.ndarray, depth: np.ndarray):
        """-> (world_from_camera 4x4 or None when lost, server ms)."""
        if self.shm is not None:
            r = self._call({"op": "track", "t_ns": int(t_ns), "shm": self.shm.write(rgb, depth)})
        else:
            r = self._call({"op": "track", "t_ns": int(t_ns)}, {"rgb": rgb, "depth": depth})
        p = r.get("pose")
        return (mat(p[:3], p[3:]) if p else None), r.get("ms")

    def close(self) -> None:
        if self.shm is not None:
            self.shm.close()
        self.sock.close()


def camera_from_info(info) -> dict:
    return {"width": int(info.width), "height": int(info.height),
            "fx": float(info.k[0]), "fy": float(info.k[4]), "cx": float(info.k[2]), "cy": float(info.k[5]),
            "distortion_model": info.distortion_model, "d": [float(x) for x in info.d],
            "depth_scale": 1000.0}


def image_array(msg) -> np.ndarray:
    """rgb8/bgr8 -> HxWx3 uint8, 16UC1 -> HxW uint16 (mm), 32FC1 (m) -> uint16 mm."""
    enc = msg.encoding.lower()
    if enc in ("rgb8", "bgr8"):
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    if enc in ("mono8", "8uc1"):
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
    if enc in ("16uc1", "mono16"):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
    if enc == "32fc1":
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        return np.nan_to_num(d * 1000.0, nan=0.0, posinf=0.0, neginf=0.0).astype(np.uint16)
    raise ValueError(f"unsupported image encoding {msg.encoding!r}")


# ---------------------------------------------------------------------------- ROS node

def run_node(a) -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener

    rclpy.init()
    rid = a.robot_id
    node = rclpy.create_node("gpu_odometry", namespace=rid)
    log = node.get_logger()
    odom_frame, base_frame, wheel_frame = f"{rid}/odom", f"{rid}/base_link", f"{rid}/wheel_odom"

    tf_buf = Buffer()
    # its own thread: the lookups below wait for a head TF that lags the image, and a listener
    # fed by this node's executor could never fill while the callback blocks on it.
    # And its own NODE (None makes one), or the thread does nothing (2026-12-07): rclpy moves
    # a node to whichever executor added it last, so rclpy.spin(node) below took this node
    # back from the listener's thread, and /tf was served by the same single thread as the
    # images, one message per wait. Once a frame's lookups timed out (2 x tf_wait_s), /tf
    # fell behind and later frames timed out too: on the robot frames took 132 ms instead of
    # 12, odometry ran at 7 Hz and reached Nav2 ~260 ms after its image, and the collision
    # monitor, which wants odom -> base_link under 0.3 s old, stopped the base ~60% of an
    # explore run (recording nav_20261207_200901_explore_stopstart).
    tf_listener = TransformListener(tf_buf, None, spin_thread=True)  # noqa: F841 - kept alive
    tf_pub = TransformBroadcaster(node)
    odom_pub = node.create_publisher(Odometry, f"/{rid}/odom", 10)

    st = VoState(use_planar=a.planar)
    s = {"client": None, "cam": None, "info": None, "rgb": None, "depth": None, "paused": False,
         "restart": False, "reset": False, "prev": None, "n": 0, "lost": 0, "ms": [], "busy_ms": [],
         "warned": set(), "next_connect": 0.0}

    def warn_once(key, text):
        if key not in s["warned"]:
            s["warned"].add(key)
            log.warning(text)

    def lookup(target, source, stamp):
        """target <- source at the image stamp; the newest one if the stamp isn't covered yet
        (a head TF a servo-read behind the image), None if there is none at all."""
        try:
            t = tf_buf.lookup_transform(target, source, stamp, timeout=Duration(seconds=a.tf_wait_s))
        except Exception:  # noqa: BLE001 - tf2's exception zoo: try the newest instead
            try:
                t = tf_buf.lookup_transform(target, source, Time())
            except Exception:  # noqa: BLE001
                return None
        tr, q = t.transform.translation, t.transform.rotation
        return mat((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))

    def publish(stamp, T, lost: bool, twist=(0.0, 0.0, 0.0), T_WO_B=None):
        x, y, z = T[:3, 3]
        qx, qy, qz, qw = quat(T)
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, odom_frame, base_frame
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = x, y, z
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        cov = LOST_COV if lost else POSE_COV
        m.pose.covariance = [cov if i % 7 == 0 else 0.0 for i in range(36)]
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = twist
        odom_pub.publish(m)
        # The TF goes out lost or not: held, it keeps the tree whole for Nav2 (rgbd_odometry
        # stopped publishing it, and a stale odom edge read as a lost transform).
        t = TransformStamped()
        t.header.stamp, t.header.frame_id = stamp, odom_frame
        if T_WO_B is not None:
            t.child_frame_id, C = wheel_frame, st.correction
        else:
            t.child_frame_id, C = base_frame, T
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = C[:3, 3]
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = quat(C)
        tf_pub.sendTransform(t)

    def ensure_client():
        if s["client"] is not None:
            return True
        if s["info"] is None or time.monotonic() < s["next_connect"]:
            return False
        try:
            c = VoClient(rid, a.host, a.port, use_shm=not a.no_shm)
            s["cam"] = camera_from_info(s["info"])
            r = c.open(s["cam"])
            s["client"] = c
            st.restart()
            log.info(f"cuvslam_server {a.host}:{a.port}: tracker for {s['cam']['width']}x{s['cam']['height']} "
                     f"in {r.get('ms')} ms" + (" (shared memory)" if not a.no_shm else ""))
            return True
        except Exception as e:  # noqa: BLE001
            s["next_connect"] = time.monotonic() + 5.0
            warn_once(f"connect:{e}", f"{e} (retrying every 5 s)")
            return False

    def drop_client(why):
        log.warning(f"cuvslam_server: {why}; reconnecting")
        try:
            s["client"].close()
        except Exception:  # noqa: BLE001
            pass
        s["client"], s["next_connect"] = None, time.monotonic() + 1.0

    def on_pair(rgb_msg, depth_msg):
        t0 = time.perf_counter()
        stamp = rgb_msg.header.stamp
        when = Time.from_msg(stamp)
        T_WO_B = lookup(wheel_frame, base_frame, when) if a.wheel_guess else None
        if a.wheel_guess and T_WO_B is None:
            warn_once("wheels", f"no TF {wheel_frame} <- {base_frame} yet (base_driver --odom-tf)")
            return
        if s["reset"]:
            st.reset(T_WO_B)
            s["reset"], s["restart"] = False, True
        if s["paused"]:
            publish(stamp, st.estimate(T_WO_B), lost=False, T_WO_B=T_WO_B)
            return
        if not ensure_client():
            publish(stamp, st.estimate(T_WO_B), lost=True, T_WO_B=T_WO_B)
            return
        T_B_C = lookup(base_frame, rgb_msg.header.frame_id, when)
        if T_B_C is None:
            warn_once("cam_tf", f"no TF {base_frame} <- {rgb_msg.header.frame_id} yet")
            return
        try:
            if s["restart"]:
                s["client"].reset()
                st.restart()
                s["restart"] = False
            T_W_C, ms = s["client"].track(stamp.sec * 1_000_000_000 + stamp.nanosec,
                                          image_array(rgb_msg), image_array(depth_msg))
        except (OSError, ConnectionError, RuntimeError) as e:
            drop_client(e)
            return
        if T_W_C is None:
            # Lost. The next frame starts a fresh tracker anchored where the base is believed
            # to be (rgbd_odometry's Odom/ResetCountdown 1, but without the jump to identity).
            s["lost"] += 1
            s["restart"] = True
            publish(stamp, st.estimate(T_WO_B), lost=True, T_WO_B=T_WO_B)
            return
        T = st.track(T_W_C, T_B_C, T_WO_B)
        t_s = stamp.sec + stamp.nanosec * 1e-9
        twist = body_twist(s["prev"][1], T, t_s - s["prev"][0]) if s["prev"] else (0.0, 0.0, 0.0)
        s["prev"] = (t_s, T)
        publish(stamp, T, lost=False, twist=twist, T_WO_B=T_WO_B)
        s["n"] += 1
        s["ms"].append(ms or 0.0)
        s["busy_ms"].append((time.perf_counter() - t0) * 1e3)

    def pair_up():
        r, d = s["rgb"], s["depth"]
        if r is None or d is None or r.header.stamp != d.header.stamp:
            return
        s["rgb"] = s["depth"] = None
        on_pair(r, d)

    def on_rgb(m):
        s["rgb"] = m
        pair_up()

    def on_depth(m):
        s["depth"] = m
        pair_up()

    # Best effort, depth 1: always the newest frame. A deeper queue only makes the tracker
    # work through stale frames when it falls behind, and odometry answers late. (The D435
    # stamps colour and aligned depth identically, so pairs match on the exact stamp.)
    qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Image, f"/{rid}/camera/rgb", on_rgb, qos)
    node.create_subscription(Image, f"/{rid}/camera/depth", on_depth, qos)
    node.create_subscription(CameraInfo, f"/{rid}/camera/camera_info",
                             lambda m: s.__setitem__("info", m), qos)

    def srv(name, fn):
        def cb(_req, resp):
            fn()
            return resp
        # rgbd_odometry's service names, so arm_driver and the map actions find them unchanged
        node.create_service(Empty, f"/{rid}/rgbd_odometry/{name}", cb)

    def pause():
        if not s["paused"]:
            log.info("paused")
        s["paused"] = True

    def resume():
        if s["paused"]:
            log.info("resumed: a fresh tracker, anchored where the base is")
            s["restart"] = True
        s["paused"] = False

    def reset():
        log.info("reset_odom: odom restarts at the base")
        s["reset"] = True

    srv("pause_odom", pause)
    srv("resume_odom", resume)
    srv("reset_odom", reset)

    def report():
        ms, busy = sorted(s["ms"]), sorted(s["busy_ms"])
        if ms:
            log.info(f"{len(ms) / a.report_s:.1f} Hz, gpu track median {ms[len(ms) // 2]:.1f} ms, "
                     f"frame median {busy[len(busy) // 2]:.1f} ms, lost {s['lost']}")
        s["ms"], s["busy_ms"], s["lost"] = [], [], 0

    if a.report_s > 0:
        from rclpy.clock import Clock, ClockType
        # steady: a report period must not stretch with use_sim_time (CLAUDE.md)
        node.create_timer(a.report_s, report, clock=Clock(clock_type=ClockType.STEADY_TIME))
    log.info(f"gpu_odometry: /{rid}/camera/{{rgb,depth}} -> /{rid}/odom, TF {odom_frame} -> "
             f"{wheel_frame if a.wheel_guess else base_frame}" + (", planar" if a.planar else ""))
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # the launch's SIGINT: rclpy has already shut down, a traceback here is only noise
    finally:
        if s["client"] is not None:
            s["client"].close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-id", default="robot_0")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=7312)
    ap.add_argument("--wheel-guess", action="store_true",
                    help="base_driver's <id>/wheel_odom -> base_link TF carries the base while paused or "
                         "lost, and this publishes <id>/odom -> <id>/wheel_odom above it")
    ap.add_argument("--planar", action="store_true", help="x, y, yaw only (a robot on its own wheels)")
    ap.add_argument("--no-shm", action="store_true", help="send pixels over the socket, not /dev/shm")
    ap.add_argument("--tf-wait-s", type=float, default=0.05,
                    help="how long to wait for the head TF at an image's stamp before taking the newest")
    ap.add_argument("--report-s", type=float, default=30.0)
    ap.add_argument("--ros-args", nargs=argparse.REMAINDER, help=argparse.SUPPRESS)
    run_node(ap.parse_args(argv))


if __name__ == "__main__":
    main()
