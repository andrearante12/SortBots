#!/usr/bin/env python3
"""Estimated depth from the support robot's one colour camera, for RTAB-Map's grid
(configs/mono_depth.yaml; prototype 2026-12-04).

    python3 nodes/mono_depth.py --robot-id robot_1

/<id>/camera/rgb/compressed (nodes/csi_camera.py) -> Depth Anything V2 Small, metric indoor,
on the host's TensorRT (scripts/dynamic_seg_server.py, engine `mono_depth`) -> scaled and
range-clipped -> /<id>/camera/depth (32FC1, metres, 0 = no depth), stamped and framed exactly
like the rgb frame it came from, so RTAB-Map pairs them as it pairs the D435's.

What it is for, and what it isn't:
- The robot's MOTION comes from the wheels and the gyro (nodes/ugv_base.py), never from this
  depth: visual odometry on estimated depth drifts. This only paints the occupancy grid and
  backs RTAB-Map's loop-closure geometry.
- The network's metres are right in shape and roughly in scale. Scale is corrected per frame
  from the floor (scale_mode: floor): the camera is at a known height, so the floor's apparent
  height below it says how far off the network is. Range is clipped to max_range_m, past
  which the error is larger than the grid's cells.
- /<id>/mono_depth/status (JSON): the scale in use, whether the floor was seen, fps, latency.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
MEAN = np.array([0.485, 0.456, 0.406], np.float32)   # ImageNet, what Depth Anything expects
STD = np.array([0.229, 0.224, 0.225], np.float32)
RETRY_S = 2.0


def load_config(path: Path = REPO / "configs" / "mono_depth.yaml") -> dict:
    import yaml
    return yaml.safe_load(Path(path).read_text())


def nominal_intrinsics(w: int = 640, h: int = 480, fx: float = 532.0) -> np.ndarray:
    """csi_camera.py's nominal pinhole: only a fallback until the camera is calibrated."""
    return np.array([[fx, 0.0, w / 2], [0.0, fx, h / 2], [0.0, 0.0, 1.0]])


def load_intrinsics(path: Path | None) -> tuple[np.ndarray, bool]:
    """(K at 640x480, calibrated?) from scripts/calibrate_camera.py's YAML (the ROS
    camera_info layout); the nominal K when there is no file yet."""
    if path is None or not Path(path).is_file():
        return nominal_intrinsics(), False
    import yaml
    d = yaml.safe_load(Path(path).read_text())
    return np.array(d["camera_matrix"]["data"], float).reshape(3, 3), True


def scale_intrinsics(K: np.ndarray, sx: float, sy: float) -> np.ndarray:
    K2 = K.copy()
    K2[0, :] *= sx
    K2[1, :] *= sy
    return K2


def preprocess(rgb: np.ndarray, w: int, h: int) -> np.ndarray:
    """uint8 RGB HxWx3 -> float32 [1, 3, h, w], ImageNet-normalised."""
    import cv2
    x = cv2.resize(rgb, (w, h), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
    x = (x - MEAN) / STD
    return np.ascontiguousarray(x.transpose(2, 0, 1)[None])


def down_vector(pitch_rad: float) -> np.ndarray:
    """Gravity's direction in the camera's OPTICAL frame (x right, y down, z forward) for a
    camera pitched down by pitch_rad: level = +y; tilted down, forward picks up some of it."""
    return np.array([0.0, math.cos(pitch_rad), math.sin(pitch_rad)])


def floor_scale(depth: np.ndarray, K: np.ndarray, cam_height: float, pitch_rad: float,
                band=(0.65, 0.95), max_spread: float = 0.25) -> tuple[float | None, float]:
    """(true/predicted scale or None, spread) from the floor rows of one depth image.

    Every pixel in the band is back-projected (depth is along the optical axis, z) and its
    height below the camera taken along gravity. If the band is floor, those heights are all
    cam_height in truth and cam_height/scale in the network's units, so their median gives
    the scale. A band that isn't mostly floor (a wall close in front, a box) shows as a wide
    spread of heights, and is refused rather than trusted.
    """
    h, w = depth.shape
    r0, r1 = int(band[0] * h), max(int(band[0] * h) + 1, int(band[1] * h))
    z = depth[r0:r1].astype(np.float64)
    v, u = np.mgrid[r0:r1, 0:w]
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    d = down_vector(pitch_rad)
    t = x * d[0] + y * d[1] + z * d[2]
    t = t[(z > 0) & np.isfinite(t) & (t > 0)]
    if t.size < 50:
        return None, float("inf")
    med = float(np.median(t))
    spread = float(np.median(np.abs(t - med)) / med)
    if spread > max_spread:
        return None, spread
    return cam_height / med, spread


class ScaleTracker:
    """The scale in use: EMA of accepted floor estimates, the last good one when the floor
    isn't seen, 1.0 before the first."""

    def __init__(self, alpha: float = 0.2, limits=(0.3, 3.0)):
        self.alpha, self.lo, self.hi = float(alpha), float(limits[0]), float(limits[1])
        self.value, self.seen = 1.0, False

    def update(self, estimate: float | None) -> float:
        if estimate is not None and self.lo <= estimate <= self.hi:
            self.value = estimate if not self.seen else self.value + self.alpha * (estimate - self.value)
            self.seen = True
        return self.value


def finish_depth(depth: np.ndarray, scale: float, out_w: int, out_h: int,
                 min_range: float, max_range: float) -> np.ndarray:
    """Scaled, resized to the rgb frame, out-of-range set to 0 (RTAB-Map's 'no depth')."""
    import cv2
    d = cv2.resize((depth * scale).astype(np.float32), (out_w, out_h), interpolation=cv2.INTER_LINEAR)
    d[(d < min_range) | (d > max_range) | ~np.isfinite(d)] = 0.0
    return d


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot-id", default="robot_1")
    p.add_argument("--config", type=Path, default=REPO / "configs" / "mono_depth.yaml")
    args = p.parse_args(argv)
    cfg = load_config(args.config)

    import cv2
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    sys.path.insert(0, str(REPO / "nodes"))
    from dynamic_segment import RemoteSession

    rclpy.init()
    node = rclpy.create_node(f"mono_depth_{args.robot_id}")
    log = node.get_logger()
    base = f"/{args.robot_id}/camera"
    pub = node.create_publisher(Image, f"{base}/depth", qos_profile_sensor_data)
    status_pub = node.create_publisher(String, f"/{args.robot_id}/mono_depth/status", 10)

    W, H = int(cfg["input_w"]), int(cfg["input_h"])
    cal = cfg.get("calibration")
    K640, calibrated = load_intrinsics(REPO / cal if cal else None)
    if not calibrated:
        log.warning("no camera calibration yet: floor scale uses nominal intrinsics "
                    "(scripts/calibrate_camera.py)")
    mount = cfg["mount"]
    pitch = math.radians(float(mount["pitch_deg"]))
    tracker = ScaleTracker(cfg.get("scale_smoothing", 0.2), cfg.get("scale_limits", (0.3, 3.0)))
    mode = cfg.get("scale_mode", "floor")
    latest = {"msg": None, "done": None}
    lock = threading.Lock()
    stats = {"n": 0, "t0": time.monotonic(), "lat_ms": 0.0, "spread": None, "floor": False}
    session = {"s": None, "next": 0.0}

    def on_rgb(msg):
        with lock:
            latest["msg"] = msg

    node.create_subscription(CompressedImage, f"{base}/rgb/compressed", on_rgb, qos_profile_sensor_data)

    def tick():
        with lock:
            msg = latest["msg"]
        if msg is None or msg is latest["done"]:
            return
        if session["s"] is None:
            if time.monotonic() < session["next"]:
                return
            try:
                session["s"] = RemoteSession(cfg["model"], port=int(cfg.get("server_port", 7311)))
                log.info(f"depth engine '{cfg['model']}' open on the host's server")
            except RuntimeError as e:
                session["next"] = time.monotonic() + RETRY_S
                log.warning(f"{e} (retrying)", throttle_duration_sec=30.0)
                return
        latest["done"] = msg
        t0 = time.monotonic()
        bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        try:
            out = session["s"].run({"pixel_values": preprocess(rgb, W, H)})
        except (RuntimeError, OSError) as e:
            log.warning(f"depth inference failed ({e}); reconnecting")
            session["s"], session["next"] = None, time.monotonic() + RETRY_S
            return
        raw = np.asarray(next(iter(out.values())), np.float32).reshape(H, W)
        oh, ow = bgr.shape[:2]
        if mode == "floor":
            K = scale_intrinsics(K640, W / 640.0, H / 480.0)
            est, spread = floor_scale(raw, K, float(mount["z"]), pitch,
                                      tuple(cfg.get("floor_band", (0.65, 0.95))),
                                      float(cfg.get("floor_max_spread", 0.25)))
            scale = tracker.update(est)
            stats["spread"], stats["floor"] = spread, est is not None
        else:
            scale = float(cfg.get("fixed_scale", 1.0)) if mode == "fixed" else 1.0
        depth = finish_depth(raw, scale, ow, oh, float(cfg["min_range_m"]), float(cfg["max_range_m"]))
        m = Image()
        m.header = msg.header                         # same stamp and frame as the rgb it came from
        m.height, m.width, m.encoding, m.is_bigendian = oh, ow, "32FC1", 0
        m.step, m.data = ow * 4, depth.tobytes()
        pub.publish(m)
        stats["n"] += 1
        stats["lat_ms"] = 0.8 * stats["lat_ms"] + 0.2 * (time.monotonic() - t0) * 1000
        stats["scale"] = scale

    def report():
        dt = time.monotonic() - stats["t0"]
        status_pub.publish(String(data=json.dumps({
            "fps": round(stats["n"] / dt, 1) if dt > 0 else 0.0, "latency_ms": round(stats["lat_ms"]),
            "scale": round(float(stats.get("scale", tracker.value)), 3), "scale_mode": mode,
            "floor_seen": stats["floor"], "floor_spread": None if stats["spread"] in (None, float("inf"))
            else round(stats["spread"], 3), "calibrated": calibrated,
            "engine": session["s"] is not None})))
        stats["n"], stats["t0"] = 0, time.monotonic()

    steady = Clock(clock_type=ClockType.STEADY_TIME)
    node.create_timer(1.0 / float(cfg.get("rate_hz", 5)), tick, clock=steady)
    node.create_timer(2.0, report, clock=steady)
    log.info(f"mono_depth: {base}/rgb/compressed -> {base}/depth ({mode} scale, "
             f"{cfg['min_range_m']}-{cfg['max_range_m']} m)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
