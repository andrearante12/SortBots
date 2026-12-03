#!/usr/bin/env python3
"""GPU visual odometry (NVIDIA cuVSLAM, RGB-D mode) for nodes/gpu_odometry.py, on the Jetson HOST.

rgbd_odometry was the biggest single CPU user on the Orin Nano after RTAB-Map's mapping
(~60% of a core at only ~3 Hz, 2026-10-02), and with Nav2 and the person detector beside it
the Orin ran out of CPU (load 15-18 on 6 cores, Nav2 missing its control rate, 2026-11-30).
cuVSLAM tracks on the GPU. It ships for JetPack 6 only as a py3.10 wheel against the host's
CUDA 12.6, and the robot's ROS stack is a Jazzy container (py3.12, no CUDA in it), so it runs
here, the same split as scripts/dynamic_seg_server.py: the node keeps ROS (topics, TF, the
pause/resume/reset services), this keeps the GPU.

Frames cross by shared memory, not the socket: the container shares the host's /dev/shm
(--ipc host, scripts/jetson.sh), so the node writes each rgb + depth pair into a file there
and sends a ~200-byte header; 1.6 MB of pixels per frame at 15 Hz never goes through a
socket. Arrays inline in the message still work (the offline tests, a client without the
shared /dev/shm). Requests are synchronous, so one buffer is enough: the node never writes
a frame before the previous one's reply.

    scripts/jetson.sh vo start       # how it is normally run (host, background)
    python3 scripts/cuvslam_server.py [--port 7312]

Needs the cuvslam wheel; jetson.sh installs it into models/.cuvslam on first start. One
tracker per connection (the node is the only client): a reconnecting node starts fresh.
"""
from __future__ import annotations

import argparse
import socketserver
import sys
import threading
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "nodes"))
from dynamic_segment import recv_msg, send_msg  # noqa: E402

SHM_PREFIX = "/dev/shm/sortbots_vo_"  # the only files a request may name


def brown_from_ros(model: str, d) -> tuple[str, list[float]]:
    """ROS camera_info distortion -> cuVSLAM's. plumb_bob is (k1, k2, p1, p2, k3); cuVSLAM's
    Brown is (k1, k2, k3, p1, p2). All zeros (the D435's colour stream usually reports none)
    is a plain pinhole, which skips cuVSLAM's undistortion."""
    d = [float(x) for x in (d or [])]
    if not any(d):
        return "pinhole", []
    if model not in ("plumb_bob", "rational_polynomial") or len(d) < 5:
        raise ValueError(f"unsupported distortion {model!r} {d}")
    k1, k2, p1, p2, k3 = d[:5]
    return "brown", [k1, k2, k3, p1, p2]


def make_cuvslam_tracker(cam: dict):
    """A cuVSLAM RGB-D tracker for one camera, which is also the rig: poses come back as
    world_from_camera (OpenCV optical axes), world = the camera at the first tracked frame."""
    import cuvslam
    c = cuvslam.Camera()
    c.size = (int(cam["width"]), int(cam["height"]))
    c.focal = (float(cam["fx"]), float(cam["fy"]))
    c.principal = (float(cam["cx"]), float(cam["cy"]))
    model, params = brown_from_ros(cam.get("distortion_model", ""), cam.get("d"))
    c.distortion = (cuvslam.Distortion(cuvslam.Distortion.Model.Brown, params) if model == "brown"
                    else cuvslam.Distortion(cuvslam.Distortion.Model.Pinhole))
    rgbd = cuvslam.Tracker.OdometryRGBDSettings(
        depth_scale_factor=float(cam.get("depth_scale", 1000.0)),  # 16UC1 mm: 1000 units per metre
        depth_camera_id=0, enable_depth_stereo_tracking=False)
    cfg = cuvslam.Tracker.OdometryConfig(
        odometry_mode=cuvslam.Tracker.OdometryMode.RGBD, rgbd_settings=rgbd,
        async_sba=True,
        # observation/landmark export is for visualisers and SLAM; odometry alone doesn't need it
        enable_observations_export=False, enable_landmarks_export=False,
        # the D435 runs at 15 Hz and a loaded host can drop frames: a 1 s gap is still tracked
        max_frame_delta_s=1.0)
    return CuvslamTracker(cuvslam.Tracker(cuvslam.Rig([c]), cfg))


class CuvslamTracker:
    def __init__(self, t):
        self.t = t

    def track(self, t_ns: int, rgb: np.ndarray, depth: np.ndarray):
        """-> [x, y, z, qx, qy, qz, qw] world_from_camera, or None when tracking failed."""
        est, _ = self.t.track(int(t_ns), images=[rgb], depths=[depth])
        p = est.world_from_rig
        if p is None:
            return None
        return [float(v) for v in p.pose.translation] + [float(v) for v in p.pose.rotation]


def shm_arrays(spec: dict) -> dict:
    """The rgb/depth arrays a request left in shared memory, as read-only views."""
    path = str(spec.get("path", ""))
    # a path under our prefix only, and no way back out of /dev/shm
    if not path.startswith(SHM_PREFIX) or "/" in path[len("/dev/shm/"):] or ".." in path:
        raise ValueError(f"bad shm path {path!r}")
    buf = np.memmap(path, dtype=np.uint8, mode="r")
    out = {}
    for name in ("rgb", "depth"):
        off, dt, shape = spec[name]
        dtype = np.dtype(dt)
        n = int(np.prod(shape)) * dtype.itemsize
        if off < 0 or off + n > buf.size:
            raise ValueError(f"{name} outside the shm buffer")
        out[name] = np.frombuffer(buf, dtype=dtype, count=n // dtype.itemsize, offset=off).reshape(shape)
    return out


class Stats:
    def __init__(self):
        self.lock = threading.Lock()
        self.ms: list[float] = []
        self.lost = 0

    def add(self, ms: float, ok: bool):
        with self.lock:
            self.ms.append(ms)
            self.lost += 0 if ok else 1

    def take(self):
        with self.lock:
            ms, lost, self.ms, self.lost = self.ms, self.lost, [], 0
        return ms, lost


def make_handler(factory, stats: Stats, gpu: threading.Lock):
    class Handler(socketserver.BaseRequestHandler):
        def handle(self):
            print(f"[vo-server] client {self.client_address[0]}:{self.client_address[1]}", flush=True)
            cam, tracker = None, None
            while True:
                try:
                    header, arrays = recv_msg(self.request)
                except (ConnectionError, OSError):
                    return
                try:
                    op = header.get("op")
                    if op in ("open", "reset"):
                        cam = header.get("camera", cam) if op == "open" else cam
                        if cam is None:
                            raise ValueError("reset before open")
                        t0 = time.perf_counter()
                        with gpu:
                            tracker = factory(cam)
                        ms = (time.perf_counter() - t0) * 1e3
                        print(f"[vo-server] {op}: {cam['width']}x{cam['height']} tracker in {ms:.0f} ms", flush=True)
                        send_msg(self.request, {"ok": True, "ms": round(ms, 1)})
                    elif op == "track":
                        if tracker is None:
                            raise ValueError("track before open")
                        a = shm_arrays(header["shm"]) if header.get("shm") else arrays
                        t0 = time.perf_counter()
                        with gpu:
                            pose = tracker.track(int(header["t_ns"]), a["rgb"], a["depth"])
                        ms = (time.perf_counter() - t0) * 1e3
                        stats.add(ms, pose is not None)
                        send_msg(self.request, {"pose": pose, "ms": round(ms, 2)})
                    else:
                        send_msg(self.request, {"error": f"unknown op {op!r}"})
                except Exception as e:  # noqa: BLE001 - every failure goes back to the node as words
                    send_msg(self.request, {"error": f"{type(e).__name__}: {e}"})
    return Handler


def report(stats: Stats, every_s: float) -> None:
    while True:
        time.sleep(every_s)
        ms, lost = stats.take()
        if ms:
            ms.sort()
            print(f"[vo-server] {len(ms)} frames ({len(ms) / every_s:.1f} Hz), track median "
                  f"{ms[len(ms) // 2]:.1f} ms, p95 {ms[int(len(ms) * 0.95)]:.1f} ms, lost {lost}", flush=True)


def serve(host: str, port: int, factory=make_cuvslam_tracker, report_s: float = 30.0):
    stats, gpu = Stats(), threading.Lock()
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer((host, port), make_handler(factory, stats, gpu))
    srv.daemon_threads = True
    if report_s > 0:
        threading.Thread(target=report, args=(stats, report_s), daemon=True).start()
    return srv


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1", help="localhost only: the node is on this machine")
    ap.add_argument("--port", type=int, default=7312)
    ap.add_argument("--report-s", type=float, default=30.0, help="timing line this often (0 = never)")
    a = ap.parse_args(argv)
    import cuvslam  # fail here, at start, not on the node's first open
    cuvslam.warm_up_gpu()
    srv = serve(a.host, a.port, report_s=a.report_s)
    print(f"[vo-server] cuvslam {cuvslam.get_version()} on {a.host}:{a.port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
