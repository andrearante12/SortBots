#!/usr/bin/env python3
"""Record a robot run in full detail, then use it offline.

`record` writes ONE self-describing directory:

    <out>/bag/                rosbag2 (mcap, zstd chunks, split every --split-gb): every topic,
                              raw RGB and aligned depth at full rate included; only redundant
                              image transports and the growing map clouds are left out (EXCLUDE)
    <out>/manifest.json       what, when, where: git commit + dirty flag, host and Jetson specs,
                              ROS env and package versions, the D435's serial/firmware/USB link,
                              options, why it stopped, per-topic counts
    <out>/graph_start.json    the ROS graph a few seconds in: every node's parameters, every
    <out>/graph_end.json      topic's publishers/subscribers with their QoS, services
    <out>/system.jsonl        once a second: per-core CPU, the busiest processes (CPU, RSS),
                              memory, temperatures, GPU load, disk free, bag growth
    <out>/configs/ git.diff   the configs/ tree and uncommitted changes as they were
    <out>/jetson_host.json    host-side specs (nvpmodel, L4T, CUDA/TensorRT) from
                              scripts/host_specs.py, when scripts/jetson.sh wrote them
    <out>/tegrastats.log      when started by `scripts/jetson.sh record`, which runs it on the host
    <out>/rtabmap.db          a consistent copy of the run's map database (sqlite backup API)

The offline half needs no robot and no ROS: `info` (counts, rates, gaps, frame pairing),
`export` (TUM RGB-D layout: PNGs, camera.yaml, odometry and head pose per frame; what
scripts/slam_bench/tum_player.py replays), and `replay` (ROS, back into live topics;
--sensors-only feeds just the raw sensors so odometry, SLAM, segmentation and detection
run again on them).

    # on the robot: the operator view's "record bag" box does this for a real run, or
    scripts/jetson.sh record start [NAME]      # ... scripts/jetson.sh record stop
    # by hand, inside the container (scripts/jetson.sh shell):
    python3 scripts/recording.py record --output data/recordings/aisle_run
    # anywhere, offline:
    scripts/recording.py info data/recordings/aisle_run --deep
    scripts/recording.py load data/recordings/before data/recordings/after   # CPU per process
    scripts/recording.py export data/recordings/aisle_run --out /tmp/aisle_tum
    scripts/recording.py replay data/recordings/aisle_run --sensors-only   # ROS sourced

`record` and `replay` run with ROS 2 sourced. `info --deep` and `export` read the bag with
the pure-python `rosbags` package; without it they re-run themselves under
`uv run --with rosbags` when uv is installed.
"""
from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "scripts"))
import host_specs  # noqa: E402

FORMAT = 1
BAG_SUBDIR = "bag"
JETSON_HOST_SPECS = REPO_ROOT / "data" / "host" / "jetson_host.json"
BRINGUP_LOG = Path("/tmp/sortbots_robot_bringup.log")

# Left out of `-a`, and only these: image_transport's compressed/theora/zstd republishes of
# the raw images (pure duplicates, and each costs the publisher an encode), and RTAB-Map's
# accumulated clouds (cloud_map, octomap_*), which grow to tens of MB per message over a
# long run and are rebuilt exactly from rtabmap.db or by replaying the sensors. Everything
# else is in: mapData, the costmaps, /rosout, /parameter_events. --everything drops this.
# Also the depth streams that aren't the one everything consumes (camera/depth, aligned to
# color): the driver's unaligned image_rect_raw, the filter's depth_static and the
# colorized depth_color. Full-size images all three; with them a run was 1.5 GB a minute on
# the Orin (2026-12-04), and each is rebuilt by replaying camera/depth through its node.
EXCLUDE = (r"(.*/(compressed|compressedDepth|theora|zstd|ffmpeg)$)"
           r"|(.*/cloud_map$)|(.*/octomap_[a-z_]+$)"
           r"|(.*/camera/(depth/image_rect_raw|depth_static|depth_color)$)")
NO_IMAGES = r"|(.*/camera/(rgb|depth)$)"

# Raw sensors and what the drivers report: what a replay feeds so the rest of the stack can
# recompute everything downstream of it. /tf is replayed through keep_transform's filter.
SENSOR_SUFFIXES = (
    "camera/rgb", "camera/depth", "camera/camera_info", "camera/extrinsics/depth_to_color",
    "camera_mount", "head_state", "head_cmd", "arm_state", "arm_cmd", "base_status",
    "wheel_odom", "cmd_vel", "cmd_vel_pad", "robot_mode", "robot_mode_cmd", "estop",
    "battery_state", "joint_states",
)
SENSOR_GLOBAL = ("/tf", "/tf_static")
# Frames an odometry or SLAM node publishes (odom -> base_link, map -> odom, the wheel
# guess): dropped from a sensors-only replay so the nodes being re-run own them again.
ODOM_FRAMES = ("map", "odom", "wheel_odom")

# Processes system.jsonl always lists, busy or not; everything else only when it is among
# the busiest. Substrings of /proc/<pid>/cmdline.
WATCH = ("realsense2_camera", "rgbd_odometry", "rtabmap", "gpu_odometry", "cuvslam_server",
         "dynamic_seg", "dynamic_segment", "dynamic_obstacle_filter", "arm_driver",
         "base_driver", "task_manager", "zone_survey", "package_detector", "obstacle_",
         "controller_server", "planner_server", "bt_navigator", "behavior_server",
         "rosbridge", "web_video_server", "serve.py", "ros2 bag", "recording.py", "tegrastats",
         # The rest of the navigation path (2026-12-07): each is small on its own and fell
         # under TOP_N on a busy Orin, so a nav run's samples listed them only now and then
         # and `load` could not total them.
         "smoother_server", "waypoint_follower", "velocity_smoother", "collision_monitor",
         "lifecycle_manager", "component_container", "map_merge", "fleet_tasks", "fleet_radio",
         "explorer.py")
TOP_N = 12

# `load`'s "nav path" subtotal: Nav2's servers and the nodes that feed or drive it
# (process_label names). SLAM, odometry, the camera and the dashboard are not navigation.
NAV_PATH = ("controller_server", "planner_server", "smoother_server", "behavior_server",
            "bt_navigator", "waypoint_follower", "velocity_smoother", "collision_monitor",
            "lifecycle_manager_navigation", "obstacle_cloud.py", "map_merge.py",
            "task_manager.py", "fleet_tasks.py", "explorer.py", "zone_survey.py", "base_driver.py")
# A Nav2 loop that ran late says so in the bringup log; the count is the symptom the CPU
# numbers are there to explain ("Control loop missed its desired rate of 10.0000 Hz").
MISSED_RATE = re.compile(r"\[(\d{9,}\.\d+)\] \[([^\]]+)\]: .*missed its desired rate")

ROS_PACKAGES = ("rclpy", "rosbag2", "rosbag2_storage_mcap", "realsense2_camera", "librealsense2",
                "rtabmap_ros", "rtabmap_odom", "rtabmap_slam", "nav2_bringup", "rosbridge_server",
                "rmw_fastrtps_cpp", "fastrtps", "tf2_ros", "image_transport")


# --------------------------------------------------------------------------- pure helpers

def robot_frame(frame: str) -> str:
    """'robot_0/odom' -> 'odom'."""
    return frame.rsplit("/", 1)[-1]


def keep_transform(parent: str, child: str) -> bool:
    """Whether a sensors-only replay keeps this /tf edge (the head, the camera's frames)."""
    return robot_frame(parent) not in ODOM_FRAMES and robot_frame(child) not in ODOM_FRAMES


def sensor_topics(topics: list[str], robot_id: str) -> list[str]:
    keep = {f"/{robot_id}/{s}" for s in SENSOR_SUFFIXES} | set(SENSOR_GLOBAL)
    return [t for t in topics if t in keep]


def qos_overrides(robot_id: str) -> str:
    """rosbag2 QoS overrides: subscribe to images best effort.

    rosbag2 otherwise matches the publisher, and a RELIABLE image subscriber that falls
    behind throttles the publisher (on Isaac it killed the image writers outright, see
    CLAUDE.md). Best effort means a recorder that can't keep up drops frames, and `info`
    reports them as gaps instead of the camera stalling the live run.
    """
    lines = []
    for s in ("camera/rgb", "camera/depth", "camera/camera_info", "camera/chase/rgb"):
        lines += [f"/{robot_id}/{s}:", "  reliability: best_effort", "  history: keep_last",
                  "  depth: 10"]
    return "\n".join(lines) + "\n"


def bag_record_argv(bag_dir: Path, qos_path: Path, *, compress: bool = True,
                    split_bytes: int = 0, everything: bool = False, images: bool = True,
                    use_sim_time: bool = False, cache_bytes: int = 200_000_000) -> list[str]:
    argv = ["ros2", "bag", "record", "-a", "--output", str(bag_dir), "--storage", "mcap",
            # zstd_fast compresses each mcap chunk (depth shrinks a lot, RGB less) for a
            # fraction of a core; `none` spends no CPU and roughly doubles the write rate.
            "--storage-preset-profile", "zstd_fast" if compress else "none",
            # 200 MB of buffer is ~6 s of RGB-D: rides out an SD card's write stalls.
            "--max-cache-size", str(cache_bytes),
            "--qos-profile-overrides-path", str(qos_path)]
    exclude = "" if everything else EXCLUDE
    if not images:
        exclude = (exclude + NO_IMAGES) if exclude else NO_IMAGES.lstrip("|")
    if exclude:
        argv += ["--exclude-regex", exclude]
    if split_bytes > 0:
        # Split files: a crash or a full disk loses the last split, not the run.
        argv += ["--max-bag-size", str(split_bytes)]
    if use_sim_time:
        argv += ["--use-sim-time"]
    return argv


def topic_stats(times_ns: list[int]) -> dict:
    """Rate and gaps of one topic from its receive times."""
    n = len(times_ns)
    out: dict = {"count": n}
    if n == 0:
        return out
    out["first_s"] = times_ns[0] / 1e9
    out["last_s"] = times_ns[-1] / 1e9
    if n < 2:
        return out
    ts = sorted(times_ns)
    dts = [(b - a) / 1e9 for a, b in zip(ts, ts[1:])]
    span = (ts[-1] - ts[0]) / 1e9
    srt = sorted(dts)
    out["rate_hz"] = (n - 1) / span if span > 0 else None
    out["median_dt_s"] = srt[len(srt) // 2]
    out["p99_dt_s"] = srt[min(len(srt) - 1, int(len(srt) * 0.99))]
    i = max(range(len(dts)), key=dts.__getitem__)
    out["max_gap_s"] = dts[i]
    out["max_gap_at_s"] = (ts[i] - ts[0]) / 1e9
    return out


def gap_warning(name: str, st: dict) -> str | None:
    med, gap = st.get("median_dt_s"), st.get("max_gap_s")
    # Only periodic topics: /rosout and other event streams arrive in bursts (median ~0)
    # or rarely, and a quiet spell there means nothing.
    if not med or not gap or med < 0.002 or (st.get("rate_hz") or 0) < 1.0:
        return None
    # A periodic topic that went quiet for 10 periods and a full second: a stall, a dropped
    # USB link or a recorder that fell behind. Event topics (rare, bursty) trip this too,
    # which is why it is a note and not a failure.
    if gap > max(1.0, 10 * med):
        return f"{name}: {gap:.2f} s gap at +{st['max_gap_at_s']:.1f} s (median period {med * 1000:.0f} ms)"
    return None


def png_bytes(arr, level: int = 1) -> bytes:
    """PNG of an HxWx3 uint8 or HxW uint8/uint16 image, numpy + zlib only (no OpenCV)."""
    import struct
    import zlib

    import numpy as np
    a = np.ascontiguousarray(arr)
    if a.dtype == np.uint8 and a.ndim == 3 and a.shape[2] == 3:
        color, bits = 2, 8
    elif a.dtype == np.uint8 and a.ndim == 2:
        color, bits = 0, 8
    elif a.dtype == np.uint16 and a.ndim == 2:
        color, bits = 0, 16
        a = a.astype(">u2")
    else:
        raise ValueError(f"png_bytes: unsupported image {a.dtype} {a.shape}")
    h, w = a.shape[:2]
    rows = a.reshape(h, -1).view(np.uint8)
    raw = np.zeros((h, rows.shape[1] + 1), np.uint8)  # filter byte 0 (None) per row
    raw[:, 1:] = rows

    def chunk(kind: bytes, data: bytes) -> bytes:
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, bits, color, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw.tobytes(), level))
            + chunk(b"IEND", b""))


def image_array(msg):
    """sensor_msgs/Image -> numpy (HxWx3 uint8 RGB, or HxW uint16 depth in mm)."""
    import numpy as np
    h, w, step, enc = msg.height, msg.width, msg.step, msg.encoding
    buf = np.frombuffer(bytes(msg.data) if not isinstance(msg.data, np.ndarray) else msg.data,
                        np.uint8)
    if enc in ("rgb8", "bgr8", "rgba8", "bgra8"):
        ch = 4 if enc.endswith("a8") else 3
        img = buf.reshape(h, step)[:, :w * ch].reshape(h, w, ch)[:, :, :3]
        return np.ascontiguousarray(img[:, :, ::-1] if enc.startswith("bgr") else img)
    if enc in ("16UC1", "mono16"):
        dt = ">u2" if msg.is_bigendian else "<u2"
        return buf.view(dt).reshape(h, step // 2)[:, :w].astype(np.uint16)
    if enc == "32FC1":  # the sim's depth, metres
        m = buf.view(">f4" if msg.is_bigendian else "<f4").reshape(h, step // 4)[:, :w]
        mm = np.nan_to_num(m * 1000.0, nan=0.0, posinf=0.0, neginf=0.0)
        return np.clip(mm, 0, 65535).astype(np.uint16)
    if enc == "mono8":
        return buf.reshape(h, step)[:, :w].copy()
    raise ValueError(f"unsupported image encoding {enc!r}")


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def quat_to_mat(x: float, y: float, z: float, w: float):
    import numpy as np
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def mat_to_quat(r) -> tuple[float, float, float, float]:
    import math
    t = r[0, 0] + r[1, 1] + r[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: r[k, k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return q[0], q[1], q[2], q[3]


class TfHistory:
    """Just enough of a TF buffer for export: newest edge at or before a time, chained."""

    def __init__(self):
        self.static: dict[str, tuple[str, object]] = {}
        self.dynamic: dict[str, list[tuple[int, str, object]]] = {}
        self._times: dict[str, list[int]] = {}  # sorted stamps per child, rebuilt when stale

    def add(self, t_ns: int, parent: str, child: str, tr, static: bool) -> None:
        import numpy as np
        m = np.eye(4)
        m[:3, :3] = quat_to_mat(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)
        m[:3, 3] = (tr.translation.x, tr.translation.y, tr.translation.z)
        if static:
            self.static[child] = (parent, m)
        else:
            self.dynamic.setdefault(child, []).append((t_ns, parent, m))
            self._times.pop(child, None)

    def edge(self, child: str, t_ns: int):
        if child in self.static:
            return self.static[child]
        hist = self.dynamic.get(child)
        if not hist:
            return None
        times = self._times.get(child)
        if times is None:  # a whole run's head history: bisect, and sort once (receive order
            hist.sort(key=lambda e: e[0])  # isn't always stamp order)
            times = self._times[child] = [e[0] for e in hist]
        i = max(0, bisect.bisect_right(times, t_ns) - 1)
        return hist[i][1], hist[i][2]

    def lookup(self, target: str, source: str, t_ns: int, max_hops: int = 16):
        """T_target_source: source frame expressed in target, or None if not connected."""
        import numpy as np
        m = np.eye(4)
        frame = source
        for _ in range(max_hops):
            if frame == target:
                return m
            e = self.edge(frame, t_ns)
            if e is None:
                return None
            parent, t = e
            m = t @ m
            frame = parent
        return None


def tum_line(t_s: float, m) -> str:
    qx, qy, qz, qw = mat_to_quat(m[:3, :3])
    x, y, z = m[:3, 3]
    return f"{t_s:.6f} {x:.6f} {y:.6f} {z:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}"


def bag_dir_of(path: Path) -> Path:
    path = Path(path)
    return path / BAG_SUBDIR if (path / BAG_SUBDIR / "metadata.yaml").exists() else path


def read_metadata(bag: Path) -> dict:
    import yaml
    with open(bag / "metadata.yaml") as f:
        return yaml.safe_load(f)["rosbag2_bagfile_information"]


def metadata_summary(meta: dict) -> dict:
    dur = meta.get("duration", {}).get("nanoseconds", 0) / 1e9
    topics = {}
    for t in meta.get("topics_with_message_count", []):
        tm = t["topic_metadata"]
        n = int(t["message_count"])
        topics[tm["name"]] = {"type": tm["type"], "count": n,
                              "mean_hz": round(n / dur, 3) if dur > 0 else None}
    return {
        "storage": meta.get("storage_identifier"),
        "duration_s": round(dur, 3),
        "start_unix": meta.get("starting_time", {}).get("nanoseconds_since_epoch", 0) / 1e9,
        "message_count": int(meta.get("message_count", 0)),
        "files": meta.get("relative_file_paths", []),
        "topics": topics,
    }


def robot_id_of(rec: Path, topics: list[str]) -> str:
    try:
        return json.loads((rec / "manifest.json").read_text())["robot_id"]
    except (OSError, ValueError, KeyError):
        pass
    for t in topics:
        m = re.match(r"^/([^/]+)/camera/rgb$", t)
        if m:
            return m.group(1)
    return "robot_0"


def dir_bytes(path: Path) -> int:
    total = 0
    try:
        for e in os.scandir(path):
            if e.is_file(follow_symlinks=False):
                total += e.stat(follow_symlinks=False).st_size
            elif e.is_dir(follow_symlinks=False):
                total += dir_bytes(Path(e.path))
    except OSError:
        pass
    return total


# --------------------------------------------------------------------------- system sampler

class Sampler:
    """One line of system.jsonl per call, from /proc and /sys only (works in the container)."""

    def __init__(self, out_dir: Path, watch=WATCH, top_n: int = TOP_N):
        self.out_dir = out_dir
        self.watch = watch
        self.top_n = top_n
        self.hz = os.sysconf("SC_CLK_TCK")
        self.page = os.sysconf("SC_PAGE_SIZE")
        self.prev_t: float | None = None
        self.prev_cores: dict[str, tuple[int, int]] = {}
        self.prev_pids: dict[int, int] = {}
        self.names: dict[int, tuple[str, str]] = {}
        gpu = [Path("/sys/devices/gpu.0/load"), Path("/sys/devices/platform/gpu.0/load")]
        gpu += sorted(Path("/sys/devices/platform").glob("bus@0/*.gpu/load"))
        gpu += sorted(Path("/sys/devices/platform").glob("*.gpu/load"))
        self.gpu_load = next((p for p in gpu if p.exists()), None)
        self.gpu_freq = next(iter(sorted(Path("/sys/class/devfreq").glob("*gpu*/cur_freq"))), None)
        self.smi = shutil.which("nvidia-smi")
        self.thermal = []
        for z in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
            kind = host_specs.read(z / "type")
            if kind:
                self.thermal.append((kind, z / "temp"))
        self.n = 0
        self.smi_last: dict | None = None

    def _cores(self) -> dict[str, float]:
        out = {}
        for line in (host_specs.read("/proc/stat", 1 << 16) or "").splitlines():
            if not line.startswith("cpu"):
                break
            f = line.split()
            vals = [int(v) for v in f[1:9]]
            idle = vals[3] + vals[4]
            total = sum(vals)
            p = self.prev_cores.get(f[0])
            self.prev_cores[f[0]] = (total, idle)
            if p and total > p[0]:
                out[f[0]] = round(100.0 * (1 - (idle - p[1]) / (total - p[0])), 1)
        return out

    def _name(self, pid: int) -> tuple[str, str]:
        if pid not in self.names:
            try:
                raw = Path(f"/proc/{pid}/cmdline").read_bytes()[:4096]
            except OSError:
                raw = b""
            argv = [a.decode("utf-8", "replace") for a in raw.split(b"\0") if a]
            cmd = " ".join(argv)[:200]
            self.names[pid] = (process_label(argv), cmd)
        return self.names[pid]

    def _procs(self, dt: float) -> list[dict]:
        rows = []
        seen = {}
        for e in os.scandir("/proc"):
            if not e.name.isdigit():
                continue
            pid = int(e.name)
            try:
                with open(f"/proc/{pid}/stat", "rb") as f:
                    s = f.read().decode("utf-8", "replace")
            except OSError:
                continue
            f_ = s[s.rfind(")") + 2:].split()
            ticks = int(f_[11]) + int(f_[12])
            seen[pid] = ticks
            prev = self.prev_pids.get(pid)
            if prev is None or dt <= 0:
                continue
            cpu = 100.0 * (ticks - prev) / self.hz / dt
            rows.append((cpu, pid, int(f_[21]) * self.page))
        self.prev_pids = seen
        self.names = {p: n for p, n in self.names.items() if p in seen}
        rows.sort(reverse=True)
        out = []
        for i, (cpu, pid, rss) in enumerate(rows):
            label, cmd = self._name(pid)
            if (i < self.top_n and cpu >= 0.5) or any(w in cmd for w in self.watch):
                out.append({"pid": pid, "name": label, "cpu": round(cpu, 1),
                            "rss_mb": round(rss / 2**20, 1)})
        return out

    def _gpu(self) -> dict:
        out: dict = {}
        if self.gpu_load:
            v = host_specs.read(self.gpu_load)
            if v and v.isdigit():
                out["load_pct"] = int(v) / 10.0  # Jetson reports per mille
        if self.gpu_freq:
            v = host_specs.read(self.gpu_freq)
            if v and v.isdigit():
                out["freq_mhz"] = int(v) // 1_000_000
        if self.smi and self.n % 5 == 0:  # a desktop GPU; ~50 ms per call, so every 5 s
            s = host_specs.run([self.smi, "--query-gpu=utilization.gpu,memory.used,temperature.gpu,"
                                "power.draw", "--format=csv,noheader,nounits"], timeout=3.0)
            if s:
                f = [x.strip() for x in s.splitlines()[0].split(",")]
                self.smi_last = dict(zip(("util_pct", "mem_mb", "temp_c", "power_w"), f))
        if self.smi_last:
            out["nvidia_smi"] = self.smi_last
        return out

    def sample(self, bag_dir: Path | None = None) -> dict:
        now = time.time()
        dt = (now - self.prev_t) if self.prev_t else 0.0
        self.prev_t = now
        mem = {}
        for line in (host_specs.read("/proc/meminfo") or "").splitlines():
            k, _, v = line.partition(":")
            if k in ("MemTotal", "MemAvailable", "SwapTotal", "SwapFree", "Shmem"):
                mem[k] = int(v.split()[0]) // 1024
        temps = {}
        for kind, path in self.thermal:
            v = host_specs.read(path)
            if v and v.lstrip("-").isdigit():
                temps[kind] = int(v) / 1000.0
        net_rx = net_tx = 0
        for line in (host_specs.read("/proc/net/dev") or "").splitlines()[2:]:
            name, _, rest = line.partition(":")
            if name.strip() != "lo":
                f = rest.split()
                net_rx += int(f[0])
                net_tx += int(f[8])
        try:
            free = shutil.disk_usage(self.out_dir).free
        except OSError:
            free = None
        row = {
            "t": round(now, 3),
            "load": (host_specs.read("/proc/loadavg") or "").split()[:3],
            "cpu": self._cores(),
            "procs": self._procs(dt),
            "mem_mb": mem,
            "temp_c": temps,
            "gpu": self._gpu(),
            "net_bytes": {"rx": net_rx, "tx": net_tx},
            "disk_free_gb": round(free / 1e9, 2) if free is not None else None,
        }
        if bag_dir is not None:
            row["bag_bytes"] = dir_bytes(bag_dir)
        self.n += 1
        return row


def process_label(argv: list[str]) -> str:
    """A readable name: the ROS node name, the script, or the executable."""
    if not argv:
        return "?"
    for a in argv:
        if a.startswith("__node:="):
            return a.split("=", 1)[1]
    # Chrome and friends rewrite argv[0] into their whole command line
    exe = Path(argv[0].split(" ", 1)[0]).name
    if exe.startswith("python") and len(argv) > 1:
        script = next((a for a in argv[1:] if not a.startswith("-")), argv[1])
        if script == "ros2" or script.endswith("/ros2"):
            return "ros2 " + " ".join(argv[2:4])
        return Path(script).name
    if exe == "ros2":
        return "ros2 " + " ".join(argv[1:3])
    return exe


def read_system(rec: Path) -> list[dict]:
    """system.jsonl's rows that carry CPU numbers (the first has none: there is no interval
    before it). A last line cut short by a hard stop is skipped."""
    rows = []
    for line in (rec / "system.jsonl").read_text().splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if row.get("cpu"):
            rows.append(row)
    return rows


def load_summary(rows: list[dict], start_s: float = 0.0, end_s: float = 0.0) -> dict:
    """Mean and peak CPU per process name (% of one core) over system.jsonl rows, between
    start_s and end_s seconds into them (0: to the end). Processes sharing a name are added
    up within a sample. A sample that doesn't list a process counts as 0 for it: exact for
    WATCH's, an undercount of under 0.5% a sample for anything else."""
    if rows:
        t0 = rows[0]["t"]
        rows = [r for r in rows if r["t"] - t0 >= start_s and (not end_s or r["t"] - t0 <= end_s)]
    n = len(rows)
    total: dict[str, float] = {}
    peak: dict[str, float] = {}
    for r in rows:
        per: dict[str, float] = {}
        for p in r.get("procs", []):
            per[p["name"]] = per.get(p["name"], 0.0) + p["cpu"]
        for name, cpu in per.items():
            total[name] = total.get(name, 0.0) + cpu
            peak[name] = max(peak.get(name, 0.0), cpu)
    procs = {name: {"mean": round(total[name] / n, 1), "peak": round(peak[name], 1)} for name in total}
    cores = [sum(v for k, v in r["cpu"].items() if k != "cpu") / 100.0 for r in rows]
    loads = [float(r["load"][0]) for r in rows if r.get("load")]
    return {
        "samples": n,
        "seconds": round(rows[-1]["t"] - rows[0]["t"], 1) if n else 0.0,
        "t0": rows[0]["t"] if n else None, "t1": rows[-1]["t"] if n else None,
        "n_cores": max((len(r["cpu"]) - 1 for r in rows), default=0),
        "cores_busy": round(sum(cores) / n, 2) if n else 0.0,
        "load1": round(sum(loads) / len(loads), 2) if loads else None,
        "nav_path": round(sum(v["mean"] for k, v in procs.items() if k in NAV_PATH), 1),
        "procs": procs,
    }


def missed_rates(log_text: str, t0: float | None = None, t1: float | None = None) -> dict[str, int]:
    """How many times each node logged a loop that missed its rate, between two unix times."""
    out: dict[str, int] = {}
    for m in MISSED_RATE.finditer(log_text):
        t = float(m.group(1))
        if (t0 is None or t >= t0) and (t1 is None or t <= t1):
            out[m.group(2)] = out.get(m.group(2), 0) + 1
    return out


# --------------------------------------------------------------------------- ROS graph

def _qos(q) -> dict:
    def name(v):
        return getattr(v, "name", str(v)).lower()
    out = {"reliability": name(q.reliability), "durability": name(q.durability)}
    # Discovery carries no history/depth for a remote endpoint (it reads 'unknown', 0)
    if name(q.history) not in ("unknown", "system_default") or q.depth:
        out |= {"history": name(q.history), "depth": q.depth}
    if getattr(q, "liveliness", None) is not None:
        out["liveliness"] = name(q.liveliness)
    return out


def _param_value(v):
    t = v.type
    return {1: lambda: v.bool_value, 2: lambda: v.integer_value, 3: lambda: v.double_value,
            4: lambda: v.string_value, 5: lambda: list(v.byte_array_value),
            6: lambda: list(v.bool_array_value), 7: lambda: list(v.integer_array_value),
            8: lambda: list(v.double_array_value), 9: lambda: list(v.string_array_value),
            }.get(t, lambda: None)()


def _msg_dict(msg) -> dict:
    out = {}
    for field in msg.get_fields_and_field_types():
        v = getattr(msg, field)
        out[field] = v if isinstance(v, (str, int, float, bool)) else str(v)
    return out


def ros_graph(robot_id: str, settle_s: float = 3.0, with_params: bool = True,
              call_timeout_s: float = 2.0) -> dict:
    """Nodes, topics (with every endpoint's QoS), services and all nodes' parameters.

    In-process rclpy rather than `ros2 param dump` per node: one discovery instead of one
    CLI start-up per node (~1 s of CPU each on the Orin, times ~40 nodes). Its own context
    and no signal handlers, so it can run on a thread beside the recorder's own SIGINT.
    """
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    ctx = rclpy.Context()
    rclpy.init(context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sortbots_recording_graph", context=ctx,
                             start_parameter_services=False)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    try:
        end = time.monotonic() + settle_s
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.1)
        self_name = "/sortbots_recording_graph"
        nodes = sorted({f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces()}
                       - {self_name})
        topics = {}
        for name, types in sorted(node.get_topic_names_and_types()):
            def ep(e):
                return {"node": f"{e.node_namespace.rstrip('/')}/{e.node_name}",
                        "type": e.topic_type, "qos": _qos(e.qos_profile)}
            topics[name] = {"types": types,
                            "publishers": [ep(e) for e in node.get_publishers_info_by_topic(name)],
                            "subscribers": [ep(e) for e in node.get_subscriptions_info_by_topic(name)]}
        out = {"t": time.time(), "nodes": nodes, "topics": topics,
               "services": {n: t for n, t in sorted(node.get_service_names_and_types())}}

        def call(srv_type, name, req):
            cli = node.create_client(srv_type, name)
            try:
                if not cli.wait_for_service(timeout_sec=min(1.0, call_timeout_s)):
                    return None
                fut = cli.call_async(req)
                ex.spin_until_future_complete(fut, timeout_sec=call_timeout_s)
                return fut.result() if fut.done() else None
            finally:
                node.destroy_client(cli)

        if with_params:
            from rcl_interfaces.srv import GetParameters, ListParameters
            params = {}
            for full in nodes:
                if f"{full}/list_parameters" not in out["services"]:
                    continue
                lst = call(ListParameters, f"{full}/list_parameters", ListParameters.Request())
                if lst is None:
                    params[full] = {"_error": "no answer"}
                    continue
                names = list(lst.result.names)
                vals: dict = {}
                for i in range(0, len(names), 100):
                    req = GetParameters.Request()
                    req.names = names[i:i + 100]
                    got = call(GetParameters, f"{full}/get_parameters", req)
                    if got is None:
                        vals["_error"] = "get_parameters timed out"
                        break
                    for k, v in zip(req.names, got.values):
                        vals[k] = _param_value(v)
                params[full] = vals
            out["parameters"] = params
            # The D435's identity: serial, firmware, and the USB link it enumerated on.
            try:
                from realsense2_camera_msgs.srv import DeviceInfo
                name = f"/{robot_id}/camera/device_info"
                if name in out["services"]:
                    res = call(DeviceInfo, name, DeviceInfo.Request())
                    if res is not None:
                        out["camera_device"] = _msg_dict(res)
            except ImportError:
                pass
        return out
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)


# --------------------------------------------------------------------------- record

def git_info(out: Path) -> dict:
    def git(*args):
        return host_specs.run(["git", "-c", "safe.directory=*", "-C", str(REPO_ROOT), *args])
    info = {"commit": git("rev-parse", "HEAD"), "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "describe": git("describe", "--always", "--dirty"),
            "status": (git("status", "--porcelain") or "").splitlines()}
    info["dirty"] = bool(info["status"])
    diff = git("diff", "HEAD")
    if diff:
        (out / "git.diff").write_text(diff + "\n")
    return info


def ros_env() -> dict:
    env = {k: os.environ.get(k) for k in (
        "ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE",
        "ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE", "SORTBOTS_PLATFORM")}
    versions = {}
    for prefix in (os.environ.get("AMENT_PREFIX_PATH") or "").split(":"):
        for pkg in ROS_PACKAGES:
            if pkg in versions or not prefix:
                continue
            xml = host_specs.read(Path(prefix) / "share" / pkg / "package.xml")
            m = re.search(r"<version>([^<]+)</version>", xml or "")
            if m:
                versions[pkg] = m.group(1)
    env["packages"] = versions
    return env


def snapshot_configs(out: Path) -> dict:
    """configs/ as it was, and a hash per file so two recordings can be diffed by config."""
    src = REPO_ROOT / "configs"
    dst = out / "configs"
    shutil.copytree(src, dst, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    hashes = {}
    for p in sorted(dst.rglob("*")):
        if p.is_file():
            hashes[str(p.relative_to(dst))] = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
    return hashes


def models_listing() -> list[dict]:
    root = REPO_ROOT / "models"
    out = []
    if root.is_dir():
        for p in sorted(root.rglob("*")):
            if p.is_file() and ".cuvslam" not in p.parts and p.suffix in (".engine", ".onnx", ".pt", ".plan"):
                st = p.stat()
                out.append({"path": str(p.relative_to(REPO_ROOT)), "bytes": st.st_size,
                            "mtime": st.st_mtime})
    return out


def backup_sqlite(src: Path, dst: Path, timeout_s: float) -> str:
    """A consistent copy of a database a live process may still be writing (RTAB-Map)."""
    import sqlite3
    result = {"status": "timeout"}

    def run():
        try:
            s = sqlite3.connect(f"file:{src}?mode=ro", uri=True, timeout=10)
            d = sqlite3.connect(str(dst))
            with d:
                s.backup(d, pages=4096)
            s.close()
            d.close()
            result["status"] = "ok"
        except Exception as e:  # noqa: BLE001 - recorded, never fatal
            result["status"] = f"error: {e}"

    th = threading.Thread(target=run, daemon=True)
    th.start()
    th.join(timeout_s)
    return result["status"]


def _stable(path: Path, timeout_s: float, settle_s: float = 2.0) -> bool:
    end = time.monotonic() + timeout_s
    last, since = -1, time.monotonic()
    while time.monotonic() < end:
        size = path.stat().st_size if path.exists() else -1
        if size != last:
            last, since = size, time.monotonic()
        elif size > 0 and time.monotonic() - since >= settle_s:
            return True
        time.sleep(0.5)
    return False


def copy_map_db(db: Path, dst: Path, robot_id: str, timeout_s: float) -> str:
    """The run's map database, copied without ever touching a file RTAB-Map has open.

    While rtabmap runs, its own backup service closes the DB, writes <db>.back and reopens
    (what scripts/maps.sh save does; mapping stalls a few seconds). Reading the live file
    instead, even with sqlite's backup API, holds a lock rtabmap's next write fails on, and
    rtabmap treats that as fatal: "database is locked", abort, map gone (2026-12-04, seh6040).
    Only a DB no rtabmap has open is copied directly.
    """
    live = subprocess.run(["pgrep", "-f", "rtabmap_slam/rtabmap"], capture_output=True).returncode == 0
    if not live:
        return backup_sqlite(db, dst, timeout_s)
    back = Path(f"{db}.back")
    back.unlink(missing_ok=True)
    try:
        r = subprocess.run(["ros2", "service", "call", f"/{robot_id}/rtabmap/backup",
                            "std_srvs/srv/Empty", "{}"], capture_output=True, timeout=timeout_s)
    except (OSError, subprocess.TimeoutExpired):
        r = None
    if r is None or r.returncode != 0:
        return "skipped: rtabmap is running and its backup service did not answer"
    if not _stable(back, timeout_s):
        return f"skipped: {back} never settled"
    shutil.move(str(back), str(dst))
    return "ok (rtabmap backup service)"


def _pdeathsig():
    """Child dies with SIGINT if the recorder is SIGKILLed: no orphaned `ros2 bag record`."""
    try:
        import ctypes
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGINT)  # PR_SET_PDEATHSIG
    except (OSError, AttributeError):
        pass


def write_json(path: Path, obj) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2, default=str) + "\n")
    tmp.replace(path)


def cmd_record(a) -> int:
    out = Path(a.output).resolve()
    bag_dir = out / BAG_SUBDIR
    if bag_dir.exists():
        print(f"error: {bag_dir} already exists; pick a new --output", file=sys.stderr)
        return 2
    if not shutil.which("ros2"):
        print("error: 'ros2' not found; source ROS 2 Jazzy first (scripts/jetson.sh shell)",
              file=sys.stderr)
        return 1
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "recorder.log", "a", buffering=1)

    def say(msg: str) -> None:
        line = f"[recording {time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        log.write(line + "\n")

    free = shutil.disk_usage(out).free
    if free < a.min_free_gb * 1e9:
        say(f"error: only {free / 1e9:.1f} GB free at {out} (--min-free-gb {a.min_free_gb})")
        return 5

    started = time.time()
    manifest: dict = {
        "format": FORMAT, "name": out.name, "status": "recording",
        "robot_id": a.robot_id,
        "platform": os.environ.get("SORTBOTS_PLATFORM") or ("real" if host_specs.jetson() else "sim"),
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(started)),
        "started_unix": started, "argv": sys.argv, "options": vars(a) | {"func": None},
    }
    manifest["host"] = host_specs.collect([out])
    manifest["git"] = git_info(out)
    manifest["ros"] = ros_env()
    manifest["configs_sha256"] = snapshot_configs(out)
    manifest["models"] = models_listing()
    if JETSON_HOST_SPECS.exists():
        shutil.copy2(JETSON_HOST_SPECS, out / "jetson_host.json")
        manifest["jetson_host_age_s"] = round(started - JETSON_HOST_SPECS.stat().st_mtime, 1)
    if a.session_dir:
        sess = Path(a.session_dir) / "session.json"
        if sess.exists():
            shutil.copy2(sess, out / "session_start.json")
    write_json(out / "manifest.json", manifest)

    qos_path = out / "qos_overrides.yaml"
    qos_path.write_text(qos_overrides(a.robot_id))
    argv = bag_record_argv(bag_dir, qos_path, compress=not a.no_compress,
                           split_bytes=int(a.split_gb * 1e9), everything=a.everything,
                           images=not a.no_images, use_sim_time=a.use_sim_time)
    manifest["bag_argv"] = argv
    say(f"recording -> {out}")
    say("  " + " ".join(argv))
    if not a.no_images and not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        # Without the large segment a 1.2 MB frame goes over UDP fragments, and a best-effort
        # subscriber loses most of them: 3 of 15 Hz RGB in a test on 2026-12-03, all 15 with it.
        say("note: FASTRTPS_DEFAULT_PROFILES_FILE is unset; images will drop unless it points at "
            "configs/dds/fastdds_large_shm.xml (scripts/jetson.sh sets it in the container)")
    with open(out / "bag.log", "wb") as bag_log:
        # Its own session: the SIGINT that stops us (a killpg from session.py, Ctrl-C) must
        # not also reach the recorder directly. A second SIGINT makes rosbag2 abort without
        # finishing the file; we send exactly one, below.
        proc = subprocess.Popen(argv, stdout=bag_log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True,
                                preexec_fn=_pdeathsig)
    manifest["bag_pid"] = proc.pid

    stop = threading.Event()
    reason = {"why": None}

    def on_signal(signum, _frame):
        if reason["why"] is None:
            reason["why"] = f"signal {signal.Signals(signum).name}"
        stop.set()

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)

    def graph_start():
        if stop.wait(a.graph_delay_s):
            return
        try:
            g = ros_graph(a.robot_id)
            write_json(out / "graph_start.json", g)
            if "camera_device" in g:
                manifest["camera_device"] = g["camera_device"]
            say(f"graph: {len(g['nodes'])} nodes, {len(g['topics'])} topics, "
                f"parameters of {len(g.get('parameters', {}))} nodes")
        except Exception as e:  # noqa: BLE001 - a missing graph must not stop the recording
            say(f"graph snapshot failed: {e}")

    gth = None
    if not a.no_graph:
        gth = threading.Thread(target=graph_start, daemon=True)
        gth.start()

    sampler = Sampler(out)
    try:
        sampler.sample()  # primes the CPU counters
    except Exception as e:  # noqa: BLE001
        say(f"system sample failed: {e!r}")
    last_note = time.monotonic()
    with open(out / "system.jsonl", "a", buffering=1) as sysf:
        while not stop.is_set():
            if stop.wait(a.sample_s):
                break
            try:
                row = sampler.sample(bag_dir)
            except Exception as e:  # noqa: BLE001 - a bad probe skips a sample, never the recording
                say(f"system sample failed: {e!r}")
                continue
            sysf.write(json.dumps(row, separators=(",", ":")) + "\n")
            code = proc.poll()
            if code is not None:
                reason["why"] = f"ros2 bag record exited {code} (see bag.log)"
                break
            if row["disk_free_gb"] is not None and row["disk_free_gb"] < a.min_free_gb:
                reason["why"] = f"disk below {a.min_free_gb} GB free"
                break
            elapsed = time.time() - started
            if a.duration_s and elapsed >= a.duration_s:
                reason["why"] = f"--duration-s {a.duration_s:g} reached"
                break
            if time.monotonic() - last_note >= 30:
                last_note = time.monotonic()
                mb = row.get("bag_bytes", 0) / 1e6
                say(f"+{elapsed:.0f} s  bag {mb:.0f} MB ({mb / max(elapsed, 1):.1f} MB/s), "
                    f"{row['disk_free_gb']} GB free")
    reason["why"] = reason["why"] or "stopped"
    say(f"stopping: {reason['why']}")
    stop.set()

    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=a.stop_timeout_s)
        except subprocess.TimeoutExpired:
            say("ros2 bag record did not finish in time; killing it (the last split may need "
                "`ros2 bag reindex`)")
            proc.kill()
            proc.wait()
    manifest["bag_exit_code"] = proc.returncode
    if gth is not None:
        gth.join(timeout=5)

    if not a.no_graph:
        try:
            write_json(out / "graph_end.json", ros_graph(a.robot_id, settle_s=1.5, with_params=False))
        except Exception as e:  # noqa: BLE001
            say(f"end graph snapshot failed: {e}")

    db = Path(a.db).expanduser() if a.db else Path.home() / ".ros" / f"sortbots_{a.robot_id}.db"
    if not a.no_db and db.exists():
        say(f"copying the map database {db} ...")
        manifest["rtabmap_db"] = {"source": str(db),
                                  "status": copy_map_db(db, out / "rtabmap.db", a.robot_id,
                                                        a.db_timeout_s)}
    if BRINGUP_LOG.exists():
        shutil.copy2(BRINGUP_LOG, out / "bringup.log")
    if a.session_dir:
        sess = Path(a.session_dir) / "session.json"
        if sess.exists():
            shutil.copy2(sess, out / "session_end.json")

    ended = time.time()
    manifest.update(status="complete", stop_reason=reason["why"], ended_unix=ended,
                    ended=time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(ended)),
                    wall_duration_s=round(ended - started, 1), bytes=dir_bytes(out))
    try:
        manifest["bag"] = metadata_summary(read_metadata(bag_dir))
    except (OSError, KeyError, TypeError) as e:
        manifest["bag"] = {"error": f"no metadata.yaml ({e}); try `ros2 bag reindex {bag_dir}`"}
    write_json(out / "manifest.json", manifest)
    b = manifest["bag"]
    if "topics" in b:
        say(f"done: {b['duration_s']:.0f} s, {b['message_count']} messages on {len(b['topics'])} "
            f"topics, {manifest['bytes'] / 1e9:.2f} GB in {out}")
    return 0 if proc.returncode in (0, -signal.SIGINT) else 1


# --------------------------------------------------------------------------- offline readers

def _need_rosbags():
    try:
        import numpy  # noqa: F401
        import rosbags  # noqa: F401
        import yaml  # noqa: F401
        return
    except ImportError:
        pass
    if os.environ.get("_SORTBOTS_RECORDING_UV") or not shutil.which("uv"):
        sys.exit("this needs the `rosbags`, numpy and PyYAML packages: pip install rosbags numpy "
                 "pyyaml (or install uv, and this re-runs itself under it)")
    os.environ["_SORTBOTS_RECORDING_UV"] = "1"
    os.execvp("uv", ["uv", "run", "-q", "--no-project", "--with", "rosbags", "--with", "numpy",
                     "--with", "pyyaml", "python3", str(Path(__file__).resolve()), *sys.argv[1:]])


def open_reader(bag: Path):
    from rosbags.highlevel import AnyReader, anyreader
    from rosbags.typesys import Stores, get_typestore
    # realsense2_camera_msgs/Metadata's stored definition has a "\r\n" in it, and rosbags refuses
    # the whole bag over it ("Could not parse", 2026-12-07's first real reconstruction recording):
    # its line endings normalised before the parse.
    if not getattr(anyreader.get_types_from_msg, "_crlf", False):
        parse = anyreader.get_types_from_msg

        def get_types_from_msg(text, name):
            return parse(text.replace("\r\n", "\n").replace("\r", "\n"), name)
        get_types_from_msg._crlf = True
        anyreader.get_types_from_msg = get_types_from_msg
    return AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_JAZZY))


def cmd_info(a) -> int:
    rec = Path(a.recording)
    bag = bag_dir_of(rec)
    try:
        meta = metadata_summary(read_metadata(bag))
    except OSError:
        print(f"error: no rosbag2 metadata.yaml under {rec}", file=sys.stderr)
        return 2
    man = {}
    if (rec / "manifest.json").exists():
        man = json.loads((rec / "manifest.json").read_text())
        g = man.get("git", {})
        print(f"{man.get('name')}  robot {man.get('robot_id')} ({man.get('platform')})  "
              f"started {man.get('started')}  stopped: {man.get('stop_reason', man.get('status'))}")
        print(f"  git {g.get('describe')} on {g.get('branch')}  host {man.get('host', {}).get('hostname')}")
        cam = man.get("camera_device")
        if cam:
            print(f"  camera {cam.get('device_name')} s/n {cam.get('serial_number')} "
                  f"fw {cam.get('firmware_version')} usb {cam.get('usb_type_descriptor')}")
    print(f"  {meta['duration_s']:.1f} s, {meta['message_count']} messages, {len(meta['topics'])} "
          f"topics, {dir_bytes(bag) / 1e9:.2f} GB, {len(meta['files'])} file(s)")
    if not a.deep:
        w = max((len(t) for t in meta["topics"]), default=10)
        for name, t in sorted(meta["topics"].items()):
            hz = f"{t['mean_hz']:8.2f} Hz" if t["mean_hz"] is not None else ""
            print(f"  {name:<{w}}  {t['count']:>8}  {hz}  {t['type']}")
        print("  (--deep: per-topic gaps, image formats, intrinsics, RGB/depth pairing)")
        return 0

    _need_rosbags()
    times: dict[str, list[int]] = {}
    sizes: dict[str, int] = {}
    types: dict[str, str] = {}
    extra: dict[str, dict] = {}
    rid = robot_id_of(rec, list(meta["topics"]))
    rgb_t, depth_t = f"/{rid}/camera/rgb", f"/{rid}/camera/depth"
    rgb_st: set[int] = set()
    depth_st: set[int] = set()
    with open_reader(bag) as r:
        for conn, t, raw in r.messages():
            times.setdefault(conn.topic, []).append(t)
            sizes[conn.topic] = sizes.get(conn.topic, 0) + len(raw)
            types[conn.topic] = conn.msgtype
            if conn.msgtype in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo"):
                if conn.topic in (rgb_t, depth_t) or conn.topic not in extra:
                    msg = r.deserialize(raw, conn.msgtype)
                    if conn.topic == rgb_t:
                        rgb_st.add(stamp_ns(msg.header))
                    elif conn.topic == depth_t:
                        depth_st.add(stamp_ns(msg.header))
                    if conn.topic not in extra:
                        e = {"frame_id": msg.header.frame_id, "width": msg.width, "height": msg.height}
                        if conn.msgtype.endswith("Image"):
                            e["encoding"] = msg.encoding
                        else:
                            e["k"] = [float(v) for v in msg.k]
                            e["d"] = [float(v) for v in msg.d]
                            e["distortion_model"] = msg.distortion_model
                        extra[conn.topic] = e
    summary = {"recording": str(rec), "robot_id": rid, "topics": {}, "warnings": []}
    w = max((len(t) for t in times), default=10)
    print(f"  {'topic':<{w}}  {'count':>8}  {'rate':>8}  {'max gap':>8}  MB")
    for name in sorted(times):
        st = topic_stats(times[name]) | {"type": types[name], "mb": round(sizes[name] / 1e6, 2)}
        st.update(extra.get(name, {}))
        summary["topics"][name] = st
        warn = gap_warning(name, st)
        if warn:
            summary["warnings"].append(warn)
        rate = f"{st['rate_hz']:8.2f}" if st.get("rate_hz") else " " * 8
        gap = f"{st['max_gap_s']:8.2f}" if st.get("max_gap_s") is not None else " " * 8
        print(f"  {name:<{w}}  {st['count']:>8}  {rate}  {gap}  {st['mb']:.1f}")
    if rgb_st or depth_st:
        both = len(rgb_st & depth_st)
        summary["rgbd_pairs"] = {"rgb": len(rgb_st), "depth": len(depth_st), "paired": both}
        print(f"  RGB-D: {len(rgb_st)} rgb, {len(depth_st)} depth, {both} pairs on identical stamps")
        if rgb_st and both < 0.9 * len(rgb_st):
            summary["warnings"].append(f"only {both} of {len(rgb_st)} rgb frames have a depth frame "
                                       "with the same stamp")
    for name, e in extra.items():
        if "k" in e:
            print(f"  {name}: {e['width']}x{e['height']} fx {e['k'][0]:.1f} fy {e['k'][4]:.1f} "
                  f"cx {e['k'][2]:.1f} cy {e['k'][5]:.1f} {e['distortion_model']} d={e['d']}")
        elif "encoding" in e:
            print(f"  {name}: {e['width']}x{e['height']} {e['encoding']} in {e['frame_id']}")
    for warn in summary["warnings"]:
        print(f"  note: {warn}")
    if rec != bag:
        write_json(rec / "summary.json", summary)
        print(f"  wrote {rec / 'summary.json'}")
    return 0


def cmd_export(a) -> int:
    """TUM RGB-D layout: rgb/ depth/ PNGs, rgb.txt depth.txt, camera.yaml, pose files."""
    _need_rosbags()
    import numpy as np
    import yaml
    rec = Path(a.recording)
    bag = bag_dir_of(rec)
    meta = metadata_summary(read_metadata(bag))
    rid = a.robot_id or robot_id_of(rec, list(meta["topics"]))
    base = f"/{rid}"
    rgb_t, depth_t, info_t = f"{base}/camera/rgb", f"{base}/camera/depth", f"{base}/camera/camera_info"
    odom_topics = {f"{base}/odom": "odom.txt", f"{base}/wheel_odom": "wheel_odom.txt"}
    want = {rgb_t, depth_t, info_t, "/tf", "/tf_static", *odom_topics}
    missing = [t for t in (rgb_t, depth_t) if t not in meta["topics"]]
    if missing:
        print(f"error: {', '.join(missing)} not in this recording (recorded with --no-images?)",
              file=sys.stderr)
        return 2
    out = Path(a.out)
    (out / "rgb").mkdir(parents=True, exist_ok=True)
    (out / "depth").mkdir(parents=True, exist_ok=True)
    scale = 1000 if a.depth_mm else 5000  # TUM's own depth PNGs are 5000 per metre
    t0 = meta["start_unix"]
    lo = t0 + (a.start_s or 0.0)
    hi = t0 + a.end_s if a.end_s else float("inf")

    tf = TfHistory()
    pending_rgb: dict[int, object] = {}
    pending_depth: dict[int, object] = {}
    info = None
    frames = 0
    seen_pairs = 0
    rgb_lines, depth_lines, head_lines = [], [], []
    frame_stamps: list[int] = []
    pose_files = {name: open(out / fname, "w") for name, fname in odom_topics.items()}
    for name, fh in pose_files.items():
        fh.write(f"# {name} from {rec.name}: an estimate (what ran live), NOT ground truth\n"
                 "# timestamp tx ty tz qx qy qz qw\n")
    cam_frame = None
    with open_reader(bag) as r:
        conns = [c for c in r.connections if c.topic in want]
        for conn, t, raw in r.messages(connections=conns):
            topic = conn.topic
            if topic in ("/tf", "/tf_static"):
                msg = r.deserialize(raw, conn.msgtype)
                for tr in msg.transforms:
                    tf.add(stamp_ns(tr.header), tr.header.frame_id, tr.child_frame_id,
                           tr.transform, topic == "/tf_static")
                continue
            if topic in pose_files:
                msg = r.deserialize(raw, conn.msgtype)
                p = msg.pose.pose
                m = np.eye(4)
                m[:3, :3] = quat_to_mat(p.orientation.x, p.orientation.y, p.orientation.z,
                                        p.orientation.w)
                m[:3, 3] = (p.position.x, p.position.y, p.position.z)
                pose_files[topic].write(tum_line(stamp_ns(msg.header) / 1e9, m) + "\n")
                continue
            if t / 1e9 < lo or t / 1e9 > hi:
                continue
            if topic == info_t:
                if info is None:
                    info = r.deserialize(raw, conn.msgtype)
                continue
            msg = r.deserialize(raw, conn.msgtype)
            st = stamp_ns(msg.header)
            mine, other = (pending_rgb, pending_depth) if topic == rgb_t else (pending_depth, pending_rgb)
            if st not in other:
                mine[st] = msg
                # stale halves (a frame whose partner was dropped) would otherwise pile up
                for old in [k for k in mine if k < st - 2_000_000_000]:
                    del mine[old]
                continue
            pair = (msg, other.pop(st)) if topic == rgb_t else (other.pop(st), msg)
            seen_pairs += 1
            if (seen_pairs - 1) % a.every:
                continue
            rgb_msg, depth_msg = pair
            ts = f"{st / 1e9:.6f}"
            rgb = image_array(rgb_msg)
            depth = image_array(depth_msg)
            if scale != 1000:
                depth = np.clip(depth.astype(np.uint32) * (scale // 1000), 0, 65535).astype(np.uint16)
            (out / "rgb" / f"{ts}.png").write_bytes(png_bytes(rgb))
            (out / "depth" / f"{ts}.png").write_bytes(png_bytes(depth))
            rgb_lines.append(f"{ts} rgb/{ts}.png")
            depth_lines.append(f"{ts} depth/{ts}.png")
            cam_frame = rgb_msg.header.frame_id
            frame_stamps.append(st)
            frames += 1
            if a.max_frames and frames >= a.max_frames:
                break
            if frames % 200 == 0:
                print(f"  {frames} frames ...", flush=True)
    for fh in pose_files.values():
        fh.close()
    # Where the camera was on the robot for each frame: the head pans and tilts, so this is
    # per frame, not the fixed mount tum_player assumes for TUM's Kinect. Looked up after
    # reading the whole bag: a frame's /tf can arrive just after the frame itself.
    for st in frame_stamps:
        m = tf.lookup(f"{rid}/base_link", cam_frame, st)
        if m is not None:
            head_lines.append(tum_line(st / 1e9, m))
    hdr = f"# exported from {rec.name} by scripts/recording.py\n# timestamp filename\n"
    (out / "rgb.txt").write_text(hdr + "\n".join(rgb_lines) + "\n")
    (out / "depth.txt").write_text(hdr + "\n".join(depth_lines) + "\n")
    (out / "associations.txt").write_text(
        "".join(f"{r_.split()[0]} {r_.split()[1]} {d.split()[0]} {d.split()[1]}\n"
                for r_, d in zip(rgb_lines, depth_lines)))
    (out / "camera_in_base.txt").write_text(
        f"# {cam_frame} in {rid}/base_link per exported frame (from /tf + /tf_static)\n"
        "# timestamp tx ty tz qx qy qz qw\n" + "\n".join(head_lines) + "\n")
    cam = {"source": str(rec), "frame_id": cam_frame, "depth_scale": scale,
           "depth_units": f"{scale} per metre ({'mm' if scale == 1000 else 'TUM'})"}
    if info is not None:
        cam |= {"width": int(info.width), "height": int(info.height),
                "fx": float(info.k[0]), "fy": float(info.k[4]),
                "cx": float(info.k[2]), "cy": float(info.k[5]),
                "distortion_model": info.distortion_model, "d": [float(v) for v in info.d]}
    (out / "camera.yaml").write_text(yaml.safe_dump(cam, sort_keys=False))
    print(f"exported {frames} RGB-D frames (of {seen_pairs} pairs, every {a.every}) to {out}")
    if info is None:
        print("  note: no camera_info in the window; camera.yaml has no intrinsics")
    if len(head_lines) < frames:
        print(f"  note: camera pose in base_link known for {len(head_lines)} of {frames} frames")
    return 0


# --------------------------------------------------------------------------- replay

def tf_relay(src: str, dst: str, stop: threading.Event) -> None:
    """Republish src's TFMessages on dst without the odometry/SLAM edges (keep_transform)."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from tf2_msgs.msg import TFMessage

    ctx = rclpy.Context()
    rclpy.init(context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sortbots_recording_tf_relay", context=ctx)
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(TFMessage, dst, qos)

    def on_tf(msg):
        keep = [t for t in msg.transforms if keep_transform(t.header.frame_id, t.child_frame_id)]
        if keep:
            pub.publish(TFMessage(transforms=keep))

    node.create_subscription(TFMessage, src, on_tf, qos)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    try:
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.2)
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)


def replay_argv(bag: Path, topics: list[str], robot_id: str, *, sensors_only: bool, rate: float,
                loop: bool, clock: bool, start_offset: float) -> list[str]:
    argv = ["ros2", "bag", "play", str(bag), "--rate", f"{rate:g}"]
    if loop:
        argv.append("--loop")
    if start_offset:
        argv += ["--start-offset", f"{start_offset:g}"]
    if clock and "/clock" not in topics:
        # Recorded stamps are the run's wall clock; nodes re-run on them want
        # use_sim_time:=true and this /clock, or their TF lookups land 'in the future'.
        argv += ["--clock", "50"]
    if sensors_only:
        argv += ["--topics", *sensor_topics(topics, robot_id), "--remap", "/tf:=/recording/tf"]
    return argv


def cmd_replay(a) -> int:
    rec = Path(a.recording)
    bag = bag_dir_of(rec)
    meta = metadata_summary(read_metadata(bag))
    topics = list(meta["topics"])
    rid = a.robot_id or robot_id_of(rec, topics)
    argv = replay_argv(bag, topics, rid, sensors_only=a.sensors_only, rate=a.rate, loop=a.loop,
                       clock=not a.no_clock, start_offset=a.start_offset)
    print("  " + " ".join(argv))
    stop = threading.Event()
    relay = None
    if a.sensors_only:
        print(f"  sensors only: {', '.join(sensor_topics(topics, rid))}")
        print("  /tf is relayed without map/odom edges; run the nodes under test with "
              "use_sim_time:=true")
        relay = threading.Thread(target=tf_relay, args=("/recording/tf", "/tf", stop), daemon=True)
        relay.start()
    proc = subprocess.Popen(argv)
    try:
        return proc.wait()
    except KeyboardInterrupt:
        proc.send_signal(signal.SIGINT)
        return proc.wait()
    finally:
        stop.set()
        if relay is not None:
            relay.join(timeout=3)


# --------------------------------------------------------------------------- CLI

def _load_of(rec: Path, a) -> dict:
    s = load_summary(read_system(rec), a.start_s, a.end_s)
    man = json.loads((rec / "manifest.json").read_text()) if (rec / "manifest.json").exists() else {}
    s["name"] = man.get("name") or rec.name
    s["git"] = "{describe} on {branch}".format(**{"describe": "?", "branch": "?", **man.get("git", {})})
    log = rec / "bringup.log"
    s["missed"] = missed_rates(log.read_text(errors="replace"), s["t0"], s["t1"]) if log.exists() else None
    return s


def cmd_load(a) -> int:
    """How loaded the machine was, per process, from system.jsonl: one recording, or two
    side by side (before and after a change). Offline, no ROS."""
    recs = [Path(a.recording)] + ([Path(a.other)] if a.other else [])
    for r in recs:
        if not (r / "system.jsonl").exists():
            print(f"error: no system.jsonl under {r}", file=sys.stderr)
            return 2
    sums = [_load_of(r, a) for r in recs]
    for s in sums:
        if not s["samples"]:
            print(f"error: {s['name']} has no CPU samples in that window", file=sys.stderr)
            return 2
        print(f"{s['name']}  {s['seconds']:.0f} s, {s['samples']} samples  git {s['git']}")
        print(f"  load {s['load1']}  cores busy {s['cores_busy']} of {s['n_cores']}  "
              f"nav path {s['nav_path'] / 100:.2f} cores")
        if s["missed"] is None:
            print("  no bringup.log: missed loop rates not counted")
        else:
            print("  missed loop rates: " + (", ".join(f"{k} {v}" for k, v in sorted(s["missed"].items()))
                                             or "none"))
    names = sorted({n for s in sums for n in s["procs"]},
                   key=lambda n: -max(s["procs"].get(n, {"mean": 0.0})["mean"] for s in sums))
    names = [n for n in names if a.all or n in NAV_PATH
             or max(s["procs"].get(n, {"mean": 0.0})["mean"] for s in sums) >= a.min_cpu]
    w = max((len(n) for n in names), default=10) + 2
    mark = lambda n: "*" if n in NAV_PATH else " "
    if len(sums) == 1:
        print(f"\n  {'process (* nav path)':<{w}}  mean %  peak %")
        for n in names:
            p = sums[0]["procs"][n]
            print(f" {mark(n)}{n:<{w}}  {p['mean']:6.1f}  {p['peak']:6.1f}")
    else:
        print(f"\n  {'process (* nav path)':<{w}}  {'A mean %':>8}  {'B mean %':>8}  {'B - A':>7}")
        for n in names:
            x, y = (s["procs"].get(n, {"mean": 0.0})["mean"] for s in sums)
            print(f" {mark(n)}{n:<{w}}  {x:8.1f}  {y:8.1f}  {y - x:+7.1f}")
        x, y = (s["nav_path"] for s in sums)
        print(f"  {'nav path':<{w}}  {x:8.1f}  {y:8.1f}  {y - x:+7.1f}")
        x, y = (s["cores_busy"] * 100 for s in sums)
        print(f"  {'all cores':<{w}}  {x:8.1f}  {y:8.1f}  {y - x:+7.1f}")
    if a.json:
        write_json(Path(a.json), sums if len(sums) > 1 else sums[0])
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="\n\n".join(__doc__.split("\n\n")[1:]))
    sub = ap.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("record", help="record everything until SIGINT (needs ROS)")
    r.add_argument("--output", required=True, help="recording directory (data/recordings/<name>)")
    r.add_argument("--robot-id", default=os.environ.get("ROBOT_ID", "robot_0"))
    r.add_argument("--duration-s", type=float, default=0.0, help="stop after this long (0: until SIGINT)")
    r.add_argument("--split-gb", type=float, default=4.0, help="start a new bag file every N GB (0: never)")
    r.add_argument("--min-free-gb", type=float, default=5.0,
                   help="refuse to start, and stop cleanly, below this much free disk")
    r.add_argument("--no-compress", action="store_true", help="no zstd: less CPU, ~2x the disk")
    r.add_argument("--no-images", action="store_true", help="leave out camera/rgb and camera/depth")
    r.add_argument("--everything", action="store_true", help="also the excluded transports and map clouds")
    r.add_argument("--use-sim-time", action="store_true", help="for a sim run (stamps from /clock)")
    r.add_argument("--no-graph", action="store_true", help="skip the node/parameter/QoS snapshots")
    r.add_argument("--graph-delay-s", type=float, default=5.0)
    r.add_argument("--no-db", action="store_true", help="don't copy the RTAB-Map database at the end")
    r.add_argument("--db", help="map database to copy (default ~/.ros/sortbots_<robot_id>.db)")
    r.add_argument("--db-timeout-s", type=float, default=60.0)
    r.add_argument("--session-dir", help="operator-view session directory, copied in at start and end")
    r.add_argument("--sample-s", type=float, default=1.0, help="system.jsonl period")
    r.add_argument("--stop-timeout-s", type=float, default=60.0)
    r.set_defaults(func=cmd_record)

    i = sub.add_parser("info", help="what a recording holds (offline)")
    i.add_argument("recording")
    i.add_argument("--deep", action="store_true", help="read every message: gaps, formats, pairing")
    i.set_defaults(func=cmd_info)

    ld = sub.add_parser("load", help="CPU per process from system.jsonl, one recording or two compared (offline)")
    ld.add_argument("recording")
    ld.add_argument("other", nargs="?", help="a second recording: A B prints both and B - A")
    ld.add_argument("--start-s", type=float, default=0.0, help="seconds into the recording")
    ld.add_argument("--end-s", type=float, default=0.0, help="seconds into the recording (0: to the end)")
    ld.add_argument("--min-cpu", type=float, default=2.0,
                    help="leave out processes under this mean %% of a core (the nav path's always show)")
    ld.add_argument("--all", action="store_true", help="every process a sample listed")
    ld.add_argument("--json", help="also write the summary here")
    ld.set_defaults(func=cmd_load)

    e = sub.add_parser("export", help="RGB-D frames + poses in TUM layout (offline)")
    e.add_argument("recording")
    e.add_argument("--out", required=True)
    e.add_argument("--robot-id")
    e.add_argument("--every", type=int, default=1, help="keep every Nth RGB-D pair")
    e.add_argument("--start-s", type=float, default=0.0, help="seconds into the recording")
    e.add_argument("--end-s", type=float, default=0.0, help="seconds into the recording (0: to the end)")
    e.add_argument("--max-frames", type=int, default=0)
    e.add_argument("--depth-mm", action="store_true", help="depth PNGs in mm (D435 native) "
                   "instead of TUM's 5000 per metre")
    e.set_defaults(func=cmd_export)

    p = sub.add_parser("replay", help="play back into ROS topics (needs ROS)")
    p.add_argument("recording")
    p.add_argument("--robot-id")
    p.add_argument("--sensors-only", action="store_true",
                   help="only raw sensors and driver state; re-run the rest of the stack on them")
    p.add_argument("--rate", type=float, default=1.0)
    p.add_argument("--loop", action="store_true")
    p.add_argument("--start-offset", type=float, default=0.0)
    p.add_argument("--no-clock", action="store_true", help="don't publish /clock from the bag")
    p.set_defaults(func=cmd_replay)
    return ap


def main(argv: list[str] | None = None) -> int:
    a = build_parser().parse_args(argv)
    return a.func(a)


if __name__ == "__main__":
    raise SystemExit(main())
