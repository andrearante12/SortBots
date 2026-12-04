#!/usr/bin/env python3
"""What this machine is, as JSON: the hardware/software half of a recording's specs.

Standard library only, so it runs on the Jetson HOST (system python3, no conda, no ROS),
inside the robot container, and on a workstation alike. scripts/recording.py imports
`collect()` for the machine it records on; scripts/jetson.sh also runs it on the host
before a recording (and at console start), because the container can't see what makes a
Jetson run the way it did: /etc/nv_tegra_release, the nvpmodel power mode, CUDA and
TensorRT versions, NTP sync, tegrastats. The recorder copies that file in beside its own.

    python3 scripts/host_specs.py                       # print
    python3 scripts/host_specs.py --out data/host/jetson_host.json

Every probe is best effort with a short timeout: a missing tool is recorded as missing,
never an error, since a recording must not fail to start over a spec it couldn't read.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import shutil
import socket
import subprocess
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent


def run(argv: list[str], timeout: float = 5.0) -> str | None:
    """stdout of a command, or None if it is missing, fails or hangs."""
    if not shutil.which(argv[0]):
        return None
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return None
    return p.stdout.strip() if p.returncode == 0 else None


def read(path: str | Path, limit: int = 65536) -> str | None:
    try:
        with open(path, "rb") as f:
            data = f.read(limit)
    except OSError:
        return None
    # Some Jetson sysfs nodes (a thermal zone's temp) read as None rather than raising
    # (2026-12-04: crashed the recorder's first sample on the Orin)
    return data.decode("utf-8", "replace").replace("\x00", "").strip() if data is not None else None


def os_release() -> dict:
    out = {}
    for line in (read("/etc/os-release") or "").splitlines():
        k, _, v = line.partition("=")
        if k in ("PRETTY_NAME", "VERSION_ID", "ID"):
            out[k.lower()] = v.strip('"')
    return out


def cpu() -> dict:
    model = None
    for line in (read("/proc/cpuinfo", 1 << 20) or "").splitlines():
        if line.lower().startswith(("model name", "hardware")):
            model = line.split(":", 1)[1].strip()
            break
    if model is None:  # ARM cores report a part number, not a name; lscpu decodes it
        for line in (run(["lscpu"]) or "").splitlines():
            if line.startswith("Model name:"):
                model = line.split(":", 1)[1].strip()
                break
    freqs = []
    for d in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cpufreq"),
                   key=lambda d: int(d.parent.name[3:])):
        mx = read(d / "cpuinfo_max_freq")
        gov = read(d / "scaling_governor")
        freqs.append({"cpu": d.parent.name, "max_khz": int(mx) if mx else None, "governor": gov})
    return {"model": model, "logical_cores": os.cpu_count(), "online": read("/sys/devices/system/cpu/online"),
            "freq": freqs}


def memory() -> dict:
    out = {}
    for line in (read("/proc/meminfo") or "").splitlines():
        k, _, v = line.partition(":")
        if k in ("MemTotal", "MemAvailable", "SwapTotal"):
            out[k] = int(v.split()[0]) * 1024
    zram = sorted(p.name for p in Path("/sys/block").glob("zram*"))
    out["zram"] = zram
    return out


def disks(paths: list[Path]) -> list[dict]:
    out = []
    for p in paths:
        try:
            u = shutil.disk_usage(p)
        except OSError:
            continue
        out.append({"path": str(p), "total": u.total, "free": u.free})
    mounts = read("/proc/mounts") or ""
    for d in out:  # which device backs it: an SD card and an NVMe record very differently
        best = ""
        for line in mounts.splitlines():
            f = line.split()
            if len(f) > 2 and d["path"].startswith(f[1]) and len(f[1]) > len(best):
                best, d["device"], d["fs"] = f[1], f[0], f[2]
    return out


def gpus() -> dict:
    out: dict = {}
    smi = run(["nvidia-smi", "--query-gpu=name,driver_version,memory.total,pcie.link.gen.current",
               "--format=csv,noheader"])
    if smi:
        out["nvidia_smi"] = [s.strip() for s in smi.splitlines()]
    cuda = read("/usr/local/cuda/version.json")
    if cuda:
        try:
            out["cuda"] = json.loads(cuda).get("cuda", {}).get("version")
        except ValueError:
            pass
    nvcc = run(["/usr/local/cuda/bin/nvcc", "--version"])
    if nvcc:
        out["nvcc"] = nvcc.splitlines()[-1]
    return out


def jetson() -> dict | None:
    """Jetson-only facts; None on anything else."""
    model = read("/proc/device-tree/model")
    tegra = read("/etc/nv_tegra_release")
    if not (tegra or (model and "jetson" in model.lower())):
        return None
    out: dict = {"model": model, "nv_tegra_release": tegra.splitlines()[0] if tegra else None}
    dpkg = run(["dpkg-query", "-W", "-f", "${Package} ${Version}\\n",
                "nvidia-jetpack", "nvidia-l4t-core", "tensorrt", "libnvinfer10", "libnvinfer8",
                "cuda-toolkit-12-6", "libcudnn9-cuda-12", "nvidia-l4t-kernel"])
    if dpkg:
        out["packages"] = dict(line.split(" ", 1) for line in dpkg.splitlines() if " " in line)
    # The power mode bounds every CPU and GPU number in the recording: MAXN SUPER and 15W are
    # different machines. nvpmodel -q reads without root.
    out["nvpmodel"] = run(["nvpmodel", "-q"])
    out["kernel_cmdline"] = read("/proc/cmdline")
    gpu_freq = {}
    for d in Path("/sys/class/devfreq").glob("*gpu*"):
        gpu_freq[d.name] = {k: read(d / k) for k in ("cur_freq", "max_freq", "min_freq", "governor")}
    out["gpu_devfreq"] = gpu_freq
    emc = read("/sys/kernel/debug/bpmp/debug/clk/emc/rate")  # root only; None otherwise
    if emc:
        out["emc_rate"] = emc
    # One tegrastats line: RAM, swap, per-core load and clocks, GPU load, temps, power rails.
    ts = run(["timeout", "2.5", "tegrastats", "--interval", "1000"], timeout=4.0)
    if ts is None and shutil.which("tegrastats"):
        # timeout exits 124 when it stops tegrastats, which run() counts as a failure
        try:
            p = subprocess.run(["timeout", "2.5", "tegrastats", "--interval", "1000"],
                               capture_output=True, text=True, timeout=4.0)
            ts = p.stdout.strip()
        except (OSError, subprocess.SubprocessError):
            ts = None
    out["tegrastats"] = ts.splitlines()[0] if ts else None
    return out


def clock() -> dict:
    # The Orin has no RTC battery: a recording made before NTP synced carries stamps from
    # the last shutdown (40 min off on 2026-11-16), which matters when lining it up later.
    out = {"unix": time.time(), "tz": time.strftime("%Z")}
    sync = run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"])
    if sync is not None:
        out["ntp_synchronized"] = sync == "yes"
    return out


def docker_image(name: str = "sortbots-jetson") -> dict | None:
    s = run(["docker", "image", "inspect", name, "--format", "{{.Id}} {{.Created}}"])
    if not s:
        return None
    iid, _, created = s.partition(" ")
    return {"name": name, "id": iid, "created": created}


def usb() -> dict:
    by_id = Path("/dev/serial/by-id")
    return {
        "lsusb": run(["lsusb"]),
        # -t shows the D435's link speed: on a USB 2 link it can't do 848x480 depth at 15 Hz
        "lsusb_tree": run(["lsusb", "-t"]),
        "serial_by_id": sorted(p.name for p in by_id.iterdir()) if by_id.is_dir() else [],
        "video": sorted(p.name for p in Path("/dev").glob("video*")),
    }


def servers() -> dict:
    """The host GPU servers a real run talks to (scripts/jetson.sh seg|vo)."""
    out = {}
    for name, pidfile in (("dynamic_seg", "/tmp/sortbots_seg_server.pid"),
                          ("cuvslam", "/tmp/sortbots_vo_server.pid")):
        pid = (read(pidfile) or "").strip()
        alive = bool(pid) and Path(f"/proc/{pid}").exists()
        out[name] = {"pid": int(pid) if pid.isdigit() else None, "alive": alive}
    return out


def collect(extra_disk_paths: list[Path] | None = None) -> dict:
    paths = [REPO_ROOT, Path.home()] + list(extra_disk_paths or [])
    return {
        "collected_unix": time.time(),
        "hostname": socket.gethostname(),
        "in_container": Path("/.dockerenv").exists(),
        "uname": " ".join(platform.uname()),
        "os": os_release(),
        "python": platform.python_version(),
        "cpu": cpu(),
        "memory": memory(),
        "disks": disks(paths),
        "gpu": gpus(),
        "jetson": jetson(),
        "clock": clock(),
        "usb": usb(),
        "docker_image": docker_image(),
        "servers": servers(),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", help="write here instead of stdout")
    a = ap.parse_args()
    text = json.dumps(collect(), indent=2, default=str)
    if a.out:
        out = Path(a.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(".tmp")
        tmp.write_text(text + "\n")
        tmp.replace(out)
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
