"""scripts/recording.py: the record argv, replay filters, sampler, and a round trip through a
synthetic mcap bag (written with the pure-python `rosbags`) into info and the TUM export.
No ROS, no robot."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import recording as rec  # noqa: E402


def test_record_argv_records_everything_but_duplicates():
    argv = rec.bag_record_argv(Path("/o/bag"), Path("/o/qos.yaml"), split_bytes=4_000_000_000)
    assert argv[:4] == ["ros2", "bag", "record", "-a"]
    assert argv[argv.index("--storage") + 1] == "mcap"
    assert argv[argv.index("--storage-preset-profile") + 1] == "zstd_fast"
    assert argv[argv.index("--max-bag-size") + 1] == "4000000000"
    rx = argv[argv.index("--exclude-regex") + 1]
    import re
    for gone in ("/robot_0/camera/rgb/compressed", "/robot_0/camera/depth/compressedDepth",
                 "/robot_0/cloud_map", "/robot_0/octomap_full", "/robot_0/camera/depth/image_rect_raw",
                 "/robot_0/camera/depth_static", "/robot_0/camera/depth_color"):
        assert re.fullmatch(rx, gone), gone
    for kept in ("/robot_0/camera/rgb", "/robot_0/camera/depth", "/robot_0/mapData",
                 "/tf", "/rosout", "/robot_0/arm_state", "/robot_0/odom",
                 "/robot_0/camera/dynamic_seg", "/robot_0/camera/camera_info"):
        assert not re.fullmatch(rx, kept), kept


def test_record_argv_options():
    argv = rec.bag_record_argv(Path("b"), Path("q"), compress=False, everything=True, images=False,
                               use_sim_time=True)
    assert argv[argv.index("--storage-preset-profile") + 1] == "none"
    assert "--max-bag-size" not in argv and "--use-sim-time" in argv
    import re
    rx = argv[argv.index("--exclude-regex") + 1]
    assert re.fullmatch(rx, "/robot_0/camera/rgb") and not re.fullmatch(rx, "/robot_0/cloud_map")
    assert "--exclude-regex" not in rec.bag_record_argv(Path("b"), Path("q"), everything=True)


def test_qos_overrides_make_images_best_effort():
    import yaml
    q = yaml.safe_load(rec.qos_overrides("robot_1"))
    assert q["/robot_1/camera/rgb"]["reliability"] == "best_effort"
    assert q["/robot_1/camera/depth"]["history"] == "keep_last"


def test_sensors_only_keeps_raw_inputs_and_drops_odometry_edges():
    topics = ["/robot_0/camera/rgb", "/robot_0/camera/depth", "/robot_0/camera/camera_info",
              "/robot_0/odom", "/robot_0/map", "/robot_0/wheel_odom", "/robot_0/head_state",
              "/tf", "/tf_static", "/robot_1/camera/rgb", "/rosout"]
    assert rec.sensor_topics(topics, "robot_0") == [
        "/robot_0/camera/rgb", "/robot_0/camera/depth", "/robot_0/camera/camera_info",
        "/robot_0/wheel_odom", "/robot_0/head_state", "/tf", "/tf_static"]
    assert rec.keep_transform("robot_0/base_link", "robot_0/camera_link")
    assert not rec.keep_transform("robot_0/odom", "robot_0/base_link")
    assert not rec.keep_transform("map", "robot_0/odom")
    assert not rec.keep_transform("robot_0/odom", "robot_0/wheel_odom")


def test_replay_argv():
    topics = ["/robot_0/camera/rgb", "/robot_0/odom", "/tf"]
    a = rec.replay_argv(Path("b"), topics, "robot_0", sensors_only=True, rate=0.5, loop=True,
                        clock=True, start_offset=3)
    assert a[a.index("--rate") + 1] == "0.5" and "--loop" in a and "--clock" in a
    assert a[a.index("--topics") + 1:a.index("--remap")] == ["/robot_0/camera/rgb", "/tf"]
    assert a[a.index("--remap") + 1] == "/tf:=/recording/tf"
    # a sim recording carries its own /clock
    a = rec.replay_argv(Path("b"), topics + ["/clock"], "robot_0", sensors_only=False, rate=1,
                        loop=False, clock=True, start_offset=0)
    assert "--clock" not in a and "--topics" not in a


def test_topic_stats_finds_the_gap():
    t = [int(i * 66_666_667) for i in range(30)] + [int(30 * 66_666_667 + 2e9)]
    st = rec.topic_stats(t)
    assert st["count"] == 31
    assert st["median_dt_s"] == pytest.approx(0.0667, abs=1e-3)
    assert st["max_gap_s"] == pytest.approx(2.0667, abs=1e-3)
    assert rec.gap_warning("/x", st)
    assert rec.gap_warning("/x", rec.topic_stats(t[:30])) is None
    assert rec.topic_stats([]) == {"count": 0}


def test_png_round_trip():
    cv2 = pytest.importorskip("cv2")
    rgb = np.random.default_rng(0).integers(0, 255, (7, 5, 3), dtype=np.uint8)
    depth = np.random.default_rng(1).integers(0, 65535, (7, 5), dtype=np.uint16)
    for arr, flag in ((rgb, cv2.IMREAD_COLOR), (depth, cv2.IMREAD_UNCHANGED)):
        got = cv2.imdecode(np.frombuffer(rec.png_bytes(arr), np.uint8), flag)
        if arr.ndim == 3:
            got = got[:, :, ::-1]
        assert got.dtype == arr.dtype and np.array_equal(got, arr)


def test_quaternion_round_trip():
    for q in ((0, 0, 0, 1), (0.1, -0.7, 0.2, 0.67), (1, 0, 0, 0), (0, 0.7071, 0, -0.7071)):
        q = np.array(q, float) / np.linalg.norm(q)
        back = np.array(rec.mat_to_quat(rec.quat_to_mat(*q)))
        assert np.allclose(back, q, atol=1e-6) or np.allclose(back, -q, atol=1e-6)


def test_process_label():
    assert rec.process_label(["/opt/ros/jazzy/lib/rtabmap_odom/rgbd_odometry", "--ros-args",
                              "-r", "__node:=rgbd_odometry"]) == "rgbd_odometry"
    assert rec.process_label(["python3", "nodes/gpu_odometry.py", "--robot-id", "r"]) == "gpu_odometry.py"
    assert rec.process_label(["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "bag", "record", "-a"]) \
        == "ros2 bag record"
    assert rec.process_label([]) == "?"


def test_sampler_reads_this_machine(tmp_path):
    s = rec.Sampler(tmp_path, watch=("pytest",))
    s.sample()
    sum(i * i for i in range(200_000))  # some CPU between the two samples
    row = s.sample(tmp_path)
    assert "cpu" in row["cpu"] and row["mem_mb"]["MemTotal"] > 0
    assert row["disk_free_gb"] > 0 and row["bag_bytes"] == 0
    assert any(p["pid"] == __import__("os").getpid() for p in row["procs"])
    json.dumps(row)


def test_tf_history_chains_the_head():
    class V:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    def tr(xyz, q):
        return V(translation=V(x=xyz[0], y=xyz[1], z=xyz[2]), rotation=V(x=q[0], y=q[1], z=q[2], w=q[3]))

    h = rec.TfHistory()
    s = math.sin(math.radians(45))
    h.add(0, "r/camera_link", "r/optical", tr((0, 0, 0), (-0.5, 0.5, -0.5, 0.5)), static=True)
    h.add(1_000, "r/base_link", "r/camera_link", tr((0.1, 0, 0.5), (0, 0, 0, 1)), static=False)
    h.add(2_000, "r/base_link", "r/camera_link", tr((0.1, 0, 0.5), (0, 0, s, s)), static=False)
    m1 = h.lookup("r/base_link", "r/optical", 1_500)
    m2 = h.lookup("r/base_link", "r/optical", 2_500)
    assert np.allclose(m1[:3, 3], (0.1, 0, 0.5))
    assert np.allclose(m1[:3, 2], (1, 0, 0), atol=1e-9)   # optical z looks forward ...
    assert np.allclose(m2[:3, 2], (0, 1, 0), atol=1e-9)   # ... then left, head panned 90 deg
    assert h.lookup("r/base_link", "r/nowhere", 0) is None


# ------------------------------------------------------------------ synthetic bag round trip

def _write_bag(path: Path, n: int = 12, drop_depth: int = 5):
    rosbags = pytest.importorskip("rosbags")  # noqa: F841
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS2_JAZZY)
    T = ts.types
    Time = T["builtin_interfaces/msg/Time"]
    Header = T["std_msgs/msg/Header"]

    def hdr(t_ns, frame):
        return Header(stamp=Time(sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000), frame_id=frame)

    def vec(x=0.0, y=0.0, z=0.0):
        return T["geometry_msgs/msg/Vector3"](x=x, y=y, z=z)

    def quat(x=0.0, y=0.0, z=0.0, w=1.0):
        return T["geometry_msgs/msg/Quaternion"](x=x, y=y, z=z, w=w)

    def tfm(t_ns, parent, child, xyz, q):
        return T["geometry_msgs/msg/TransformStamped"](
            header=hdr(t_ns, parent), child_frame_id=child,
            transform=T["geometry_msgs/msg/Transform"](translation=vec(*xyz), rotation=quat(*q)))

    w, h = 8, 6
    t0 = 1_800_000_000 * 1_000_000_000
    with Writer(path, version=9, storage_plugin=StoragePlugin.MCAP) as wr:
        c = {name: wr.add_connection(name, typ, typestore=ts) for name, typ in (
            ("/robot_0/camera/rgb", "sensor_msgs/msg/Image"),
            ("/robot_0/camera/depth", "sensor_msgs/msg/Image"),
            ("/robot_0/camera/camera_info", "sensor_msgs/msg/CameraInfo"),
            ("/robot_0/odom", "nav_msgs/msg/Odometry"),
            ("/tf", "tf2_msgs/msg/TFMessage"),
            ("/tf_static", "tf2_msgs/msg/TFMessage"))}

        def put(topic, msg, t):
            wr.write(c[topic], t, ts.serialize_cdr(msg, c[topic].msgtype))

        put("/tf_static", T["tf2_msgs/msg/TFMessage"](transforms=[
            tfm(t0, "robot_0/camera_link", "robot_0/camera_color_optical_frame", (0, 0, 0),
                (-0.5, 0.5, -0.5, 0.5))]), t0)
        for i in range(n):
            t = t0 + i * 66_666_667
            put("/tf", T["tf2_msgs/msg/TFMessage"](transforms=[
                tfm(t, "robot_0/base_link", "robot_0/camera_link", (0.1, 0, 0.5), (0, 0, 0, 1)),
                tfm(t, "robot_0/odom", "robot_0/base_link", (0.01 * i, 0, 0), (0, 0, 0, 1))]), t)
            rgb = np.full((h, w, 3), i, np.uint8)
            rgb[0, 0] = (255, 0, 0)
            put("/robot_0/camera/rgb", T["sensor_msgs/msg/Image"](
                header=hdr(t, "robot_0/camera_color_optical_frame"), height=h, width=w,
                encoding="rgb8", is_bigendian=0, step=w * 3, data=rgb.reshape(-1)), t + 1000)
            if i != drop_depth:
                d = np.full((h, w), 1000 + i, np.uint16)
                put("/robot_0/camera/depth", T["sensor_msgs/msg/Image"](
                    header=hdr(t, "robot_0/camera_color_optical_frame"), height=h, width=w,
                    encoding="16UC1", is_bigendian=0, step=w * 2,
                    data=d.view(np.uint8).reshape(-1)), t + 2000)
            put("/robot_0/camera/camera_info", T["sensor_msgs/msg/CameraInfo"](
                header=hdr(t, "robot_0/camera_color_optical_frame"), height=h, width=w,
                distortion_model="plumb_bob", d=np.zeros(5),
                k=np.array([600.0, 0, 4, 0, 601.0, 3, 0, 0, 1]), r=np.eye(3).reshape(-1),
                p=np.zeros(12), binning_x=0, binning_y=0,
                roi=T["sensor_msgs/msg/RegionOfInterest"](x_offset=0, y_offset=0, height=0, width=0,
                                                          do_rectify=False)), t + 3000)
            put("/robot_0/odom", T["nav_msgs/msg/Odometry"](
                header=hdr(t, "robot_0/odom"), child_frame_id="robot_0/base_link",
                pose=T["geometry_msgs/msg/PoseWithCovariance"](
                    pose=T["geometry_msgs/msg/Pose"](
                        position=T["geometry_msgs/msg/Point"](x=0.01 * i, y=0.0, z=0.0),
                        orientation=quat()), covariance=np.zeros(36)),
                twist=T["geometry_msgs/msg/TwistWithCovariance"](
                    twist=T["geometry_msgs/msg/Twist"](linear=vec(), angular=vec()),
                    covariance=np.zeros(36))), t + 4000)
    return t0


@pytest.fixture
def recording(tmp_path):
    out = tmp_path / "run1"
    out.mkdir()
    _write_bag(out / "bag")
    (out / "manifest.json").write_text(json.dumps({"name": "run1", "robot_id": "robot_0"}))
    return out


def test_info_reads_metadata_and_deep_scan(recording, capsys):
    assert rec.main(["info", str(recording)]) == 0
    assert "/robot_0/camera/rgb" in capsys.readouterr().out
    assert rec.main(["info", str(recording), "--deep"]) == 0
    out = capsys.readouterr().out
    assert "12 rgb, 11 depth, 11 pairs" in out
    s = json.loads((recording / "summary.json").read_text())
    assert s["topics"]["/robot_0/camera/rgb"]["rate_hz"] == pytest.approx(15.0, rel=0.01)
    assert s["topics"]["/robot_0/camera/camera_info"]["k"][0] == 600.0
    assert s["topics"]["/robot_0/camera/depth"]["encoding"] == "16UC1"


def test_export_writes_a_tum_sequence(recording, tmp_path):
    cv2 = pytest.importorskip("cv2")
    import yaml
    out = tmp_path / "tum"
    assert rec.main(["export", str(recording), "--out", str(out), "--every", "2"]) == 0
    rgb = [line.split() for line in (out / "rgb.txt").read_text().splitlines() if line[:1] != "#"]
    # 11 pairs (frame 5 lost its depth), every 2nd kept
    assert len(rgb) == 6
    img = cv2.imread(str(out / rgb[0][1]))[:, :, ::-1]
    assert tuple(img[0, 0]) == (255, 0, 0)
    dep = [line.split() for line in (out / "depth.txt").read_text().splitlines() if line[:1] != "#"]
    d = cv2.imread(str(out / dep[1][1]), cv2.IMREAD_UNCHANGED)
    assert d.dtype == np.uint16 and d[0, 0] == (1000 + 2) * 5  # frame 2, TUM 5000/m
    cam = yaml.safe_load((out / "camera.yaml").read_text())
    assert cam["fx"] == 600.0 and cam["depth_scale"] == 5000 and cam["width"] == 8
    head = [line.split() for line in (out / "camera_in_base.txt").read_text().splitlines() if line[:1] != "#"]
    assert len(head) == 6 and [float(v) for v in head[0][1:4]] == [0.1, 0.0, 0.5]
    odom = [line.split() for line in (out / "odom.txt").read_text().splitlines() if line[:1] != "#"]
    assert len(odom) == 12 and float(odom[-1][1]) == pytest.approx(0.11)
    assert rec.main(["export", str(recording), "--out", str(tmp_path / "mm"), "--depth-mm",
                     "--max-frames", "1"]) == 0
    assert yaml.safe_load((tmp_path / "mm" / "camera.yaml").read_text())["depth_scale"] == 1000


def test_process_label_survives_rewritten_argv0():
    assert rec.process_label(["/opt/google/chrome/chrome --type=renderer --lang=en-US"]) == "chrome"


def test_map_db_is_never_read_while_rtabmap_runs(tmp_path, monkeypatch):
    import sqlite3
    import subprocess
    db = tmp_path / "live.db"
    with sqlite3.connect(db) as c:
        c.execute("create table t (x)")
        c.execute("insert into t values (1)")
    calls = []

    def fake_run(argv, **kw):
        calls.append(argv[0])
        if argv[0] == "pgrep":
            return subprocess.CompletedProcess(argv, 0)          # rtabmap is up
        (tmp_path / "live.db.back").write_bytes(db.read_bytes())  # what its backup service does
        return subprocess.CompletedProcess(argv, 0)

    monkeypatch.setattr(rec.subprocess, "run", fake_run)
    monkeypatch.setattr(rec, "backup_sqlite", lambda *a: pytest.fail("read the live DB"))
    assert rec.copy_map_db(db, tmp_path / "out.db", "robot_0", 10).startswith("ok")
    assert calls == ["pgrep", "ros2"] and not (tmp_path / "live.db.back").exists()
    assert sqlite3.connect(tmp_path / "out.db").execute("select x from t").fetchone() == (1,)

    monkeypatch.setattr(rec.subprocess, "run", lambda argv, **kw: subprocess.CompletedProcess(argv, 1))
    monkeypatch.setattr(rec, "backup_sqlite", lambda src, dst, t: "ok")   # rtabmap down
    assert rec.copy_map_db(db, tmp_path / "o2.db", "robot_0", 10) == "ok"


def _rows():
    def row(t, procs, cores=(50.0, 100.0)):
        return {"t": t, "load": ["9.5", "9", "8"], "procs": procs,
                "cpu": {"cpu": sum(cores) / len(cores), **{f"cpu{i}": c for i, c in enumerate(cores)}}}
    ctl = lambda cpu, pid=10: {"pid": pid, "name": "controller_server", "cpu": cpu, "rss_mb": 1.0}
    slam = {"pid": 20, "name": "rtabmap", "cpu": 90.0, "rss_mb": 1.0}
    return [
        {"t": 100.0, "load": ["9", "9", "8"], "procs": [], "cpu": {}},   # the first sample: no interval yet
        row(101.0, [ctl(40.0), slam]),
        row(102.0, [ctl(20.0), ctl(10.0, pid=11), slam]),               # two with one name add up
        row(103.0, [slam]),                                             # unlisted counts as 0
    ]


def test_load_summary_means_per_name_and_totals_the_nav_path(tmp_path):
    (tmp_path / "system.jsonl").write_text(
        "\n".join(json.dumps(r) for r in _rows()) + '\n{"t": 104.0, "cpu": {"cp')   # cut short
    rows = rec.read_system(tmp_path)
    assert [r["t"] for r in rows] == [101.0, 102.0, 103.0]
    s = rec.load_summary(rows)
    assert s["samples"] == 3 and s["n_cores"] == 2 and s["cores_busy"] == 1.5 and s["load1"] == 9.5
    assert s["procs"]["controller_server"] == {"mean": pytest.approx(70 / 3, abs=0.05), "peak": 40.0}
    assert s["procs"]["rtabmap"]["mean"] == 90.0
    assert s["nav_path"] == s["procs"]["controller_server"]["mean"]     # SLAM is not navigation
    assert rec.load_summary(rows, start_s=1.0)["samples"] == 2
    assert rec.load_summary(rows, end_s=1.0)["procs"]["controller_server"]["mean"] == 35.0
    assert rec.load_summary([])["samples"] == 0


def test_missed_rates_counts_inside_the_window():
    log = (
        "[controller_server-7] [WARN] [1733580001.500000000] [robot_0.controller_server]: "
        "Control loop missed its desired rate of 10.0000 Hz. Current loop rate is 6.1 Hz.\n"
        "[controller_server-7] [WARN] [1733580002.500000000] [robot_0.controller_server]: "
        "Control loop missed its desired rate of 10.0000 Hz. Current loop rate is 7.0 Hz.\n"
        "[planner_server-8] [WARN] [1733580002.600000000] [robot_0.global_costmap.global_costmap]: "
        "Map update loop missed its desired rate of 2.0000Hz... the loop actually took 0.9 seconds\n"
        "[controller_server-7] [INFO] [1733580002.700000000] [robot_0.controller_server]: Reached the goal!\n"
    )
    assert rec.missed_rates(log) == {"robot_0.controller_server": 2,
                                     "robot_0.global_costmap.global_costmap": 1}
    assert rec.missed_rates(log, 1733580002.0, 1733580003.0)["robot_0.controller_server"] == 1
    assert rec.missed_rates(log, 1733590000.0) == {}


def test_load_prints_one_recording_and_compares_two(tmp_path, capsys):
    for name, scale in (("before", 1.0), ("after", 0.5)):
        d = tmp_path / name
        d.mkdir()
        rows = _rows()
        for r in rows:
            for p in r["procs"]:
                if p["name"] == "controller_server":
                    p["cpu"] *= scale
        (d / "system.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        (d / "manifest.json").write_text(json.dumps({"name": name, "git": {"describe": "abc", "branch": "b"}}))
    assert rec.main(["load", str(tmp_path / "before")]) == 0
    out = capsys.readouterr().out
    assert "before  2 s, 3 samples  git abc on b" in out and "*controller_server" in out
    assert "no bringup.log" in out
    assert rec.main(["load", str(tmp_path / "before"), str(tmp_path / "after"),
                     "--json", str(tmp_path / "cmp.json")]) == 0
    out = capsys.readouterr().out
    line = next(ln for ln in out.splitlines() if "controller_server" in ln)
    a, b, d = (float(v) for v in line.split()[-3:])
    assert (a, b) == (23.3, 11.7) and d == pytest.approx(b - a)
    assert len(json.loads((tmp_path / "cmp.json").read_text())) == 2
    assert rec.main(["load", str(tmp_path)]) == 2      # no system.jsonl there


def test_the_nav_path_is_always_sampled():
    """`load` can only total what every sample lists: each nav process must be in WATCH."""
    for name in rec.NAV_PATH:
        assert any(w in name for w in rec.WATCH), name
