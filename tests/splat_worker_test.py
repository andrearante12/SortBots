"""splat/worker.py job flow, and serve.py's map-download side of it.

No GPU, no ROS, no torch: rtabmap-export is replaced by a synthetic export
(tests/splat_helpers.py) and train.py by a tiny script that writes what the
real one does. The remote path runs against a REAL webui/serve.py subprocess
with a seeded map library — the same pull the workstation does from the Jetson.
"""
import hashlib
import json
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import worker as W  # noqa: E402  (first: it puts scripts/ on sys.path)
import extract  # noqa: E402
import maps_lib  # noqa: E402
from splat_helpers import make_export  # noqa: E402

DB_BYTES = b"SQLite format 3\0" + bytes(4080)

FAKE_TRAIN = """
import json, sys, pathlib
out = pathlib.Path(sys.argv[2])
t = json.loads((pathlib.Path(sys.argv[1]) / "transforms.json").read_text())
(out / "model.splat").write_bytes(bytes(32 * len(t["frames"])))
(out / "progress.json").write_text(json.dumps({"step": 10, "iters": 10, "psnr": 30.0,
                                               "gaussians": len(t["frames"])}))
"""


def seed_map(maps_dir: Path, name: str, *, state="complete", robots=("robot_0",)):
    d = maps_dir / name
    d.mkdir(parents=True)
    dbs = {}
    for i, rid in enumerate(robots):
        f = "map.db" if i == 0 else f"map_{rid}.db"
        (d / f).write_bytes(DB_BYTES)
        dbs[rid] = {"file": f, "bytes": len(DB_BYTES), "state": state,
                    "sha256": hashlib.sha256(DB_BYTES).hexdigest()}
    (d / "map.json").write_text(json.dumps({
        "schema": 1, "name": name, "title": name, "description": "",
        "created": "2026-10-10T00:00:00Z", "updated": "2026-10-10T00:00:00Z",
        "scene": "nvidia", "robot_ids": list(robots), "primary_robot_id": robots[0],
        "source": {}, "grid": None, "coverage": None, "dbs": dbs,
        "db_state": state, "versions": {},
    }))


@pytest.fixture
def env(tmp_path, monkeypatch):
    maps_dir = tmp_path / "maps"
    maps_dir.mkdir()
    monkeypatch.setattr(maps_lib, "MAPS_DIR", maps_dir)
    monkeypatch.setattr(W, "GPU_POLL_S", 0.01)
    monkeypatch.setattr(W, "HEADROOM_BYTES", 0)
    exports, export_opts = [], []

    def fake_export(db, out_dir, prefix, log, timeout=3600, *, backend="python", poses="auto",
                    realign=None):
        assert Path(db).read_bytes() == DB_BYTES       # local or downloaded, intact
        exports.append((Path(db), prefix))
        export_opts.append({"backend": backend, "poses": poses, "realign": realign})
        make_export(out_dir, prefix, {1: (0, 0, 1.2), 2: (1, 0, 1.2)})
        return {"poses": "optimized" if poses == "auto" else poses, "frames": 2}

    monkeypatch.setattr(extract, "run_export", fake_export)
    script = tmp_path / "fake_train.py"
    script.write_text(FAKE_TRAIN)
    cfg = {"worker": {"keep_dataset": False, "wait_for_isaac": True},
           "dataset": {"init_points": 1000}}

    def make(isaac=lambda: False):
        return W.Worker(cfg, tmp_path / "splats", isaac_check=isaac,
                        train_argv=lambda ds, job: [sys.executable, str(script), str(ds), str(job.dir)])

    return {"maps": maps_dir, "make": make, "exports": exports, "export_opts": export_opts,
            "cfg": cfg, "root": tmp_path / "splats"}


def run_next(worker):
    job = worker.queue.pop(0)
    worker.run_job(job)
    return job


def test_local_job_end_to_end(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    assert job.result["psnr"] == 30.0
    assert (job.dir / "model.splat").stat().st_size == 64
    # Local DB read in place, not copied.
    assert env["exports"] == [(env["maps"] / "warehouse" / "map.db", "robot_0")]
    # No `extract:`/`dataset.poses` in the config: auto backend, auto poses.
    assert env["export_opts"][0]["poses"] == "auto"
    assert env["export_opts"][0]["backend"] in ("python", "rtabmap-export")
    # Intermediates cleaned up; the model and log stay.
    assert not (job.dir / "export").exists() and not (job.dir / "dataset").exists()
    assert (job.dir / "job.log").is_file()
    assert [s["job"] for s in w.splats()] == [job.id]
    assert w.splat_file("warehouse", "latest") == job.dir / "model.splat"
    assert w.splat_file("warehouse", job.id) == job.dir / "model.splat"
    assert w.splat_file("other", job.id) is None


def test_fleet_map_exports_every_robot(env):
    seed_map(env["maps"], "fleet", robots=("robot_0", "robot_1"))
    w = env["make"]()
    w.submit("fleet")
    job = run_next(w)
    assert job.state == "done", job.error
    assert sorted(p for _, p in env["exports"]) == ["robot_0", "robot_1"]
    assert (job.dir / "model.splat").stat().st_size == 32 * 4


def test_refuses_pending_maps_and_bad_input(env):
    seed_map(env["maps"], "half", state="pending")
    w = env["make"]()
    w.submit("half")
    job = run_next(w)
    assert job.state == "failed" and "pending" in job.error
    for bad in ("../etc", "Warehouse", "", None):
        with pytest.raises(W.JobError):
            w.submit(bad)
    with pytest.raises(W.JobError):
        w.submit("half", iters=5)
    with pytest.raises(W.JobError):
        w.submit("half", source="file:///etc/passwd")


def test_duplicate_submit_rejected_while_queued(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse")
    with pytest.raises(W.JobError):
        w.submit("warehouse")


def test_waits_for_isaac_then_trains(env):
    seed_map(env["maps"], "warehouse")
    checks = iter([True, True, False])
    states = []
    w = env["make"](isaac=lambda: next(checks, False))
    orig = w._set
    w._set = lambda job, state: (states.append(state), orig(job, state))
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done"
    assert states == ["fetching", "extracting", "building", "modeling", "waiting_for_gpu", "training"]


def test_force_skips_the_isaac_wait(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"](isaac=lambda: True)
    w.submit("warehouse", force=True)
    assert run_next(w).state == "done"


def test_cancel_queued_and_waiting(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    job = w.submit("warehouse")
    assert w.cancel(job.id).state == "cancelled" and not w.queue

    w2 = env["make"](isaac=lambda: True)
    job2 = w2.submit("warehouse")
    w2.queue.pop(0)
    t = threading.Thread(target=w2.run_job, args=(job2,))
    t.start()
    for _ in range(200):
        if job2.state == "waiting_for_gpu":
            break
        time.sleep(0.01)
    w2.cancel(job2.id)
    t.join(5)
    assert job2.state == "cancelled"


def test_history_survives_restart(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse")
    done = run_next(w)
    # A job that was mid-flight when the worker died.
    w.submit("warehouse")
    stuck = w.queue.pop(0)
    stuck.state = "training"
    stuck.persist()
    w2 = env["make"]()
    assert w2.jobs[done.id].state == "done"
    assert w2.jobs[stuck.id].state == "failed"
    assert "restarted" in w2.jobs[stuck.id].error
    assert [s["job"] for s in w2.splats()] == [done.id]


def test_anchor_scene_forces_real_on_the_robot():
    # maps.sh records scene "nvidia" by default even on the Jetson.
    assert W.anchor_scene({"scene": "nvidia"}, "real") == "real"
    assert W.anchor_scene({"scene": "primitive"}, "sim") == "primitive"
    assert W.anchor_scene({}, "sim") == "nvidia"


def test_normalize_source():
    assert W.normalize_source(None) == "local"
    assert W.normalize_source("local") == "local"
    assert W.normalize_source("http://jetson-orin:8081/some/page?x=1") == "http://jetson-orin:8081"
    for bad in ("ftp://x", "jetson:8081", "http://", 5):
        with pytest.raises(W.JobError):
            W.normalize_source(bad)


# -------------------------------------------------------------- remote source

def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def robot_dashboard(env):
    """A real webui/serve.py --platform real over the seeded library."""
    port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(REPO / "webui" / "serve.py"), "--platform", "real",
         "--host", "127.0.0.1", "--port", str(port)],
        env={**os.environ, "SORTBOTS_MAPS_DIR": str(env["maps"])},
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    base = f"http://127.0.0.1:{port}"
    for _ in range(100):
        try:
            urllib.request.urlopen(base + "/api/maps", timeout=1)
            break
        except OSError:
            time.sleep(0.05)
    yield base
    proc.kill()
    proc.wait()


def _get(url):
    try:
        with urllib.request.urlopen(url, timeout=5) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_serve_map_db_endpoint(env, robot_dashboard):
    seed_map(env["maps"], "warehouse")
    seed_map(env["maps"], "half", state="pending")
    base = robot_dashboard
    code, body = _get(base + "/api/maps/warehouse/db")
    assert code == 200 and body == DB_BYTES
    assert _get(base + "/api/maps/warehouse/db?robot=robot_0")[0] == 200
    assert _get(base + "/api/maps/warehouse/db?robot=robot_9")[0] == 404
    assert _get(base + "/api/maps/half/db")[0] == 409
    assert _get(base + "/api/maps/nope/db")[0] == 404
    assert _get(base + "/api/maps/..%2F..%2Fetc/db")[0] == 404
    # The platform the worker anchors by, and the worker URL the page uses.
    assert json.loads(_get(base + "/api/maps")[1])["platform"] == "real"
    cfg = json.loads(_get(base + "/api/splat/config")[1])
    assert cfg["platform"] == "real" and cfg["worker_url"].startswith("http")
    # The Reconstruction's short list, for this console's platform only.
    assert cfg["maps"] == ["seh3040", "seh5040", "seh6040_4"] and cfg["default_map"] == "seh5040"


def test_remote_job_pulls_the_db_from_the_robot(env, robot_dashboard):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse", source=robot_dashboard)
    job = run_next(w)
    assert job.state == "done", job.error
    downloaded, prefix = env["exports"][0]
    assert downloaded.parent == job.dir / "db" and prefix == "robot_0"
    assert not (job.dir / "db").exists()            # deleted once exported
    meta = json.loads((job.dir / "job.json").read_text())
    assert meta["source"] == robot_dashboard
    log = (job.dir / "job.log").read_text()
    assert "platform real" in log and "spawn.real" in log


def test_remote_job_rejects_a_torn_download(env, robot_dashboard):
    seed_map(env["maps"], "warehouse")
    m = json.loads((env["maps"] / "warehouse" / "map.json").read_text())
    m["dbs"]["robot_0"]["sha256"] = "0" * 64
    (env["maps"] / "warehouse" / "map.json").write_text(json.dumps(m))
    w = env["make"]()
    w.submit("warehouse", source=robot_dashboard)
    job = run_next(w)
    assert job.state == "failed" and "sha256" in job.error
    assert not list((job.dir).glob("db/*"))


# -------------------------------------------------------------- HTTP surface

def test_http_cors_and_routes(env):
    seed_map(env["maps"], "warehouse")
    W.WORKER = env["make"]()
    W.WORKER.submit("warehouse")
    job = run_next(W.WORKER)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), W.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        req = urllib.request.Request(base + "/api/jobs", method="OPTIONS")
        with urllib.request.urlopen(req) as r:
            assert r.status == 204
            assert r.headers["Access-Control-Allow-Origin"] == "*"
            # The Jetson's page calling a worker on the viewer's laptop (Chrome PNA).
            assert r.headers["Access-Control-Allow-Private-Network"] == "true"
        with urllib.request.urlopen(base + "/api/splats") as r:
            assert r.headers["Access-Control-Allow-Origin"] == "*"
            assert json.loads(r.read())["splats"][0]["job"] == job.id
        code, body = _get(f"{base}/splats/warehouse/latest.splat")
        assert code == 200 and len(body) == 64
        assert _get(f"{base}/splats/warehouse/nope.splat")[0] == 404
        assert _get(f"{base}/splats/..%2Fx/latest.splat")[0] == 404
        code, body = _get(f"{base}/api/jobs/{job.id}/log?offset=0")
        assert code == 200 and "done" in json.loads(body)["text"]
        req = urllib.request.Request(base + "/api/jobs", data=b'{"map": "../x"}', method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req)
            raise AssertionError("expected 400")
        except urllib.error.HTTPError as e:
            assert e.code == 400
    finally:
        srv.shutdown()


def test_extract_backend_auto_is_python_even_with_jazzy(monkeypatch):
    # auto must not depend on the machine: only the python backend picks its poses,
    # and rtabmap-export's optimized graph was 6x less consistent on the sim map
    # (extract.py docstring). rtabmap-export only when asked for by name.
    for jazzy in (False, True):
        monkeypatch.setattr(extract, "jazzy_available", lambda: jazzy)
        assert extract.pick_backend("auto") == "python"
    assert extract.pick_backend("rtabmap-export") == "rtabmap-export"
    assert extract.pick_backend("python") == "python"
    with pytest.raises(ValueError):
        extract.pick_backend("rtabmap")


def test_dataset_poses_reaches_the_export(env):
    seed_map(env["maps"], "warehouse")
    env["cfg"]["dataset"]["poses"] = "odometry"
    env["cfg"]["extract"] = {"backend": "python"}
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    # realign (splat/realign.py) is on unless dataset.realign says otherwise
    assert env["export_opts"] == [{"backend": "python", "poses": "odometry", "realign": True}]
    env["cfg"]["dataset"]["realign"] = {"enabled": False}
    w.submit("warehouse")
    run_next(w)
    assert env["export_opts"][-1]["realign"] == {"enabled": False}


# -- drop models (splat/dropmodel.py, the operator view's Drop point mode) -----------------

def fake_dropmodel(monkeypatch, calls):
    """Stand-in for dropmodel.build: the export here is fake PNGs, nothing to back-project."""
    def build(ds_dir, out_dir, cfg=None, log=print, should_stop=None, poses=None, poses_from=None):
        assert (Path(ds_dir) / "transforms.json").is_file()   # the keyframe set, before cleanup
        calls.append({**(cfg or {}), **({"poses_from": poses_from} if poses is not None else {})})
        out_dir = Path(out_dir)
        (out_dir / "drop.bin").write_bytes(bytes(10 * 3))
        s = {"schema": 1, "count": 3, "voxel": 0.04, "floor_z": 0.04, "surfaces": [{"id": 0}]}
        (out_dir / "drop.json").write_text(json.dumps(s))
        return s
    monkeypatch.setattr(W.dropmodel, "build", build)


def test_drop_job_builds_the_model_and_never_trains(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    env["cfg"]["drop"] = {"with_splat": True, "voxel_m": 0.05}
    w = env["make"](isaac=lambda: True)      # Isaac up: a drop job has no GPU to wait for
    w.submit("warehouse", kind="drop")
    job = run_next(w)
    assert job.state == "done", job.error
    assert job.kind == "drop"
    assert not (job.dir / "model.splat").exists()          # train.py never ran
    assert calls == [{"voxel_m": 0.05}]                     # with_splat is the worker's, not the builder's
    assert job.result == {"voxels": 3, "surfaces": 1, "floor_z": 0.04}
    assert job.to_dict()["drop_url"] == f"/drops/warehouse/{job.id}.json"
    assert [d["job"] for d in w.drops()] == [job.id] and w.drops()[0]["surfaces"] == 1
    assert w.splats() == []
    assert w.drop_file("warehouse", "latest", "bin") == job.dir / "drop.bin"
    assert w.drop_file("warehouse", job.id, "json") == job.dir / "drop.json"
    assert w.drop_file("warehouse", job.id, "ply") is None
    assert w.drop_file("../x", "latest", "json") is None
    assert not (job.dir / "dataset").exists()               # cleaned up as for a splat
    # The kind survives a restart.
    assert env["make"]().jobs[job.id].kind == "drop"



def test_drop_job_min_height_overrides_the_config(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    env["cfg"]["drop"] = {"min_height": 0.3}
    w = env["make"](isaac=lambda: True)
    for bad in (2.0, 0.0, "0.6", True):
        with pytest.raises(W.JobError):
            w.submit("warehouse", kind="drop", min_height=bad)
    w.submit("warehouse", kind="drop", min_height=0.6)
    job = run_next(w)
    assert job.state == "done", job.error
    assert calls == [{"min_height": 0.6}]
    assert job.to_dict()["min_height"] == 0.6
    assert env["make"]().jobs[job.id].min_height == 0.6


def test_drop_job_voxel_size_overrides_the_config(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    env["cfg"]["drop"] = {"voxel_m": 0.04}
    w = env["make"](isaac=lambda: True)
    for bad in (0.005, 0.2, "0.03", True):
        with pytest.raises(W.JobError):
            w.submit("warehouse", kind="drop", voxel_m=bad)
    w.submit("warehouse", kind="drop", voxel_m=0.03)
    job = run_next(w)
    assert job.state == "done", job.error
    assert calls == [{"voxel_m": 0.03}]
    assert job.to_dict()["voxel_m"] == 0.03
    assert env["make"]().jobs[job.id].voxel_m == 0.03

def test_splat_job_builds_a_drop_model_too(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    assert (job.dir / "model.splat").is_file() and (job.dir / "drop.json").is_file()
    assert job.result["psnr"] == 30.0                      # train.py's result, not overwritten
    assert len(calls) == 1


def test_the_drop_model_is_rebuilt_from_the_cameras_training_corrected(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    # A train.py that moved every camera 1 cm, as train.pose_opt does.
    script = env["root"].parent / "pose_train.py"
    script.write_text(FAKE_TRAIN + """
for f in t["frames"]:
    f["transform_matrix"][0][3] += 0.01
(out / "keyframe_poses.json").write_text(json.dumps([f["transform_matrix"] for f in t["frames"]]))
""")
    w = W.Worker(env["cfg"], env["root"], isaac_check=lambda: False,
                 train_argv=lambda ds, job: [sys.executable, str(script), str(ds), str(job.dir)])
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    # Once before training, from the dataset's cameras; once after, from the corrected.
    assert [c.get("poses_from") for c in calls] == [None, job.id]
    assert job.result["psnr"] == 30.0 and job.result["surfaces"] == 1
    # A drop job of the same map takes that splat's cameras: its tops go under that splat.
    w.submit("warehouse", kind="drop")
    drop = run_next(w)
    assert drop.state == "done", drop.error
    assert calls[-1].get("poses_from") == job.id
    assert f"cameras as corrected by {job.id}" in drop.log_path.read_text()
    # ...unless told not to.
    env["cfg"]["drop"] = {"splat_poses": False}
    w = W.Worker(env["cfg"], env["root"], isaac_check=lambda: False,
                 train_argv=lambda ds, job: [sys.executable, str(script), str(ds), str(job.dir)])
    w.submit("warehouse", kind="drop", force=True)
    assert run_next(w).state == "done" and "poses_from" not in calls[-1] and "splat_poses" not in calls[-1]


def test_splat_job_without_drop_when_with_splat_is_false(env, monkeypatch):
    calls = []
    fake_dropmodel(monkeypatch, calls)
    seed_map(env["maps"], "warehouse")
    env["cfg"]["drop"] = {"with_splat": False}
    w = env["make"]()
    w.submit("warehouse")
    assert run_next(w).state == "done" and calls == []


def test_a_failed_drop_model_does_not_fail_the_splat(env):
    # The real builder on the fake export: its PNGs don't decode.
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    assert (job.dir / "model.splat").is_file() and not (job.dir / "drop.json").exists()
    assert "drop model failed" in job.log_path.read_text()
    # ...but it does fail a drop job, which has nothing else to show.
    w.submit("warehouse", kind="drop")
    job = run_next(w)
    assert job.state == "failed" and job.error.startswith("drop model:")


def test_drop_kind_is_checked_and_deduplicated_per_kind(env):
    seed_map(env["maps"], "warehouse")
    w = env["make"]()
    with pytest.raises(W.JobError):
        w.submit("warehouse", kind="mesh")
    w.submit("warehouse")
    w.submit("warehouse", kind="drop")                     # a splat and a drop model may queue together
    with pytest.raises(W.JobError):
        w.submit("warehouse", kind="drop")


def test_http_drop_routes(env, monkeypatch):
    fake_dropmodel(monkeypatch, [])
    seed_map(env["maps"], "warehouse")
    W.WORKER = env["make"]()
    srv = ThreadingHTTPServer(("127.0.0.1", 0), W.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        req = urllib.request.Request(base + "/api/jobs", data=b'{"map": "warehouse", "kind": "drop"}',
                                     method="POST", headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req) as r:
            assert r.status == 201 and json.loads(r.read())["kind"] == "drop"
        job = run_next(W.WORKER)
        with urllib.request.urlopen(base + "/api/drops") as r:
            assert r.headers["Access-Control-Allow-Origin"] == "*"
            d = json.loads(r.read())["drops"]
            assert d[0]["job"] == job.id and d[0]["url"] == f"/drops/warehouse/{job.id}.json"
        code, body = _get(f"{base}/drops/warehouse/latest.json")
        assert code == 200 and json.loads(body)["count"] == 3
        code, body = _get(f"{base}/drops/warehouse/{job.id}.bin")
        assert code == 200 and len(body) == 30
        assert _get(f"{base}/drops/warehouse/nope.json")[0] == 404
        assert _get(f"{base}/drops/warehouse/latest.ply")[0] == 404
        req = urllib.request.Request(base + "/api/jobs", data=b'{"map": "warehouse", "kind": "x"}',
                                     method="POST", headers={"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req)
            raise AssertionError("expected 400")
        except urllib.error.HTTPError as e:
            assert e.code == 400
    finally:
        srv.shutdown()


# -- cleaned splats (splat/clean.py) --------------------------------------------------------
# fake_train's gaussians are all zeros: at the origin, beside fake_dropmodel's three cubes,
# and fully transparent, so only clean's opacity rule decides whether they are kept.

def test_splat_job_writes_a_cleaned_copy_beside_the_raw_one(env, monkeypatch):
    fake_dropmodel(monkeypatch, [])
    seed_map(env["maps"], "warehouse")
    env["cfg"]["clean"] = {"min_opacity": 0.0}
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    assert (job.dir / "model.splat").stat().st_size == 64           # untouched
    assert (job.dir / "model.clean.splat").stat().st_size == 64
    assert job.result["clean"]["kept"] == 2 and job.result["psnr"] == 30.0
    assert job.to_dict()["clean_url"] == f"/splats/warehouse/{job.id}.clean.splat"
    s = w.splats()[0]
    assert s["clean_url"] == f"/splats/warehouse/{job.id}.clean.splat" and s["clean_gaussians"] == 2
    assert w.splat_file("warehouse", "latest", cleaned=True) == job.dir / "model.clean.splat"
    assert w.splat_file("warehouse", job.id, cleaned=True) == job.dir / "model.clean.splat"
    assert w.splat_file("warehouse", "latest") == job.dir / "model.splat"


def test_a_failed_clean_does_not_fail_the_splat(env, monkeypatch):
    fake_dropmodel(monkeypatch, [])
    seed_map(env["maps"], "warehouse")
    w = env["make"]()                      # default min_opacity: nothing survives, clean refuses
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done", job.error
    assert not (job.dir / "model.clean.splat").exists()
    assert "clean failed" in job.log_path.read_text()
    assert "clean_url" not in job.to_dict() and "clean_url" not in w.splats()[0]
    assert w.splat_file("warehouse", "latest", cleaned=True) is None


def test_no_clean_without_a_drop_model_or_when_disabled(env, monkeypatch):
    seed_map(env["maps"], "warehouse")
    env["cfg"]["drop"] = {"with_splat": False}
    w = env["make"]()
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done" and "clean (" not in job.log_path.read_text()
    fake_dropmodel(monkeypatch, [])
    env["cfg"]["drop"] = {"with_splat": True}
    env["cfg"]["clean"] = {"enabled": False, "min_opacity": 0.0}
    w.submit("warehouse")
    job = run_next(w)
    assert job.state == "done" and (job.dir / "drop.json").is_file()
    assert not (job.dir / "model.clean.splat").exists()


def test_http_clean_route(env, monkeypatch):
    fake_dropmodel(monkeypatch, [])
    seed_map(env["maps"], "warehouse")
    env["cfg"]["clean"] = {"min_opacity": 0.0}
    W.WORKER = env["make"]()
    W.WORKER.submit("warehouse")
    job = run_next(W.WORKER)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), W.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        for which in ("latest", job.id):
            code, body = _get(f"{base}/splats/warehouse/{which}.clean.splat")
            assert code == 200 and len(body) == 64
        (job.dir / "model.clean.splat").unlink()
        assert _get(f"{base}/splats/warehouse/latest.clean.splat")[0] == 404
        assert _get(f"{base}/splats/warehouse/latest.splat")[0] == 200
        assert _get(f"{base}/splats/..%2Fx/latest.clean.splat")[0] == 404
    finally:
        srv.shutdown()


# --------------------------------------------------------------------------
# Refine: more training on fixed views, only when asked for
# --------------------------------------------------------------------------

FAKE_REFINE = """
import json, sys, pathlib
out = pathlib.Path(sys.argv[2])
if (out / "fail").exists() or not (pathlib.Path(sys.argv[1]) / "transforms.json").is_file():
    sys.exit(2)
(out / "model.splat").write_bytes(bytes(32 * 7))
p = json.loads((out / "progress.json").read_text())
(out / "progress.json").write_text(json.dumps({**p, "gaussians": 7, "refine": {"psnr_after": 29.0}}))
"""


def refine_worker(env, tmp_path, cfg_refine=None):
    script = tmp_path / "fake_refine.py"
    script.write_text(FAKE_REFINE)
    w = env["make"]()
    if cfg_refine is not None:
        w.cfg = {**w.cfg, "refine": cfg_refine}
    w.refine_argv = lambda ds, job: [sys.executable, str(script), str(ds), str(job.dir)]
    return w


def test_refine_runs_only_when_the_job_or_the_config_asks(env, tmp_path):
    seed_map(env["maps"], "wh")
    w = refine_worker(env, tmp_path)
    w.submit("wh")
    job = run_next(w)
    assert job.state == "done" and "refine" not in job.result
    assert (job.dir / "model.splat").stat().st_size == 32 * 2          # as trained

    w.submit("wh", refine=True)
    job = run_next(w)
    assert job.state == "done" and job.result["refine"] == {"psnr_after": 29.0}
    assert (job.dir / "model.splat").stat().st_size == 32 * 7          # the refined one
    assert "refine (splat/refine.py)" in job.log_path.read_text()
    assert job.to_dict()["refine"] is True

    w = refine_worker(env, tmp_path, {"enabled": True})
    w.submit("wh")
    assert "refine" in run_next(w).result
    w.submit("wh", refine=False)                                         # the job overrides the file
    assert "refine" not in run_next(w).result

    with pytest.raises(W.JobError, match="refine must be"):
        w.submit("wh", refine="yes")


def test_a_failed_refine_leaves_the_splat_as_trained(env, tmp_path):
    seed_map(env["maps"], "wh")
    w = refine_worker(env, tmp_path)
    job = w.submit("wh", refine=True)
    job.dir.mkdir(parents=True, exist_ok=True)
    (job.dir / "fail").write_text("")
    job = run_next(w)
    assert job.state == "done" and "refine" not in job.result
    assert (job.dir / "model.splat").stat().st_size == 32 * 2
    assert "the splat stays as trained" in job.log_path.read_text()


# --- masks of what moves (splat/movers.py) ---------------------------------------

def test_masks_are_built_before_the_drop_model_only_when_enabled(env, monkeypatch):
    order = []
    fake_dropmodel(monkeypatch, order)

    def build(ds_dir, cfg=None, log=print, should_stop=None):
        order.append("masks")
        assert "enabled" not in cfg and cfg["grow_px"] == 4
        return {"frames": 2, "masked": 1, "classes": {"chair": 1}, "pixels_frac": 0.1}
    monkeypatch.setattr(W.movers, "build", build)
    seed_map(env["maps"], "wh")
    w = env["make"]()
    w.submit("wh")
    job = run_next(w)
    assert job.state == "done" and order == [{}] and "masks" not in job.result   # off by default
    order.clear()
    w.cfg = {**w.cfg, "mask": {"enabled": False, "grow_px": 4}}
    w.submit("wh", mask=True)                                     # one job asks, the file says no
    job = run_next(w)
    assert job.state == "done", job.error
    assert order[0] == "masks" and len(order) == 2
    assert job.result["masks"] == {"masked": 1, "frames": 2, "classes": {"chair": 1}}   # survives training
    assert job.result["psnr"] == 30.0 and job.to_dict()["mask"] is True
    order.clear()
    w.cfg = {**w.cfg, "mask": {"enabled": True, "grow_px": 4}}
    w.submit("wh", mask=False)
    assert "masks" not in run_next(w).result and order == [{}]
    with pytest.raises(W.JobError, match="mask must be"):
        w.submit("wh", mask="yes")
    assert "masks: 1/2 keyframes, chair 1" in job.log_path.read_text()


def test_masks_that_cannot_be_built_do_not_fail_the_job(env, monkeypatch):
    fake_dropmodel(monkeypatch, [])

    def build(ds_dir, cfg=None, log=print, should_stop=None):
        (Path(ds_dir) / W.movers.MASK_DIR).mkdir()
        raise W.movers.MoversError("models/yolo_world.onnx is missing")
    monkeypatch.setattr(W.movers, "build", build)
    seed_map(env["maps"], "wh")
    w = env["make"]()
    w.cfg = {**w.cfg, "mask": {"enabled": True}, "worker": {**w.cfg["worker"], "keep_dataset": True}}
    w.submit("wh")
    job = run_next(w)
    assert job.state == "done", job.error
    assert "building unmasked" in job.log_path.read_text()
    assert not (job.dir / "dataset" / W.movers.MASK_DIR).exists()     # no half-written masks


# --------------------------------------------------------------------------
# Fill: painted views trained in, last, only when asked for
# --------------------------------------------------------------------------

FAKE_FILL = """
import json, sys, pathlib
out = pathlib.Path(sys.argv[1])
assert sys.argv[2] == "--dataset" and (pathlib.Path(sys.argv[3]) / "transforms.json").is_file()
assert (out / "model.clean.splat").is_file()        # it is shown the cleaned splat
if (out / "fail").exists():
    sys.exit(1)
(out / "model.splat").write_bytes(bytes(32 * 9))
p = json.loads((out / "progress.json").read_text())
(out / "progress.json").write_text(json.dumps({**p, "gaussians": 9, "fill": {"clips": 3}}))
"""


def fill_worker(env, tmp_path, monkeypatch):
    fake_dropmodel(monkeypatch, [])
    monkeypatch.setattr(W.clean, "build", lambda job_dir, cfg=None, log=print:
                        (job_dir / W.clean.OUT_NAME).write_bytes(b"") or {"kept": 1})
    script = tmp_path / "fake_fill.py"
    script.write_text(FAKE_FILL)
    w = env["make"]()
    w.fill_argv = lambda ds, job: [sys.executable, str(script), str(job.dir), "--dataset", str(ds)]
    return w


def test_fill_runs_last_and_only_when_the_job_or_the_config_asks(env, tmp_path, monkeypatch):
    seed_map(env["maps"], "wh")
    w = fill_worker(env, tmp_path, monkeypatch)
    w.submit("wh")
    job = run_next(w)
    assert job.state == "done" and "fill" not in job.result
    w.submit("wh", fill=True)
    job = run_next(w)
    assert job.state == "done" and job.result["fill"] == {"clips": 3} and job.result["gaussians"] == 9
    text = job.log_path.read_text()
    assert text.index("clean (splat/clean.py)") < text.index("fill (splat/fill.py)")
    assert job.to_dict()["fill"] is True
    w.cfg = {**w.cfg, "fill": {"enabled": True}}
    w.submit("wh")
    assert "fill" in run_next(w).result
    w.submit("wh", fill=False)
    assert "fill" not in run_next(w).result
    with pytest.raises(W.JobError, match="fill must be"):
        w.submit("wh", fill="yes")


def test_a_failed_fill_leaves_the_splat_as_it_was(env, tmp_path, monkeypatch):
    seed_map(env["maps"], "wh")
    w = fill_worker(env, tmp_path, monkeypatch)
    job = w.submit("wh", fill=True)
    job.dir.mkdir(parents=True, exist_ok=True)
    (job.dir / "fail").write_text("")
    job = run_next(w)
    assert job.state == "done" and "fill" not in job.result
    assert (job.dir / "model.splat").stat().st_size == 32 * 2
    assert "the splat stays as it was" in job.log_path.read_text()


# --------------------------------------------------------------------------
# Hide: class labels beside the splat, only when asked for
# --------------------------------------------------------------------------

def fake_hide_vote(monkeypatch, calls):
    def vote(ds_dir, cfg=None, poses=None, log=print, should_stop=None, models=None):
        assert (Path(ds_dir) / "transforms.json").is_file() and "enabled" not in cfg
        calls.append(cfg)
        cubes = np.zeros(1, W.hide.CUBE_DTYPE)      # at the origin, where the fake trainer's gaussians are
        cubes["cls"] = 1
        return cubes, {"schema": 1, "classes": ["chair"], "voxel": 0.05, "frames": 2,
                       "detected": {"chair": 2}, "cubes": {"chair": 1}}
    monkeypatch.setattr(W.hide, "vote", vote)


def test_hide_labels_the_splat_only_when_the_job_or_the_config_asks(env, monkeypatch):
    calls = []
    fake_hide_vote(monkeypatch, calls)
    seed_map(env["maps"], "wh")
    W.WORKER = w = env["make"]()
    w.submit("wh")
    job = run_next(w)
    assert job.state == "done" and not calls and "classes" not in w.splats()[0]
    w.cfg = {**w.cfg, "hide": {"enabled": False, "reach_m": 0.1}}
    w.submit("wh", hide=True)
    job = run_next(w)
    assert job.state == "done", job.error
    assert calls == [{"reach_m": 0.1}] and job.result["hide"] == {"chair": 1} and job.to_dict()["hide"] is True
    n = (job.dir / "model.splat").stat().st_size // 32
    s = w.splats()[0]
    assert s["classes"] == ["chair"] and s["labels_url"] == f"/splats/wh/{job.id}.labels" and "clean_labels_url" not in s
    srv = ThreadingHTTPServer(("127.0.0.1", 0), W.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        for which in ("latest", job.id):
            code, body = _get(f"{base}/splats/wh/{which}.labels")
            assert code == 200 and body == bytes([1]) * n
        assert _get(f"{base}/splats/wh/latest.clean.labels")[0] == 404
        assert _get(f"{base}/splats/wh/latest.splat")[0] == 200
    finally:
        srv.shutdown()
    # Labels that are not this file's (a clean by an older checkout) are not offered.
    (job.dir / "model.labels").write_bytes(bytes(n + 1))
    assert "classes" not in w.splats()[0]
    w.cfg = {**w.cfg, "hide": {"enabled": True}}
    w.submit("wh", hide=False)
    assert "hide" not in run_next(w).result and len(calls) == 1
    with pytest.raises(W.JobError, match="hide must be"):
        w.submit("wh", hide="yes")


def test_a_failed_hide_does_not_fail_the_job(env, monkeypatch):
    def vote(*a, **k):
        raise W.hide.HideError("models/yolo.onnx is missing")
    monkeypatch.setattr(W.hide, "vote", vote)
    seed_map(env["maps"], "wh")
    w = env["make"]()
    w.submit("wh", hide=True)
    job = run_next(w)
    assert job.state == "done" and "hide" not in job.result and "classes" not in w.splats()[0]
    assert "the splat has no classes to hide" in job.log_path.read_text()


def test_gpu_stages_run_on_another_python_when_told(env, monkeypatch):
    # the Jetson Thor (2026-12-12): the worker's python has no torch, the container beside it does
    w = env["make"]()
    job = W.Job(w.root, "warehouse", "local", 300, False)
    ds = job.dir / "dataset"
    monkeypatch.delenv("SORTBOTS_SPLAT_GPU_PYTHON", raising=False)
    assert w._default_train_argv(ds, job)[:2] == [sys.executable, str(W.HERE / "train.py")]
    monkeypatch.setenv("SORTBOTS_SPLAT_GPU_PYTHON", "scripts/splat_gpu.sh --some flag")
    assert w._default_train_argv(ds, job) == ["scripts/splat_gpu.sh", "--some", "flag", str(W.HERE / "train.py"),
                                              str(ds), str(job.dir), "--iters", "300"]
    assert w._default_refine_argv(ds, job)[:4] == ["scripts/splat_gpu.sh", "--some", "flag", str(W.HERE / "refine.py")]
    assert w._default_fill_argv(ds, job)[:4] == ["scripts/splat_gpu.sh", "--some", "flag", str(W.HERE / "fill.py")]
