"""The event stream metrics consume — the seam between ROS and scoring.

Metrics never subscribe to ROS. simtest/probe.py turns topics into plain
events (dicts), and the same events are written to the run's events.jsonl.gz.
That is what makes a metric's definition editable after the fact: change how
something is calculated, bump the metric's version, and
`scripts/simtest.py rescore RUN_DIR` replays the recorded stream through the
new code — no sim, no GPU, identical inputs.

Every event is {"s": STREAM, "t": SECONDS, ...payload}. `t` is SIM seconds
since the test's t0 (when the probe restarted the world clock — see
simtest/world.py "ACTOR TIME"), so actor poses, goal timings and every
metric share one clock. Events before t0 are never delivered.

STREAMS documents each one. A metric declares the streams it reads
(Metric.streams); the probe subscribes to their union, plus the always-on
control streams, and records everything it delivers. The QoS of every topic
behind a stream is chosen HERE, centrally, rather than by each metric — the
invariant that matters (CLAUDE.md: a RELIABLE image subscriber kills Isaac's
image writers) is then enforced in one place: no stream is an image.
"""
from __future__ import annotations

import base64
import gzip
import json
import zlib
from pathlib import Path

STREAMS = {
    "start": "t0 marker: {wall, sim} — once, first event of every run",
    "end": "last event: {reason, sim_s, wall_s}",
    "gt": "/sim/ground_truth, 10 Hz: {wt, robots: {rid: {x,y,yaw}}, "
          "actors: {id: {x,y,yaw,vx,vy,moving}}, "
          "packages: {id: {x,y,z(bottom),yaw,held_by: rid|null}}, "
          "magnet: {rid: {energized, held, tcp, approach, nearest}}}",
    "goal": "probe-sent Nav2 goals: {rid, goal_id, state: sent|accepted|rejected|"
            "succeeded|aborted|canceled|timeout, pose: [x,y,yaw]}",
    "dispatch": "probe-sent task_manager tasks: {rid, task_id, pickup, dropoff, "
                "package?, place?: {x,y,z,yaw}} (a leg is a name, a pose dict or null)",
    "task": "/<rid>/task_status JSON: {rid, task_id, state, ...}",
    "explore": "/<rid>/explore_status JSON (throttled to 1 Hz): {rid, state, ...}",
    "map": "/map OccupancyGrid, throttled (default every 5 sim-s, plus the last): "
           "{grid: MapGrid}",
    "dyn": "/<rid>/dynamic_obstacles in the map frame, <=5 Hz, 0.1 m voxels: "
           "{rid, pts: [[x, y], ...]}",
    "trk": "/<rid>/obstacle_tracks in the map frame, <=5 Hz: {rid, stamp, tracks: "
           "[{id, moving, hits, pos: [x, y], vel: [vx, vy], cov: [sxx, sxy, syy], "
           "pred: [[h_s, x, y], ...], modes: [{kind, w, pts: [[h_s, x, y, sigma], ...]}], "
           "extent_m, height_m}]}",
    "recon": "/fleet/recon_cloud (the fused 3D reconstruction, map frame), throttled "
             "(every 10 sim-s, plus the last), as occupied 0.1 m voxels: {cloud: VoxelCloud}",
    "detect": "/<rid>/packages (nodes/package_detector.py), throttled to 2 Hz, map frame: "
              "{rid, plates: [{x, y, z, nx, ny, nz, conf}]} — each plate's centre and "
              "OUTWARD normal, what the pick controller aims at (no image data)",
    # fleetsim only (docs/fleetsim.md): the headless fleet sim records these
    # alongside start/end/gt/dispatch/task, which keep the schema above.
    "announce": "fleetsim: a task the gateway announced: {task_id, pickup, dropoff}",
    "task_bound": "fleetsim, right after each announce (since 2026-11-26): {task_id, lb_s, "
                  "drive_m} — the task's lower bound on its delivery time (the shortest "
                  "drive pickup -> dropoff on the true layout at max speed, plus both "
                  "dwells); both null when the true layout has no path",
    "contact": "fleetsim: a body contact: {rid, kind: robot|static|actor, other, x, y}",
    "nav": "fleetsim: local-layer / planner event: {rid, event: replan|blocked|unblocked|"
           "gave_up|plan_failed|recovery|empty_shelf|yield|yield_end|yield_timeout, cause?, "
           "by?: robot|actor|notice|bump, after_s?, to?}; with traffic.passages also "
           "pass_claim|pass_release|pass_enter|pass_exit|pass_hold|pass_hold_end|"
           "pass_hold_timeout, box: [x0, y0, x1, y1] (the passage), inside?",
    "net": "fleetsim, 1 Hz: {model, kinds: {kind: {sent, delivered, lost, bytes, p50_ms, "
           "p95_ms, msgs, air_ms (radio)}}, load_max, load_mean, over_cap, reach_frac, hops_max; "
           "record.net_nodes (since 2026-11-26): node_kinds: {kind: {sent, bytes, lost, rx, "
           "rx_bytes: [per node]}}, and on the radio node_load, node_air: [per node], ogm_air}. "
           "sent counts copies (one per recipient), msgs the sends; node 0 is the gateway",
    "belief": "fleetsim: each robot's map vs the truth: {free_cells, cell_m, robots: {rid: "
              "{known_free, wrong_free, wrong_occ, known}}}",
    "board": "fleetsim: the gateway's task board, counted: {tasks: {state: n}, alarms, "
             "robots_alive}",
    "disturb": "fleetsim: an injected failure starting (on: true) or ending",
    "map_learn": "fleetsim (since 2026-11-26): a blockage reached one robot's own map: {rid, "
                 "blockage (disturbance index), on (it appeared / it cleared), after_s (null: "
                 "never, while it stood), how: sensed|shared|truth|already, and for an appearance "
                 "path_s (when its path first ran into it while it didn't know; null if never), "
                 "for a clear ghost_s (null: its map had it at the clear; else when its map took "
                 "the gone pallet in from a stale peer)}. fleetsim/maplearn.py",
    "map_pub": "fleetsim (map_share.events): an event-driven map publish: {rid, tiles, cells}",
    "path": "fleetsim (record.paths): a robot's planned path, on every plan; pts [] when it "
            "has none: {rid, purpose: task|home, pts: [[x, y], ...]}. The replay draws it; "
            "`utilisation` reads it for going home and for when a failed plan recovers",
    # fleetsim, for the operator view's replay (fleetsim/replay.py); no metric reads them.
    "world": "fleetsim, once after start: {grid: MapGrid JSON (0 free / 100 occupied), "
             "waypoints: {name: [x, y]}, homes: {rid: [x, y]}, gateway: [x, y], body_r, "
             "actors: {id: radius}}",
    "links": "fleetsim, radio network only: usable one-hop links: {links: [[node_a, node_b, "
             "snr_db], ...]}; node 0 is the gateway, robot_N is node N+1",
    "belief_map": "fleetsim: one robot's own map (record.belief_maps): {rid, grid: MapGrid "
                  "JSON, -1 unknown / 0 free / 100 occupied}",
}

# Recorded on every run whether or not a metric asks, so a NEW metric can be
# scored against old runs. `dyn` and `trk` are opt-in (metric or `record:`) —
# they are the streams whose size scales with the scene.
ALWAYS_RECORDED = frozenset({"start", "end", "gt", "goal", "dispatch", "task",
                             "explore", "map", "detect"})


class MapGrid:
    """An OccupancyGrid's data as int8 numpy, row 0 at origin y (ROS order)."""

    __slots__ = ("width", "height", "resolution", "ox", "oy", "data")

    def __init__(self, width, height, resolution, ox, oy, data):
        import numpy as np

        self.width, self.height = int(width), int(height)
        self.resolution, self.ox, self.oy = float(resolution), float(ox), float(oy)
        self.data = np.asarray(data, dtype=np.int8).reshape(self.height, self.width)

    def key(self) -> tuple:
        return (self.width, self.height, round(self.resolution, 6),
                round(self.ox, 4), round(self.oy, 4))

    def cell_centres(self):
        """(xs, ys) world coordinates of every cell centre, each (h, w)."""
        import numpy as np

        xs = self.ox + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.oy + (np.arange(self.height) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)

    def to_json(self) -> dict:
        raw = self.data.astype("int8").tobytes()
        return {"w": self.width, "h": self.height, "res": self.resolution,
                "ox": self.ox, "oy": self.oy,
                "z": base64.b64encode(zlib.compress(raw, 6)).decode("ascii")}

    @classmethod
    def from_json(cls, obj: dict) -> "MapGrid":
        import numpy as np

        raw = zlib.decompress(base64.b64decode(obj["z"]))
        return cls(obj["w"], obj["h"], obj["res"], obj["ox"], obj["oy"],
                   np.frombuffer(raw, dtype=np.int8))


class VoxelCloud:
    """A point cloud as its set of occupied voxels (int ijk, `voxel` metres).
    The fused reconstruction is ~200k points; as unique 0.1 m voxels, int16 and
    zlib'd, one sample is tens of kB in events.jsonl.gz instead of megabytes."""

    __slots__ = ("voxel", "ijk")

    def __init__(self, voxel, ijk):
        import numpy as np

        self.voxel = float(voxel)
        self.ijk = np.asarray(ijk, dtype=np.int16).reshape(-1, 3)

    @classmethod
    def from_points(cls, xyz, voxel: float = 0.1) -> "VoxelCloud":
        import numpy as np

        xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        ijk = np.unique(np.floor(xyz / voxel).astype(np.int64), axis=0)
        ijk = ijk[(np.abs(ijk) < 32767).all(axis=1)]
        return cls(voxel, ijk)

    def centres(self):
        return (self.ijk.astype("float64") + 0.5) * self.voxel

    def to_json(self) -> dict:
        raw = self.ijk.astype("<i2").tobytes()
        return {"v": self.voxel, "z": base64.b64encode(zlib.compress(raw, 6)).decode("ascii")}

    @classmethod
    def from_json(cls, obj: dict) -> "VoxelCloud":
        import numpy as np

        raw = zlib.decompress(base64.b64decode(obj["z"]))
        return cls(obj["v"], np.frombuffer(raw, dtype="<i2"))


def encode(ev: dict) -> str:
    if ev.get("s") == "map":
        ev = {**ev, "grid": ev["grid"].to_json()}
    elif ev.get("s") == "recon":
        ev = {**ev, "cloud": ev["cloud"].to_json()}
    return json.dumps(ev, separators=(",", ":"))


def decode(line: str) -> dict:
    ev = json.loads(line)
    if ev.get("s") == "map":
        ev["grid"] = MapGrid.from_json(ev["grid"])
    elif ev.get("s") == "recon":
        ev["cloud"] = VoxelCloud.from_json(ev["cloud"])
    return ev


class Recorder:
    """Append-only events.jsonl.gz writer."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self._fh = gzip.open(self.path, "wt", encoding="utf-8")
        self.count = 0

    def write(self, ev: dict) -> None:
        self._fh.write(encode(ev) + "\n")
        self.count += 1

    def close(self) -> None:
        self._fh.close()


def read(path: Path):
    """Yield the events of a recorded run, in order."""
    with gzip.open(path, "rt", encoding="utf-8") as fh:
        for line in fh:
            if line.strip():
                yield decode(line)


def recorded_streams(path: Path) -> set[str]:
    return {ev["s"] for ev in read(path)}
