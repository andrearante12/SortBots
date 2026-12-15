#!/usr/bin/env python3
"""The zone survey: at a pick or drop zone's stage pose, look down round the robot before
the arm and the pick's line-up moves go to work there. The maths is nodes/zone_grid.py.

    task_manager --[[/<id>/zone_survey_cmd: JSON]]--> this node
        {"cmd": "survey", "task_id", "zone": name, "kind": "pick" | "drop", "early": bool}
        (answered ok at once, nothing moved, when skip_reason says so)
        {"cmd": "cancel"}
    this node    --[[/<id>/head_cmd: JointState]]--> arm_driver (sim: Isaac)
    this node    --[[/<id>/zone_survey_result: JSON]]--> task_manager
        {"task_id", "zone", "kind", "ok", "note", "verdict": {...}}
    this node    --[[/<id>/zone_status: JSON, latched]]--> the operator view, a bag
        the verdict, the floor fits per head pose, and the grid as text rows
    this node    --[[/<id>/zone_cloud: PointCloud2, latched, map frame]]--> the surface detector
        every non-self point the survey saw, 1 cm voxels: the input a drop's surface
        detection is meant to read (it is not built here)

WHY. In nav the camera is 15 deg down: the floor comes into view ~1.2-1.7 m ahead, and the
real obstacle band starts 12 cm up. The pick drives the base itself on cmd_vel (pick_core's
line-up: up to 60 cm, backing up included, configs/arm_board.yaml), outside Nav2's costmaps
and its collision monitor. And RTAB-Map adds nothing then: manipulation pauses it, and
real_nav localizes read-only. So the area is looked at here, once, stopped, with the head
tilted down, and the verdict decides whether the task goes on (docs/real-robot.md, "A
package task").

HOW. The robot is stopped (task_manager runs this only after Nav2 reached the stage pose) and
in nav mode, where a /head_cmd still turns the head and arm_driver's live head TF keeps the
camera's transform right. For each head pose in configs/zone_survey.yaml: command it, wait
until /head_state says it is there (no head_state at all, as in the sim: a fixed wait),
settle, take `frames` depth frames, fit the floor, classify, add to the grid. Then the
verdict, and nav mode again, which hands the head back to its nav pose. Wheels that drive
during the survey fail it (base_driver's /base_status); the map pose's own wander while the
head turns is visual odometry, reported as odom_drift, not taken for motion (Survey.add_frame).

The TF listener exists only while a survey runs: decoding all of /tf in Python costs ~20% of
an Orin core with Nav2 up (nodes/obstacle_cloud.py, 2026-11-20).

    python3 nodes/zone_survey.py --robot-id robot_0
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

import zone_grid as zg  # noqa: E402

DEFAULT_CONFIG = REPO / "configs" / "zone_survey.yaml"
BASE_SETTLE_MAX_S = 4.0   # the longest a survey waits for the wheels to stop before its first pose
SURVEY_DEFAULTS = {
    "poses": {"pick": [{"pan_deg": 0.0, "tilt_deg": 67.0}], "drop": [{"pan_deg": 0.0, "tilt_deg": 52.0}]},
    "frames": 5,
    "settle_s": 0.5,
    "head_tol_deg": 2.5,
    "head_timeout_s": 6.0,
    "no_head_state_wait_s": 3.0,
    "capture_timeout_s": 3.0,
    "max_base_move_m": 0.05,
    "max_base_turn_deg": 3.0,
    "cloud_voxel_m": 0.01,
    "cloud_max_points": 200000,
    "gate": True,
    # With the gate off the verdict changes nothing, and a pick survey cost the task ~15-25 s of
    # head poses each zone, twice a task (2026-12-14): run_ungated false answers ok at once
    # instead. skip_early_pick: a pick that task_manager started early, the box seen ahead on the
    # way in, isn't surveyed either (the pick's own head search and lock take over from there).
    "run_ungated": True,
    "skip_early_pick": False,
}


def skip_reason(cfg: dict, cmd: dict) -> str | None:
    """Why a survey command is answered ok without looking, or None to run it."""
    if not cfg["gate"] and not cfg["run_ungated"]:
        return "the gate is off (zone_survey.yaml run_ungated: false)"
    if cmd.get("kind") == "pick" and cmd.get("early") and cfg["skip_early_pick"]:
        return "the box was seen on the way in (skip_early_pick)"
    return None


def load_config(path: Path) -> tuple[dict, dict]:
    """-> (survey settings, zone_grid settings), each over its defaults."""
    try:
        raw = yaml.safe_load(Path(path).read_text()) or {}
    except (OSError, yaml.YAMLError):
        raw = {}
    survey = {**SURVEY_DEFAULTS, **{k: v for k, v in raw.items() if k in SURVEY_DEFAULTS}}
    grid = zg.merged({k: v for k, v in raw.items() if k in zg.DEFAULTS})
    return survey, grid


class Sequencer:
    """The head poses one after another. tick() says what to do; frame() counts a frame taken.
    No ROS and no clock of its own: `now` is passed in (steady seconds)."""

    def __init__(self, poses: list[dict], cfg: dict, now: float):
        self.poses = [(math.radians(float(p.get("pan_deg", 0.0))), math.radians(float(p.get("tilt_deg", 0.0))))
                      for p in poses]
        self.cfg = cfg
        self.k = 0
        self.phase = "move"
        self.t = now
        self.taken = 0
        self.notes: list[str] = []
        self.head_seen = False

    @property
    def done(self) -> bool:
        return self.k >= len(self.poses)

    @property
    def target(self):
        return None if self.done else self.poses[self.k]

    def _next(self, now: float) -> None:
        self.k += 1
        self.phase, self.t, self.taken = "move", now, 0

    def tick(self, now: float, head: tuple | None) -> dict:
        """head: (pan, tilt) radians where the head IS, or None if nothing says.
        -> {"head_cmd": (pan, tilt) | None, "capture": bool, "pose_done": bool}"""
        out = {"head_cmd": None, "capture": False, "pose_done": False}
        if self.done:
            return out
        pan, tilt = self.target
        if self.phase == "move":
            out["head_cmd"] = (pan, tilt)
            if head is not None:
                self.head_seen = True
                there = max(abs(head[0] - pan), abs(head[1] - tilt)) <= math.radians(self.cfg["head_tol_deg"])
                if there:
                    self.phase, self.t = "settle", now
                elif now - self.t > self.cfg["head_timeout_s"]:
                    self.notes.append(f"pose {self.k + 1}: head not there in {self.cfg['head_timeout_s']:.0f} s, skipped")
                    self._next(now)
            elif now - self.t > self.cfg["no_head_state_wait_s"] and not self.head_seen:
                self.phase, self.t = "settle", now     # nothing reports the head (the sim): a fixed wait
            elif self.head_seen and now - self.t > self.cfg["head_timeout_s"]:
                self.notes.append(f"pose {self.k + 1}: head state went quiet, skipped")
                self._next(now)
        elif self.phase == "settle":
            if now - self.t >= self.cfg["settle_s"]:
                self.phase, self.t = "capture", now
                out["capture"] = True
        elif self.phase == "capture":
            out["capture"] = True
            if self.taken >= self.cfg["frames"]:
                out["pose_done"], out["capture"] = True, False
                self._next(now)
            elif now - self.t > self.cfg["capture_timeout_s"]:
                self.notes.append(f"pose {self.k + 1}: {self.taken}/{self.cfg['frames']} frames in "
                                  f"{self.cfg['capture_timeout_s']:.0f} s")
                out["pose_done"], out["capture"] = self.taken > 0, False
                self._next(now)
        return out

    def frame(self) -> None:
        if self.phase == "capture":
            self.taken += 1


class Survey:
    """One survey's accumulation: frames in (base_link points + ranges, the robot's map pose),
    head poses closed one at a time, then the verdict. No ROS."""

    def __init__(self, robot_pose: tuple, T_map_base: np.ndarray, grid_cfg: dict, cfg: dict):
        self.cfg, self.gcfg = cfg, grid_cfg
        self.start = robot_pose
        self.T_map_base = T_map_base
        self.grid = zg.ZoneGrid(robot_pose[:2], grid_cfg)
        self.pose_pts: list[np.ndarray] = []
        self.pose_rng: list[np.ndarray] = []
        self.cloud: list[np.ndarray] = []
        self.fits: list[dict] = []
        self.moved: str | None = None
        self.drift = (0.0, 0.0)        # the most the map pose wandered (m, deg): see add_frame

    def add_frame(self, pts_base: np.ndarray, ranges: np.ndarray, robot_pose: tuple,
                  wheels: str | None = None) -> None:
        """robot_pose: the map pose localization gives now. wheels: base_driver's state
        ("driving" / "idle"), None where nothing reports it (the sim).

        With the wheels reporting, THEY say whether the base moved, and the map pose's change
        is only drift, reported: on the robot a turning head moves the visual odometry's
        estimate though the wheels stand still (4 cm / 4 deg in a 7 s survey, Jetson
        2026-11-29: the live head TF lags the camera by a read, so part of the head's turn
        reads as the body's). Every frame is placed with the START pose, so drift can't
        smear the grid. Without wheel state the pose is all there is to go on."""
        dx = math.hypot(robot_pose[0] - self.start[0], robot_pose[1] - self.start[1])
        dyaw = abs(math.degrees(math.atan2(math.sin(robot_pose[2] - self.start[2]),
                                           math.cos(robot_pose[2] - self.start[2]))))
        self.drift = (max(self.drift[0], dx), max(self.drift[1], dyaw))
        if wheels is not None:
            if wheels == "driving":
                self.moved = "the wheels drove during the survey"
                return
        elif dx > self.cfg["max_base_move_m"] or dyaw > self.cfg["max_base_turn_deg"]:
            self.moved = f"the base moved {dx * 100:.0f} cm / {dyaw:.0f} deg during the survey"
            return
        keep = zg.outside_box(pts_base, self.gcfg["self_box"])
        self.pose_pts.append(pts_base[keep])
        self.pose_rng.append(ranges[keep])

    def close_pose(self, k: int) -> None:
        if not self.pose_pts:
            self.fits.append({"pose": k, "frames": 0})
            return
        pts, rng = np.concatenate(self.pose_pts), np.concatenate(self.pose_rng)
        self.pose_pts, self.pose_rng = [], []
        plane = zg.fit_floor(pts, rng, self.gcfg, seed=k)
        h = zg.heights(pts, plane)
        floor, obst, cliff = zg.classify(h, rng, self.gcfg)
        xy = zg.transform(pts, self.T_map_base)[:, :2]
        self.grid.add(xy, h, floor, obst, cliff)
        self.cloud.append(zg.voxel_down(zg.transform(pts, self.T_map_base), self.cfg["cloud_voxel_m"]))
        self.fits.append({"pose": k, "points": int(len(pts)),
                          "floor_tilt_deg": None if plane is None else round(zg.plane_tilt_deg(plane), 2),
                          "floor_offset_m": None if plane is None else round(plane[2], 4),
                          "floor_inliers": None if plane is None else plane[3],
                          "obstacle_pts": int(obst.sum()), "cliff_pts": int(cliff.sum())})

    def result(self) -> dict:
        v = self.grid.verdict(self.start)
        v["odom_drift"] = {"m": round(self.drift[0], 3), "deg": round(self.drift[1], 2)}
        if not any(f.get("points") for f in self.fits):
            v["ok"], v["note"] = False, "no depth frames reached the survey"
        if self.moved:
            v["ok"], v["note"] = False, self.moved
        return v

    def cloud_points(self) -> np.ndarray:
        if not self.cloud:
            return np.zeros((0, 3), np.float32)
        pts = zg.voxel_down(np.concatenate(self.cloud), self.cfg["cloud_voxel_m"])
        return pts[: self.cfg["cloud_max_points"]]


def parse_cmd(text: str) -> dict | None:
    try:
        cmd = json.loads(text)
    except ValueError:
        return None
    if not isinstance(cmd, dict) or cmd.get("cmd") not in ("survey", "cancel"):
        return None
    if cmd["cmd"] == "survey" and cmd.get("kind") not in ("pick", "drop"):
        return None
    return cmd


# -- the node -----------------------------------------------------------------------------------

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot-id", default="robot_0")
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    a = ap.parse_args(argv)
    rid = a.robot_id
    cfg, gcfg = load_config(a.config)

    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
    from std_msgs.msg import String
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformListener

    from obstacle_cloud import depth_to_metres, quat_matrix

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def mat(tr):
        r, t = tr.transform.rotation, tr.transform.translation
        return quat_matrix(r.x, r.y, r.z, r.w, (t.x, t.y, t.z))

    class ZoneSurvey(Node):
        def __init__(self):
            super().__init__(f"{rid}_zone_survey")
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.head: tuple | None = None
            self.head_at = -1e9
            self.K = None
            self.job: dict | None = None
            self.seq: Sequencer | None = None
            self.survey: Survey | None = None
            self.tf = self._tfl = None
            self.cam_subs = []
            self.last_head_cmd = -1e9
            self.head_pub = self.create_publisher(JointState, f"/{rid}/head_cmd", 10)
            self.mode_pub = self.create_publisher(String, f"/{rid}/robot_mode_cmd", 10)
            self.result_pub = self.create_publisher(String, f"/{rid}/zone_survey_result", 10)
            self.status_pub = self.create_publisher(String, f"/{rid}/zone_status", latched)
            self.cloud_pub = self.create_publisher(PointCloud2, f"/{rid}/zone_cloud", latched)
            self.create_subscription(String, f"/{rid}/zone_survey_cmd", self.on_cmd, 10)
            self.create_subscription(String, f"/{rid}/head_state", self.on_head_state, 10)
            # base_driver's wheels: whether the base really moved (Survey.add_frame)
            self.wheels: str | None = None
            self.wheels_at = -1e9
            self.create_subscription(String, f"/{rid}/base_status", self.on_base_status, 10)
            # Mapping is paused for the survey: the head looks down at bare floor, where visual
            # odometry loses track (12 resets in an 11 s survey, Jetson 2026-11-29) and RTAB-Map
            # would add nodes on a pose that isn't moving with the robot. It resumes once the
            # head is back at its nav pose, on the view odometry last tracked (finish/_release).
            self.map_pause = self.create_client(Empty, f"/{rid}/rtabmap/pause")
            self.map_resume = self.create_client(Empty, f"/{rid}/rtabmap/resume")
            self.mapping_paused = False
            self.head_nav: tuple | None = None
            self.restore: dict | None = None   # the result, held until the head is home
            self.create_timer(0.1, self.step, clock=self.steady)
            self.status({"state": "idle"})
            self.get_logger().info(f"up for {rid}: {len(cfg['poses'].get('pick', []))} pick poses, "
                                   f"{len(cfg['poses'].get('drop', []))} drop poses")

        def now(self) -> float:
            return time.monotonic()

        def status(self, body: dict) -> None:
            self.status_pub.publish(String(data=json.dumps(body, default=str)))

        # -- inputs ------------------------------------------------------------------------------
        def on_head_state(self, m):
            try:
                s = json.loads(m.data)
            except ValueError:
                return
            if isinstance(s, dict) and "pan" in s and "tilt" in s:
                self.head, self.head_at = (float(s["pan"]), float(s["tilt"])), self.now()
            if isinstance(s, dict) and isinstance(s.get("nav"), dict):
                self.head_nav = (float(s["nav"]["pan"]), float(s["nav"]["tilt"]))

        def on_base_status(self, m):
            try:
                s = json.loads(m.data)
            except ValueError:
                return
            if not isinstance(s, dict):
                return
            # wheels_raw (the speeds last sent), not "state": base_driver says "driving" while it
            # HOLDS the board, which is idle_release_s (3 s) past the wheels stopping, so every
            # survey started on Nav2's arrival read as moving (Jetson 2026-11-29)
            if isinstance(s.get("wheels_raw"), list):
                self.wheels = "driving" if any(s["wheels_raw"]) else "idle"
            elif isinstance(s.get("state"), str):
                self.wheels = s["state"]
            else:
                return
            self.wheels_at = self.now()

        def on_cmd(self, m):
            cmd = parse_cmd(m.data)
            if cmd is None:
                self.get_logger().error(f"unusable zone_survey_cmd {m.data!r}")
                return
            if cmd["cmd"] == "cancel":
                if self.job:
                    self.finish(False, "cancelled")
                return
            if self.job:
                self.finish(False, "replaced by a new survey")
            if self.restore:
                self._release()
            why = skip_reason(cfg, cmd)
            if why:
                # nothing moved: no mapping pause, no head poses, no nav-mode request
                body = {"task_id": cmd.get("task_id"), "zone": cmd.get("zone"), "kind": cmd["kind"],
                        "ok": True, "note": f"skipped: {why}", "verdict": None, "elapsed_s": 0.0}
                self.get_logger().info(f"survey {cmd['kind']} zone {cmd.get('zone')!r} skipped: {why}")
                self.status({"state": "skipped", **body})
                self.result_pub.publish(String(data=json.dumps(body, default=str)))
                return
            if self.map_pause.service_is_ready():
                self.map_pause.call_async(Empty.Request())
                self.mapping_paused = True
            poses = cfg["poses"].get(cmd["kind"]) or []
            self.job = {"task_id": cmd.get("task_id"), "zone": cmd.get("zone"), "kind": cmd["kind"],
                        "t0": self.now()}
            self.seq = Sequencer(poses, cfg, self.now())
            self.survey = None
            self.tf = Buffer()
            self._tfl = TransformListener(self.tf, self)
            self.cam_subs = [
                self.create_subscription(CameraInfo, f"/{rid}/camera/camera_info", self.on_info,
                                         qos_profile_sensor_data),
                self.create_subscription(Image, f"/{rid}/camera/depth", self.on_depth, qos_profile_sensor_data),
            ]
            self.get_logger().info(f"survey {cmd['kind']} zone {cmd.get('zone')!r} ({len(poses)} head poses)")
            self.status({"state": "surveying", **self.job, "pose": 1, "poses": len(poses)})

        def on_info(self, m):
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

        def robot_tf(self, frame_id):
            """(base_link <- depth frame, map <- base_link, (x, y, yaw)), latest; None if TF can't."""
            latest = rclpy.time.Time()
            try:
                T_bo = mat(self.tf.lookup_transform(f"{rid}/base_link", frame_id, latest))
                T_mb = mat(self.tf.lookup_transform("map", f"{rid}/base_link", latest))
            except Exception:  # noqa: BLE001 - not up yet, or no map: the frame is skipped
                return None
            yaw = math.atan2(T_mb[1, 0], T_mb[0, 0])
            return T_bo, T_mb, (float(T_mb[0, 3]), float(T_mb[1, 3]), yaw)

        def on_depth(self, m):
            if self.seq is None or self.seq.phase != "capture" or self.K is None:
                return
            got = self.robot_tf(m.header.frame_id)
            if got is None:
                return
            T_bo, T_mb, pose = got
            if self.survey is None:
                self.survey = Survey(pose, T_mb, gcfg, cfg)
            d = depth_to_metres(m.data, m.encoding, m.height, m.width)
            if d is None:
                return
            pts, rng = zg.deproject(d, self.K, gcfg["stride"], gcfg["min_range_m"], gcfg["max_range_m"])
            wheels = self.wheels if self.now() - self.wheels_at < 2.0 else None
            self.survey.add_frame(zg.transform(pts, T_bo), rng, pose, wheels)
            self.seq.frame()

        # -- the loop ----------------------------------------------------------------------------
        def step(self):
            if self.restore is not None:
                return self._restoring()
            if self.seq is None:
                return
            now = self.now()
            # Hold the first head move until the wheels are still. task_manager asks for the
            # survey the moment Nav2 says it arrived, while base_driver is still ramping the
            # wheels down: the first frame read "driving" and the survey failed (Jetson
            # 2026-12-08, 30 ms after "Goal succeeded"). Capped, so a base that never reports
            # still is judged by add_frame as before.
            if (self.survey is None and self.seq.k == 0 and self.seq.phase == "move"
                    and self.wheels == "driving" and now - self.wheels_at < 2.0
                    and now - self.job["t0"] < BASE_SETTLE_MAX_S):
                return
            head = self.head if now - self.head_at < 1.0 else None
            k = self.seq.k
            d = self.seq.tick(now, head)
            if d["head_cmd"] is not None and now - self.last_head_cmd > 0.5:
                js = JointState()
                js.name = ["head_pan_joint", "head_tilt_joint"]
                js.position = [float(d["head_cmd"][0]), float(d["head_cmd"][1])]
                self.head_pub.publish(js)
                self.last_head_cmd = now
            if d["pose_done"] and self.survey is not None:
                self.survey.close_pose(k)
                self.status({"state": "surveying", **self.job, "pose": self.seq.k + 1,
                             "poses": len(self.seq.poses), "fits": self.survey.fits})
            if self.survey is not None and self.survey.moved:
                return self.finish(False, self.survey.moved)
            if self.seq.done:
                if self.survey is None:
                    return self.finish(False, "no depth frame with a map pose (is TF up?)")
                v = self.survey.result()
                ok = bool(v["ok"]) or not cfg["gate"]
                note = v["note"] + ("" if v["ok"] or cfg["gate"] else " (gate off: going on)")
                self.finish(ok, note, v)

        def finish(self, ok: bool, note: str, verdict: dict | None = None):
            job, survey, seq = self.job or {}, self.survey, self.seq
            for s in self.cam_subs:
                self.destroy_subscription(s)
            self.cam_subs = []
            if self._tfl is not None:
                self._tfl.unregister()
            self.tf = self._tfl = None
            self.job = self.seq = self.survey = None
            # nav mode again: arm_driver hands the head back to its nav pose
            self.mode_pub.publish(String(data=json.dumps({"mode": "nav"})))
            notes = list(seq.notes) if seq else []
            body = {"task_id": job.get("task_id"), "zone": job.get("zone"), "kind": job.get("kind"),
                    "ok": ok, "note": "; ".join([note] + notes), "verdict": verdict,
                    "elapsed_s": round(self.now() - job.get("t0", self.now()), 1)}
            # the result waits for the head to be home and mapping to resume (_restoring)
            self.restore = {"body": body, "deadline": self.now() + 5.0, "home_at": None}
            self.get_logger().info(f"survey {job.get('zone')!r}: {'ok' if ok else 'NOT ok'}: {body['note']}")
            status = {"state": "done" if ok else "failed", **body}
            if survey is not None:
                g = survey.grid
                status.update(fits=survey.fits, grid={"origin": [round(v, 3) for v in g.origin],
                                                      "cell_m": g.cell, "n": g.n, "rows": g.as_text()})
                pts = survey.cloud_points()
                self.publish_cloud(pts)
                self.save(job, status, pts)
            self.status(status)

        def _restoring(self):
            """After a survey: wait for the head at its nav pose (head_state), 0.5 s more for
            the live head TF and odometry to settle on it, then resume mapping and answer."""
            r, now = self.restore, self.now()
            home = (self.head is not None and self.head_nav is not None and now - self.head_at < 1.0
                    and max(abs(self.head[0] - self.head_nav[0]), abs(self.head[1] - self.head_nav[1]))
                    <= math.radians(cfg["head_tol_deg"]))
            if home and r["home_at"] is None:
                r["home_at"] = now
            if (r["home_at"] is not None and now - r["home_at"] >= 0.5) or now >= r["deadline"]:
                self._release()

        def _release(self):
            r, self.restore = self.restore, None
            if self.mapping_paused and self.map_resume.service_is_ready():
                self.map_resume.call_async(Empty.Request())
            self.mapping_paused = False
            if r is not None:
                self.result_pub.publish(String(data=json.dumps(r["body"], default=str)))

        def publish_cloud(self, pts: np.ndarray):
            out = PointCloud2()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = "map"
            out.height, out.width = 1, len(pts)
            out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate("xyz")]
            out.is_bigendian, out.is_dense = False, True
            out.point_step, out.row_step = 12, 12 * len(pts)
            out.data = pts.astype(np.float32).tobytes()
            self.cloud_pub.publish(out)

        def save(self, job: dict, status: dict, pts: np.ndarray):
            """data/zones/<zone>.json + .npy: the last survey of each zone, for a look afterwards
            and for the surface detector to start from offline."""
            name = str(job.get("zone") or "zone").replace("/", "_")
            d = REPO / "data" / "zones"
            try:
                d.mkdir(parents=True, exist_ok=True)
                (d / f"{name}.json").write_text(json.dumps({**status, "time": time.strftime("%Y-%m-%d %H:%M:%S")},
                                                           default=str))
                np.save(d / f"{name}.npy", pts)
            except OSError as e:
                self.get_logger().warning(f"couldn't save the survey of {name}: {e}")

    rclpy.init()
    node = ZoneSurvey()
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
    raise SystemExit(main())
