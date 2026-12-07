#!/usr/bin/env python3
"""Share moving-obstacle tracks between robots (issue #62).

A robot that sees a mover tells its peers, so a peer about to turn into a
blind aisle corner slows for a worker its own camera cannot see yet.

    send    /<id>/obstacle_tracks (odom)  ->  /fleet/tracks (map, ~2 Hz)
    receive /fleet/tracks  ->  /<id>/shared_obstacles (PointCloud2, base_link)
                               /<id>/shared_tracks    (JSON, for the probe)

The sender converts with its OWN localisation (map <- <id>/odom): a node
must never look up a peer's TF (nodes/fleet_radio.py). Peers are known only
from /fleet/status, which is also how a robot keeps from broadcasting its
teammates as obstacles.

What a shared track is worth. The receiver ages every track with the same
constant-velocity model the sender's Kalman filter used
(obstacle_detector.cv_predict), so the covariance grows with the time since
the estimate was made, and that covariance is the whole staleness rule:

  - a track is dropped when it is older than ttl_s OR its position sigma has
    grown past max_sigma_m (nobody knows where the mover is any more);
  - nothing else ever removes one. A lost message, a late one, an empty
    one: none of them means "clear". Silence is not evidence.

The cloud is a local-costmap source like predicted_obstacles
(configs/nav2_params.yaml, shared_scan): marking only, so it biases the plan
and nothing more. The robot's own depth and the collision monitor remain the
safety floor and never read this.

Sim only for now: real robots have no map alignment between them yet
(configs/robots.yaml has one `real` entry), and a shared track in the wrong
place is worse than none.

    python3 nodes/track_share.py --robot-id robot_0
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fleet_radio as fr  # noqa: E402
import obstacle_detector as od  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = REPO_ROOT / "configs" / "track_share.yaml"

# Every key is documented in configs/track_share.yaml.
DEFAULTS = {
    "share_hz": 2.0,
    "max_tracks": 8,
    "peer_radius_m": 0.8,
    "min_radius_m": 0.25,
    "rx_hz": 5.0,
    "ttl_s": 2.0,
    "max_sigma_m": 1.0,
    "self_radius_m": 0.7,
    "trust_sender_clock": True,
    "accel_sigma": 1.0,
    "sigma_gain": 1.0,
    "max_radius_m": 1.0,
    "cloud_horizon_s": 1.5,
    "cloud_step_s": 0.1,
    "cloud_cell_m": 0.1,
    "cloud_z_m": 0.5,
    "status_ttl_s": 1.0,
}


def load_config(path: Path | None) -> dict:
    cfg = dict(DEFAULTS)
    if path and path.exists():
        with open(path) as f:
            cfg.update(yaml.safe_load(f) or {})
    return cfg


def rot4(yaw: float) -> np.ndarray:
    """Rotation of a planar [x, y, vx, vy] state by yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    out = np.zeros((4, 4))
    out[:2, :2] = out[2:, 2:] = R
    return out


def outgoing(payload: dict, map_from_world: tuple[float, float, float],
             peers: list[tuple[float, float]], cfg: dict | None = None) -> list[dict]:
    """The tracks of one /<id>/obstacle_tracks payload worth telling peers
    about, converted to `map`.

    map_from_world is (x, y, yaw) of the payload's world_frame (odom) in
    map. Takes confirmed moving tracks and the coasted ones (a mover that
    just left view, Tracker.coasted); drops anything within peer_radius_m of
    a peer's self-reported pose, because that "obstacle" is the peer.
    Most certain first, capped at max_tracks.
    """
    c = {**DEFAULTS, **(cfg or {})}
    if not payload.get("world_frame"):
        # Tracked in base_link (no odom TF): velocities are relative to a
        # moving robot and mean nothing to anyone else.
        return []
    tx, ty, yaw = map_from_world
    R4 = rot4(yaw)
    stamp = float(payload.get("stamp", 0.0))
    seen = [o for o in payload.get("obstacles", [])
            if o.get("moving") and o.get("confirmed") and "cov4" in o]
    out = []
    for o in seen + list(payload.get("coasted", [])):
        x = R4 @ np.array(list(o["pos_w"]) + list(o["vel"]), dtype=float)
        x[0] += tx
        x[1] += ty
        if any(math.hypot(x[0] - px, x[1] - py) <= c["peer_radius_m"] for px, py in peers):
            continue
        P = R4 @ od.untri4(o["cov4"]) @ R4.T
        out.append({"id": int(o["track_id"]),
                    "p": [float(x[0]), float(x[1])], "v": [float(x[2]), float(x[3])],
                    "P": od.tri4(P),
                    "r": max(float(o.get("extent_m", 0.0)) / 2.0, float(c["min_radius_m"])),
                    "t": stamp})
    out.sort(key=lambda tr: tr["P"][0] + tr["P"][4])
    return out[:int(c["max_tracks"])]


class Receiver:
    """Peers' tracks, aged to now. ROS-free; `now` is the node clock in
    seconds (sim time in the sim, so a track ages by how far the mover has
    actually moved, whatever the real-time factor)."""

    def __init__(self, robot_id: str, cfg: dict | None = None):
        self.cfg = {**DEFAULTS, **(cfg or {})}
        self.robot_id = robot_id
        self.tracks: dict[tuple[str, int], dict] = {}
        self.seq: dict[str, int] = {}
        self.rx: dict[str, dict] = {}
        self.lost = 0
        self.stale = 0

    def on_message(self, msg: dict | None, now: float, nbytes: int = 0) -> bool:
        """Take a parsed /fleet/tracks message. False if it was ignored."""
        if msg is None or msg["robot_id"] == self.robot_id:
            return False
        rid, seq = msg["robot_id"], msg["seq"]
        last = self.seq.get(rid)
        if last is not None:
            # Out of order or a duplicate: an older snapshot must not replace
            # a newer one. A sender that restarted counts from 0 again, so a
            # big step back is a new run, not a late packet.
            if seq <= last and last - seq < 50:
                self.stale += 1
                return False
            if seq > last + 1:
                self.lost += seq - last - 1
        self.seq[rid] = seq
        age0 = 0.0
        for tr in msg["tracks"]:
            # When the estimate was made, on OUR clock. With a shared clock
            # (the sim's /clock) the sender's own stamp is exact and counts
            # the transport delay too; without one, all we know is that it
            # was at least `lag` old when it left.
            t0 = tr["t"] if self.cfg["trust_sender_clock"] else now - tr["lag"]
            t0 = min(t0, now)
            key = (rid, tr["id"])
            old = self.tracks.get(key)
            if old is not None and old["t0"] > t0:
                continue
            self.tracks[key] = {
                "x": np.array(tr["p"] + tr["v"], dtype=float),
                "P": od.untri4(tr["P"]), "r": tr["r"], "t0": t0}
            age0 = max(age0, now - t0)
        self.rx[rid] = {"seq": seq, "bytes": int(nbytes), "n": len(msg["tracks"]),
                        "age_s": round(age0, 3), "at": now}
        return True

    def live(self, now: float, self_xy: tuple[float, float] | None = None) -> list[dict]:
        """Every track still worth acting on, predicted to `now`. Expired
        ones are forgotten here; this is the only place a track leaves."""
        c = self.cfg
        out = []
        for key in list(self.tracks):
            tr = self.tracks[key]
            age = now - tr["t0"]
            if age < -1.0:
                # The clock went backwards (a sim restart): nothing from
                # before it can be aged.
                del self.tracks[key]
                continue
            age = max(age, 0.0)
            x, P = od.cv_predict(tr["x"], tr["P"], age, c["accel_sigma"])
            sigma = math.sqrt(max(float(np.linalg.eigvalsh(P[:2, :2])[-1]), 0.0))
            if age > c["ttl_s"] or sigma > c["max_sigma_m"]:
                del self.tracks[key]
                continue
            if self_xy is not None and math.hypot(
                    x[0] - self_xy[0], x[1] - self_xy[1]) <= c["self_radius_m"]:
                # A peer is tracking ME. Kept (I may drive off it and it may
                # turn out to be someone beside me), just not marked.
                continue
            out.append({"from": key[0], "id": key[1],
                        "p": [float(x[0]), float(x[1])], "v": [float(x[2]), float(x[3])],
                        "sigma": sigma, "age": age, "r": tr["r"]})
        return out

    def cloud_points(self, live: list[dict]) -> np.ndarray:
        """(N, 2) map-frame points: each live track's disc swept
        cloud_horizon_s along its velocity from where it is NOW. The disc is
        the mover's footprint widened by sigma_gain sigmas, capped at
        max_radius_m so a poor track can't wall off an aisle."""
        c = self.cfg
        states, obs = [], []
        for tr in live:
            r = min(tr["r"] + c["sigma_gain"] * tr["sigma"], c["max_radius_m"])
            states.append({"moving": True, "hits": 10 ** 6, "pos_w": tr["p"], "vel": tr["v"]})
            obs.append({"extent_m": 2.0 * r})
        return od.predicted_cloud_points(states, obs, {
            "pred_cloud_horizon_s": c["cloud_horizon_s"], "pred_cloud_step_s": c["cloud_step_s"],
            "pred_cloud_cell_m": c["cloud_cell_m"], "pred_cloud_min_radius_m": 0.0,
        }, include_now=True)

    def report(self, live: list[dict], now: float) -> dict:
        return {"stamp": round(now, 3), "frame": "map",
                "tracks": [{"from": t["from"], "id": t["id"],
                            "p": [round(t["p"][0], 3), round(t["p"][1], 3)],
                            "v": [round(t["v"][0], 3), round(t["v"][1], 3)],
                            "sigma": round(t["sigma"], 3), "age": round(t["age"], 3),
                            "r": round(t["r"], 3)} for t in live],
                "rx": {rid: {k: v for k, v in d.items() if k != "at"}
                       for rid, d in self.rx.items()},
                "lost": self.lost, "stale": self.stale}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-id", default="robot_0")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    args, ros_args = parser.parse_known_args(argv)
    cfg = load_config(args.config)

    import time

    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                           QoSReliabilityPolicy, qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    robot_id = args.robot_id
    base_frame = f"{robot_id}/base_link"
    # Newest wins, nothing resent: a snapshot that didn't arrive is replaced
    # by the next one half a second later, and resending an old one would
    # only deliver a staler claim.
    lossy = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT,
                       durability=QoSDurabilityPolicy.VOLATILE,
                       history=QoSHistoryPolicy.KEEP_LAST)

    def planar(tf):
        q, t = tf.transform.rotation, tf.transform.translation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), yaw

    class TrackShare(Node):
        def __init__(self):
            super().__init__(f"{robot_id}_track_share")
            self._rx = Receiver(robot_id, cfg)
            self._peers: dict[str, tuple[dict, float]] = {}
            self._out: list[dict] = []
            self._out_stamp = None
            self._sent_stamp = None
            self._seq = 0
            self._warned: set[str] = set()
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, self)
            self.create_subscription(String, f"/{robot_id}/obstacle_tracks", self._on_own, 1)
            self.create_subscription(String, fr.STATUS_TOPIC, self._on_status, lossy)
            self.create_subscription(String, fr.TRACKS_TOPIC, self._on_tracks, lossy)
            self.pub = self.create_publisher(String, fr.TRACKS_TOPIC, lossy)
            self.cloud_pub = self.create_publisher(
                PointCloud2, f"/{robot_id}/shared_obstacles", qos_profile_sensor_data)
            self.report_pub = self.create_publisher(String, f"/{robot_id}/shared_tracks", 1)
            # Steady clock for both ticks: with use_sim_time a node-clock timer
            # stretches by the real-time factor (CLAUDE.md). The AGEING below
            # is on the node clock; only the cadence is wall time.
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(1.0 / float(cfg["share_hz"]), self._send, clock=steady)
            self.create_timer(1.0 / float(cfg["rx_hz"]), self._tick, clock=steady)
            self.get_logger().info(
                f"track share: obstacle_tracks -> {fr.TRACKS_TOPIC} at {cfg['share_hz']} Hz; "
                f"peers' tracks -> shared_obstacles for {robot_id} (config {args.config})")

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _warn_once(self, key: str, text: str):
            if key not in self._warned:
                self._warned.add(key)
                self.get_logger().warn(text)

        def _lookup(self, target: str, source: str):
            try:
                return self._tf.lookup_transform(target, source, Time())
            except Exception:  # noqa: BLE001 — tf2 raises several types
                return None

        def _on_status(self, msg):
            st = fr.parse_status(msg.data)
            if st is not None and st["robot_id"] != robot_id:
                self._peers[st["robot_id"]] = (st, time.monotonic())

        def _on_own(self, msg):
            try:
                payload = json.loads(msg.data)
            except (json.JSONDecodeError, TypeError):
                return
            world = payload.get("world_frame")
            if not world:
                return
            tf = self._lookup("map", world)
            if tf is None:
                self._warn_once("map", f"no TF map <- {world} yet: not sharing tracks")
                return
            peers = fr.active_peer_poses(self._peers, now=time.monotonic(),
                                         ttl_s=cfg["status_ttl_s"], self_id=robot_id)
            self._out = outgoing(payload, planar(tf), peers, cfg)
            self._out_stamp = payload.get("stamp")

        def _send(self):
            # Only a snapshot nobody has been sent yet, and only when it has
            # something in it: an empty one would cost airtime to say what
            # the receiver must not conclude anyway.
            if not self._out or self._out_stamp == self._sent_stamp:
                return
            now = self._now()
            for tr in self._out:
                tr["lag"] = max(0.0, now - tr["t"])
            self._seq += 1
            self._sent_stamp = self._out_stamp
            self.pub.publish(String(data=fr.encode_tracks(robot_id, self._seq, self._out)))

        def _on_tracks(self, msg):
            self._rx.on_message(fr.parse_tracks(msg.data), self._now(), len(msg.data))

        def _tick(self):
            now = self._now()
            stamp = self.get_clock().now().to_msg()
            tf = self._lookup("map", base_frame)
            if tf is None:
                # Can't place anything relative to ourselves. An empty cloud
                # here retires marks made while we could; Nav2 has no pose
                # to plan with in this state either.
                self._warn_once("base", f"no TF map <- {base_frame} yet")
                self.cloud_pub.publish(self._cloud(stamp, np.zeros((0, 3), np.float32)))
                return
            x, y, yaw = planar(tf)
            live = self._rx.live(now, (x, y))
            pts = self._rx.cloud_points(live)
            if len(pts):
                # map -> base_link: nav2's ObstacleLayer measures
                # obstacle_max_range from the cloud frame's origin, so a
                # map-frame cloud would be dropped anywhere away from (0, 0).
                c, s = math.cos(yaw), math.sin(yaw)
                d = pts - np.array([x, y], dtype=np.float32)
                pts = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1],
                                       np.full(len(d), cfg["cloud_z_m"])])
            else:
                pts = np.zeros((0, 3), np.float32)
            self.cloud_pub.publish(self._cloud(stamp, pts))
            self.report_pub.publish(String(data=json.dumps(self._rx.report(live, now))))

        def _cloud(self, stamp, pts):
            out = PointCloud2()
            out.header.stamp = stamp
            out.header.frame_id = base_frame
            out.height, out.width = 1, int(pts.shape[0])
            out.fields = [PointField(name=n, offset=4 * i,
                                     datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate("xyz")]
            out.is_bigendian = False
            out.point_step = 12
            out.row_step = 12 * out.width
            out.is_dense = True
            out.data = pts.astype(np.float32).tobytes()
            return out

    rclpy.init(args=ros_args)
    node = TrackShare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # SIGTERM mid-spin can surface as RCLError; only a failure with the
        # context still up is real (same handling as obstacle_detector.py).
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
