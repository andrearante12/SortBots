#!/usr/bin/env python3
"""The fleet topics over plain UDP: the ONLY way fleet traffic leaves a host.

One relay per host carries /fleet/status, /fleet/tasks, /fleet/intent and
/fleet/tracks between the local ROS graph and every peer in the bundle's fleet_udp.json.
Everything that uses them (explorer, fleet_radio, fleet_tasks) keeps its
local topic and never knows which transport carried it.

    python3 nodes/fleet_udp.py --robot-id robot_0 --bundle BUNDLE_DIR

Why not zenoh-bridge-ros2dds (2026-11-13, measured on the routers): Status had
already moved to UDP (2026-10-04, commsim/configs/base.yaml) because TCP
retries stretched every reroute. The task protocol then failed on the bridge
itself. 1.5.1 permanently stopped gateway -> robot /fleet/tasks after the
robot's fleet_tasks restarted, and after a reroute that stalled the TCP
session without closing it: the robot isolated, lost its task to lease
expiry, and only a gateway bridge restart brought delivery back. 1.6+ has the
opposite bug, one more copy of every message per restart (upstream #722).
Here there is no session and no subscription state to go stale: a restarted
node is just a new local DDS endpoint, and a packet either arrives or is
resent.

Two delivery classes, one UDP socket:

  status   best effort, newest wins. A lost status is replaced 200 ms later,
           so it is never resent (that is what made TCP outages longer).
  tracks   the same class, its own packet kind and sequence: a snapshot of
           moving obstacles (nodes/track_share.py) is replaced by the next
           one 500 ms later. On the reliable stream a lost one would be
           resent for up to max_age_s, delivering a claim about where a
           walker was ten seconds ago in front of every newer one.
  tasks,   reliable and in order per sender: sequence numbers, cumulative
  intent   acks, resend until acked. The allocator (commsim/core/protocol.py)
           relies on one sender's messages arriving in order, so a peer never
           sees a Release and then something older; and a lost Claim or
           intent "released" would cost a lease or TTL timeout. Messages
           unacked for max_age_s are dropped from the outbox and the
           receiver skips the gap (each packet says the oldest seq its
           sender still holds), which is what a dropped TCP session did, but
           without stalling everything behind it. A peer that leaves a resend
           unanswered is probed with one message a timeout, and new messages
           wait for its ack instead of going out once each.

Only messages this host originated are sent: the relay's own publications of
peer messages come back on its subscriptions and must not be re-broadcast.
Packets are accepted only from the peers in fleet_udp.json.
"""
from __future__ import annotations

import argparse
import collections
import json
import socket
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fleet_radio  # noqa: E402

STATUS_TOPIC = fleet_radio.STATUS_TOPIC
INTENT_TOPIC = fleet_radio.INTENT_TOPIC
TRACKS_TOPIC = fleet_radio.TRACKS_TOPIC
TASKS_TOPIC = "/fleet/tasks"  # nodes/fleet_tasks.py TASKS_TOPIC (tests keep them equal)

MAGIC = 0x5346          # "SF": SortBots Fleet
VERSION = 1
# TRACKS (2026-12-06) is a new kind, not a new VERSION: a relay that
# predates it counts the packet as bad and carries on, so a mixed fleet
# still exchanges everything else.
STATUS, DATA, ACK, TRACKS = 0, 1, 2, 3
HEAD = struct.Struct("!HHB")               # magic, version, kind
STATUS_H = struct.Struct("!HHBQI")         # + stream, seq
DATA_H = struct.Struct("!HHBQIIB")         # + stream, seq, first held, topic
ACK_H = struct.Struct("!HHBQI")            # + stream, cumulative seq
TOPIC_CODE = {TASKS_TOPIC: 1, INTENT_TOPIC: 2}
CODE_TOPIC = {v: k for k, v in TOPIC_CODE.items()}
MAX_PACKET = 65507
# Within one stream (a sender's run), a status seq this far BELOW the last
# one seen = the counter wrapped, not a late packet: UDP reordering on the
# mesh is a few packets. A restart is a new stream, like DATA's.
RESTART_GAP = 64

# Resend timing. Mesh RTT is a few ms (one-way p50 1.8 ms, max 13 ms,
# 2026-11-13), so 200 ms only ever fires on a real loss, and a lost Bid is
# still resent well inside the 1 s bid window. Doubling to 1 s keeps a dead
# peer's resends to one burst a second.
RTO_MIN_S = 0.2
RTO_MAX_S = 1.0
RESEND_BURST = 64       # oldest unacked messages resent per timeout
# After a resend goes unanswered (no ack of any kind) the peer is unreachable
# for now: send only the oldest message per timeout, as a probe, and hold new
# ones until it acks.
# Resending the full burst to every unreachable peer once a second saturated
# the remaining band after a band loss and took the whole fleet down with it
# (DES band_loss n=15: 41k resends, 20 s Status gap -> 5k, 4 s; 2026-11-13).
PROBE_AFTER = 2
# 10 s = task_lease_s: by then the peers have acted on the silence (lease
# expiry, isolation, re-announce), and a robot that is simply off must not
# make its peers queue for it forever.
MAX_AGE_S = 10.0
MAX_HELD = 2000         # per peer, outbox and reorder buffer alike
# A stream id lower than the current one is a late packet from the sender's
# previous run, unless the current stream has been silent this long (the
# sender's clock stepped back between runs).
STREAM_SILENCE_S = 5.0


def robot_num(robot_id: str) -> int:
    """The `from` field nodes/fleet_tasks.py puts on /fleet/tasks: gateway 0,
    robot_N N+1 (its robot_num; tests keep the two equal)."""
    if robot_id == "gateway":
        return 0
    if robot_id.startswith("robot_"):
        return int(robot_id.split("_", 1)[1]) + 1
    raise ValueError(f"not a fleet id: {robot_id!r}")


def origin(topic: str, raw: str) -> str | int | None:
    """Who a message says it is from, in the form `robot_num`/robot_id use."""
    try:
        d = json.loads(raw)
        return int(d["from"]) if topic == TASKS_TOPIC else str(d["robot_id"])
    except (json.JSONDecodeError, KeyError, TypeError, ValueError, AttributeError):
        return None


def decode_head(pkt: bytes) -> int | None:
    if len(pkt) < HEAD.size:
        return None
    magic, version, kind = HEAD.unpack_from(pkt)
    return kind if magic == MAGIC and version == VERSION else None


class Outbox:
    """Reliable messages to one peer, held until acked or too old."""

    def __init__(self, stream: int, now: float):
        self.stream = stream
        self.next_seq = 1
        self.held: collections.OrderedDict[int, tuple[int, bytes, float]] = collections.OrderedDict()
        self.rto = RTO_MIN_S
        self.resend_at: float | None = None
        self.timeouts = 0       # resends since the last ack
        self.stats = {"resent": 0, "expired": 0}

    def probing(self) -> bool:
        return self.timeouts >= PROBE_AFTER

    def first(self) -> int:
        return next(iter(self.held)) if self.held else self.next_seq

    def packet(self, seq: int) -> bytes:
        code, payload, _ = self.held[seq]
        return DATA_H.pack(MAGIC, VERSION, DATA, self.stream, seq, self.first(), code) + payload

    def push(self, code: int, payload: bytes, now: float) -> bytes | None:
        """Hold a new message; its packet, or None while probing (it goes
        when the peer acks)."""
        seq = self.next_seq
        self.next_seq = (seq + 1) & 0xFFFFFFFF or 1
        self.held[seq] = (code, payload, now)
        while len(self.held) > MAX_HELD:
            self.held.popitem(last=False)
            self.stats["expired"] += 1
        if self.resend_at is None:
            self.resend_at = now + self.rto
        # while probing, a message with nothing older held is itself the probe
        return self.packet(seq) if not self.probing() or len(self.held) == 1 else None

    def on_ack(self, stream: int, cum: int, now: float) -> None:
        if stream != self.stream:
            return
        # Any ack, even one that acks nothing new, means the peer is
        # reachable: a lossy link must not be throttled to probes.
        probing, self.timeouts = self.probing(), 0
        acked = False
        while self.held and next(iter(self.held)) <= cum:
            self.held.popitem(last=False)
            acked = True
        if acked:
            self.rto = RTO_MIN_S
        if not self.held:
            self.resend_at = None
        elif probing:
            self.resend_at = now        # what waited goes on the next tick
        elif acked:
            self.resend_at = now + self.rto

    def due(self, now: float) -> list[bytes]:
        while self.held and next(iter(self.held.values()))[2] < now - MAX_AGE_S:
            self.held.popitem(last=False)
            self.stats["expired"] += 1
        if not self.held:
            self.resend_at = None
            return []
        if self.resend_at is None or now < self.resend_at:
            return []
        burst = 1 if self.timeouts else RESEND_BURST
        out = [self.packet(s) for s in list(self.held)[:burst]]
        self.timeouts += 1
        self.stats["resent"] += len(out)
        self.rto = min(self.rto * 2, RTO_MAX_S)
        self.resend_at = now + self.rto
        return out


class Inbox:
    """Reliable messages from one peer, released in sender order."""

    def __init__(self):
        self.stream: int | None = None
        self.expected = 0
        self.buf: dict[int, tuple[int, bytes]] = {}
        self.heard = 0.0
        self.stats = {"skipped": 0, "dup": 0}

    def on_data(self, stream: int, seq: int, first: int, code: int, payload: bytes,
                now: float) -> tuple[list[tuple[int, bytes]], bytes | None]:
        """-> (messages now deliverable, in order; the ack to send back)."""
        if self.stream is None or stream > self.stream or (
                stream != self.stream and now - self.heard > STREAM_SILENCE_S):
            # The sender (re)started, or this relay did: begin at the oldest
            # message it still holds. A repeat of one delivered before our own
            # restart is dropped by fleet_tasks' RecentIds.
            self.stream, self.expected, self.buf = stream, first, {}
        elif stream != self.stream:
            return [], None  # late packet from the sender's previous run
        self.heard = now
        if first > self.expected:
            # The sender gave up on [expected, first): count the gap, move on.
            self.stats["skipped"] += first - self.expected
            self.buf = {s: m for s, m in self.buf.items() if s >= first}
            self.expected = first
        if seq < self.expected or seq in self.buf:
            self.stats["dup"] += 1
        elif len(self.buf) < MAX_HELD:
            self.buf[seq] = (code, payload)
        out = []
        while self.expected in self.buf:
            out.append(self.buf.pop(self.expected))
            self.expected += 1
        return out, ACK_H.pack(MAGIC, VERSION, ACK, stream, self.expected - 1)


Addr = tuple[str, int]


class Relay:
    """The relay without ROS or sockets: feed it local messages, packets and
    the clock; it returns what to send ((addr, packet) pairs) and what to
    publish locally ((topic, raw) pairs)."""

    def __init__(self, robot_id: str, peers: list[Addr], topics=None, now: float = 0.0,
                 stream: int | None = None):
        self.robot_id = robot_id
        self.num = robot_num(robot_id)
        self.peers = list(peers)
        self.topics = set(topics if topics is not None
                          else (STATUS_TOPIC, TASKS_TOPIC, INTENT_TOPIC, TRACKS_TOPIC))
        # Microseconds of wall clock at start: a restarted relay's stream id
        # is larger than its last one, so its peers can tell old from new.
        stream = int(time.time() * 1e6) if stream is None else stream
        self.stream = stream
        self.out = {p: Outbox(stream, now) for p in self.peers}
        self.inb = {p: Inbox() for p in self.peers}
        self.seq = 0
        self.last: dict[str, tuple] = {}   # status: sender robot_id -> (stream, seq, heard)
        self.tseq = 0
        self.tlast: dict[str, tuple] = {}  # tracks: the same, on their own counter
        self.stats = {"sent": 0, "received": 0, "published": 0, "stale": 0, "bad": 0}

    def ours(self, topic: str, raw: str) -> bool:
        return origin(topic, raw) == (self.num if topic == TASKS_TOPIC else self.robot_id)

    def local(self, topic: str, raw: str, now: float) -> list[tuple[Addr, bytes]]:
        """A message seen on a local fleet topic -> packets to send."""
        if topic not in self.topics or not self.ours(topic, raw):
            return []  # not carried here, or a peer's message we published
        payload = raw.encode()
        self.stats["sent"] += 1
        if topic == STATUS_TOPIC:
            pkt = STATUS_H.pack(MAGIC, VERSION, STATUS, self.stream, self.seq) + payload
            self.seq = (self.seq + 1) & 0xFFFFFFFF
            return [(p, pkt) for p in self.peers]
        if topic == TRACKS_TOPIC:
            pkt = STATUS_H.pack(MAGIC, VERSION, TRACKS, self.stream, self.tseq) + payload
            if len(pkt) > MAX_PACKET:
                self.stats["bad"] += 1
                return []
            self.tseq = (self.tseq + 1) & 0xFFFFFFFF
            return [(p, pkt) for p in self.peers]
        pkts = [(p, self.out[p].push(TOPIC_CODE[topic], payload, now)) for p in self.peers]
        return [(p, pkt) for p, pkt in pkts if pkt is not None]

    def packet(self, pkt: bytes, src: Addr, now: float
               ) -> tuple[list[tuple[str, str]], list[tuple[Addr, bytes]]]:
        """A UDP packet from `src` -> (messages to publish, replies to send)."""
        self.stats["received"] += 1
        kind = decode_head(pkt)
        if kind is None or src not in self.inb:
            self.stats["bad"] += 1
            return [], []
        if kind == ACK and len(pkt) == ACK_H.size:
            _, _, _, stream, cum = ACK_H.unpack(pkt)
            self.out[src].on_ack(stream, cum, now)
            return [], []
        if kind == STATUS and len(pkt) > STATUS_H.size:
            raw = self._status(pkt, now)
            return ([(STATUS_TOPIC, raw)] if raw is not None else []), []
        if kind == TRACKS and len(pkt) > STATUS_H.size:
            raw = self._newest(pkt, TRACKS_TOPIC, fleet_radio.parse_tracks, self.tlast, now)
            return ([(TRACKS_TOPIC, raw)] if raw is not None else []), []
        if kind == DATA and len(pkt) > DATA_H.size:
            _, _, _, stream, seq, first, code = DATA_H.unpack_from(pkt)
            msgs, ack = self.inb[src].on_data(stream, seq, first, code, pkt[DATA_H.size:], now)
            pub = []
            for c, payload in msgs:
                topic = CODE_TOPIC.get(c)
                try:
                    raw = payload.decode()
                except UnicodeDecodeError:
                    raw = None
                if topic in self.topics and raw is not None and not self.ours(topic, raw):
                    pub.append((topic, raw))
                    self.stats["published"] += 1
                else:
                    self.stats["bad"] += 1
            return pub, ([(src, ack)] if ack else [])
        self.stats["bad"] += 1
        return [], []

    def _status(self, pkt: bytes, now: float) -> str | None:
        return self._newest(pkt, STATUS_TOPIC, fleet_radio.parse_status, self.last, now)

    def _newest(self, pkt: bytes, topic: str, parse, last_seen: dict[str, tuple],
                now: float) -> str | None:
        """A best-effort packet -> its payload, unless it is unreadable, our
        own, or older than one already published from that sender."""
        if topic not in self.topics:
            self.stats["bad"] += 1
            return None
        stream, seq = STATUS_H.unpack_from(pkt)[3:5]
        try:
            raw = pkt[STATUS_H.size:].decode()
        except UnicodeDecodeError:
            raw = ""
        st = parse(raw)
        if st is None or st["robot_id"] == self.robot_id:
            self.stats["bad"] += 1
            return None
        sender = st["robot_id"]
        last = last_seen.get(sender)
        if last is not None:
            l_stream, l_seq, heard = last
            # Same rule as Inbox.on_data: an older stream is the sender's
            # previous run, unless the current one has gone quiet.
            if (stream == l_stream and seq <= l_seq and l_seq - seq < RESTART_GAP) or (
                    stream < l_stream and now - heard <= STREAM_SILENCE_S):
                self.stats["stale"] += 1
                return None
        last_seen[sender] = (stream, seq, now)
        self.stats["published"] += 1
        return raw

    def tick(self, now: float) -> list[tuple[Addr, bytes]]:
        """Resends that are due."""
        return [(p, pkt) for p, ob in self.out.items() for pkt in ob.due(now)]

    def report(self) -> str:
        peers = {f"{h}:{p}": {"unacked": len(self.out[(h, p)].held),
                              "probing": self.out[(h, p)].probing(), **self.out[(h, p)].stats,
                              **self.inb[(h, p)].stats} for h, p in self.peers}
        return f"fleet udp {self.stats} peers {peers}"


def load_bundle(path: Path) -> tuple[Addr, list[Addr], list[str]]:
    """fleet_udp.json from commsim.hw.deploy: {"bind", "peers", "topics"}."""
    conf = json.loads(Path(path).read_text())

    def ep(s: str) -> Addr:
        host, port = s.rsplit(":", 1)
        return host, int(port)
    bind = ep(conf["bind"])
    # Never 0.0.0.0: that would also take packets from campus Wi-Fi.
    if bind[0] in ("0.0.0.0", ""):
        raise ValueError(f"{path}: bind {conf['bind']} is every interface")
    topics = list(conf.get("topics", [STATUS_TOPIC]))
    unknown = set(topics) - {STATUS_TOPIC, TASKS_TOPIC, INTENT_TOPIC, TRACKS_TOPIC}
    if unknown:
        raise ValueError(f"{path}: not fleet topics: {sorted(unknown)}")
    return bind, [ep(p) for p in conf["peers"]], topics


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-id", required=True,
                    help="this host's SortBots id (fleet.env SORTBOTS_ROBOT_ID): robot_0, gateway, ...")
    ap.add_argument("--bundle", type=Path, required=True,
                    help="this host's commsim.hw.deploy folder (reads fleet_udp.json)")
    a = ap.parse_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import String

    def qos(depth, reliable, latched=False):
        return QoSProfile(
            depth=depth, history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE if reliable else QoSReliabilityPolicy.BEST_EFFORT,
            durability=(QoSDurabilityPolicy.TRANSIENT_LOCAL if latched
                        else QoSDurabilityPolicy.VOLATILE))
    # Each matches the nodes' own profile for the topic:
    QOS = {
        STATUS_TOPIC: qos(10, False),          # fleet_radio: best effort, newest wins
        TASKS_TOPIC: qos(200, True),           # fleet_tasks: reliable, deep
        # explorer's INTENT_QOS is latched depth 1. One writer here carries
        # every peer's intent, so it keeps more than one for a late joiner;
        # explorers also re-publish theirs every tick a goal is live.
        INTENT_TOPIC: qos(10, True, latched=True),
        TRACKS_TOPIC: qos(5, False),           # track_share: best effort, newest wins
    }
    bind, peers, topics = load_bundle(a.bundle / "fleet_udp.json")

    class FleetUdp(Node):
        def __init__(self):
            super().__init__("fleet_udp")
            self.lock = threading.Lock()
            self.relay = Relay(a.robot_id, peers, topics, now=time.monotonic())
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(bind)
            self.pubs = {t: self.create_publisher(String, t, QOS[t]) for t in topics}
            for t in topics:
                self.create_subscription(String, t, lambda m, t=t: self._on_local(t, m), QOS[t])
            # A blocking receive thread, not a poll timer: polling every 5 ms
            # added ~2.5 ms per receiving end (Status RTT p50 9.0 ms vs 4.6 ms
            # over the bridge, measured 2026-11-12).
            threading.Thread(target=self._rx_loop, daemon=True).start()
            self.create_timer(0.05, self._tick)
            self.create_timer(30.0, self._report)
            self.get_logger().info(
                f"fleet over UDP: {', '.join(topics)} on {bind[0]}:{bind[1]} <-> "
                f"{', '.join(f'{h}:{p}' for h, p in peers)}")

        def _send(self, pkts):
            for addr, pkt in pkts:
                try:
                    self.sock.sendto(pkt, addr)
                except OSError:
                    pass  # no route right now (mid-reroute): reliable ones are resent

        def _on_local(self, topic, msg):
            if len(msg.data) > MAX_PACKET - DATA_H.size:
                self.get_logger().error(f"{topic}: {len(msg.data)} bytes is over one UDP packet, dropped")
                return
            with self.lock:
                pkts = self.relay.local(topic, msg.data, time.monotonic())
            self._send(pkts)

        def _tick(self):
            with self.lock:
                pkts = self.relay.tick(time.monotonic())
            self._send(pkts)

        def _rx_loop(self):
            while rclpy.ok():
                try:
                    pkt, src = self.sock.recvfrom(MAX_PACKET)
                except OSError:
                    return  # socket closed on shutdown
                with self.lock:
                    pub, replies = self.relay.packet(pkt, src, time.monotonic())
                self._send(replies)
                for topic, raw in pub:
                    self.pubs[topic].publish(String(data=raw))

        def _report(self):
            with self.lock:
                text = self.relay.report()
            self.get_logger().info(text)

    rclpy.init()
    node = FleetUdp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C / SIGTERM from fleet_bridge.sh stop
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
