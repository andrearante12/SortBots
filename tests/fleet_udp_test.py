"""nodes/fleet_udp.py relay logic, no ROS and no sockets.

Two relays are wired back to back through `Net`, which can drop, hold back or
reorder packets, so loss, reroutes and restarts run in microseconds.
"""
from __future__ import annotations

import json
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))

import fleet_radio as fr  # noqa: E402
import fleet_tasks as ft  # noqa: E402
import fleet_udp as fu  # noqa: E402

GW, R0, R1 = ("10.42.0.1", 7450), ("10.42.0.2", 7450), ("10.42.0.3", 7450)


def status(rid: str, x: float = 0.0) -> str:
    return json.dumps(json.loads(fr.encode_status(rid, x, 0.0, 0.0)) | {"stamp": 1.0})


def task(sender: int, n: int) -> str:
    return ft.encode(sender, {"type": "LeaseBeacon", "tasks": [n]}, mid=n, boot="b")


def intent(rid: str, x: float, released: bool = False) -> str:
    return fr.encode_intent(rid, x, 0.0, released=released, expires_at=100.0)


class Net:
    """Relays by address. `drop(pkt, src, dst)` -> True loses a packet."""

    def __init__(self, relays: dict, now: float = 0.0):
        self.r = relays
        self.now = now
        self.got = {a: [] for a in relays}   # (topic, raw) published at each host
        self.drop = lambda pkt, src, dst: False
        self.held: list = []                 # packets delayed, not lost

    def send(self, src, pkts):
        for dst, pkt in pkts:
            if dst in self.r and not self.drop(pkt, src, dst):
                pub, replies = self.r[dst].packet(pkt, src, self.now)
                self.got[dst] += pub
                self.send(dst, replies)

    def local(self, src, topic, raw):
        self.send(src, self.r[src].local(topic, raw, self.now))

    def run(self, seconds, step=0.05):
        end = self.now + seconds
        while self.now < end:
            self.now += step
            for a, r in self.r.items():
                self.send(a, r.tick(self.now))

    def topic(self, at, topic):
        return [raw for t, raw in self.got[at] if t == topic]


def pair(**kw):
    gw = fu.Relay("gateway", [R0], stream=100, **kw)
    r0 = fu.Relay("robot_0", [GW], stream=200, **kw)
    return Net({GW: gw, R0: r0})


def test_topic_and_id_constants_match_the_nodes():
    assert fu.TASKS_TOPIC == ft.TASKS_TOPIC
    for rid in ("robot_0", "robot_3"):
        assert fu.robot_num(rid) == ft.robot_num(rid)
    assert fu.robot_num("gateway") == ft.GATEWAY


# ---- status: best effort, newest wins (unchanged from the Status relay) ----

def test_status_round_trip_and_only_our_own_goes_out():
    n = pair()
    n.local(R0, fu.STATUS_TOPIC, status("robot_0", 1.5))
    # a peer's status we published ourselves comes back on our subscription:
    # re-sending it would loop it round the fleet
    n.local(R0, fu.STATUS_TOPIC, status("robot_1"))
    assert n.topic(GW, fu.STATUS_TOPIC) == [status("robot_0", 1.5)]


def test_status_is_never_resent():
    n = pair()
    n.drop = lambda *a: True
    n.local(R0, fu.STATUS_TOPIC, status("robot_0"))
    n.drop = lambda *a: False
    n.run(5)
    assert n.topic(GW, fu.STATUS_TOPIC) == []


def test_late_status_is_dropped_and_a_restart_accepted():
    gw = fu.Relay("gateway", [R0])
    r0 = fu.Relay("robot_0", [GW])
    p = [r0.local(fu.STATUS_TOPIC, status("robot_0", x), 0)[0][1] for x in range(3)]
    assert gw.packet(p[0], R0, 0)[0] and gw.packet(p[2], R0, 0)[0]
    assert gw.packet(p[1], R0, 0)[0] == []     # older than one already published
    assert gw.stats["stale"] == 1
    for _ in range(200):
        gw.packet(r0.local(fu.STATUS_TOPIC, status("robot_0"), 0)[0][1], R0, 0)
    restarted = fu.Relay("robot_0", [GW])      # seq back at 0
    assert gw.packet(restarted.local(fu.STATUS_TOPIC, status("robot_0"), 0)[0][1], R0, 0)[0]


def test_a_quick_restart_is_accepted_and_the_old_run_is_not():
    # Within 64 statuses (~13 s) of its start: seq alone read the new run as
    # late packets and dropped its Status until it passed the old seq.
    gw = fu.Relay("gateway", [R0])
    r0 = fu.Relay("robot_0", [GW], stream=1)
    old = [r0.local(fu.STATUS_TOPIC, status("robot_0", x), 0)[0][1] for x in range(10)]
    for pkt in old[:9]:
        gw.packet(pkt, R0, 0)
    restarted = fu.Relay("robot_0", [GW], stream=2)
    assert gw.packet(restarted.local(fu.STATUS_TOPIC, status("robot_0"), 1)[0][1], R0, 1)[0]
    assert gw.packet(old[9], R0, 1)[0] == []    # the old run's late packet
    assert gw.stats["stale"] == 1


# ---- tracks: the same newest-wins class, its own sequence -----------------

def tracks(rid: str, seq: int, x: float = 0.0) -> str:
    tr = {"id": 1, "p": [x, 0.0], "v": [0.0, -1.0], "P": [0.01] * 10, "r": 0.3,
          "t": 5.0, "lag": 0.1}
    return fr.encode_tracks(rid, seq, [tr], stamp=1.0)


def test_tracks_round_trip_and_only_our_own_go_out():
    n = pair()
    n.local(R0, fu.TRACKS_TOPIC, tracks("robot_0", 1))
    n.local(R0, fu.TRACKS_TOPIC, tracks("robot_1", 1))   # a peer's, published here
    assert n.topic(GW, fu.TRACKS_TOPIC) == [tracks("robot_0", 1)]
    # one small datagram, no stream state: nothing is held for a resend
    assert n.r[R0].out[GW].held == {} or len(n.r[R0].out[GW].held) == 0


def test_lost_tracks_are_never_resent_and_the_next_snapshot_still_lands():
    n = pair()
    n.drop = lambda *a: True
    n.local(R0, fu.TRACKS_TOPIC, tracks("robot_0", 1))
    n.drop = lambda *a: False
    n.run(5)
    assert n.topic(GW, fu.TRACKS_TOPIC) == []
    n.local(R0, fu.TRACKS_TOPIC, tracks("robot_0", 2, 1.0))
    assert n.topic(GW, fu.TRACKS_TOPIC) == [tracks("robot_0", 2, 1.0)]


def test_late_tracks_are_dropped_on_their_own_counter():
    gw = fu.Relay("gateway", [R0])
    r0 = fu.Relay("robot_0", [GW])
    # status traffic in between must not advance the tracks sequence
    p = []
    for k in range(3):
        r0.local(fu.STATUS_TOPIC, status("robot_0"), 0)
        p.append(r0.local(fu.TRACKS_TOPIC, tracks("robot_0", k), 0)[0][1])
    assert gw.packet(p[0], R0, 0)[0] and gw.packet(p[2], R0, 0)[0]
    assert gw.packet(p[1], R0, 0)[0] == []
    assert gw.stats["stale"] == 1
    # and a status after many tracks is still fresh
    assert gw.packet(r0.local(fu.STATUS_TOPIC, status("robot_0"), 0)[0][1], R0, 0)[0]


def test_unreadable_tracks_are_not_published():
    gw = fu.Relay("gateway", [R0])
    pkt = fu.STATUS_H.pack(fu.MAGIC, fu.VERSION, fu.TRACKS, 0, 0) + b'{"robot_id":"robot_0"}'
    assert gw.packet(pkt, R0, 0) == ([], [])
    assert gw.stats["bad"] == 1


def test_a_relay_without_the_tracks_topic_drops_them():
    gw = fu.Relay("gateway", [R0], topics=[fu.STATUS_TOPIC])
    r0 = fu.Relay("robot_0", [GW])
    assert gw.packet(r0.local(fu.TRACKS_TOPIC, tracks("robot_0", 1), 0)[0][1], R0, 0)[0] == []


# ---- tasks / intent: reliable, in order -----------------------------------

def test_tasks_only_ours_go_out_and_arrive_once():
    n = pair()
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.local(GW, fu.TASKS_TOPIC, task(1, 2))   # robot_0's, published here by the relay
    n.run(3)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1)]
    assert len(n.r[GW].out[R0].held) == 0       # acked


def test_lost_tasks_are_resent_in_order():
    n = pair()
    rng = random.Random(1)
    n.drop = lambda *a: rng.random() < 0.4      # both directions, acks too
    for i in range(50):
        n.local(GW, fu.TASKS_TOPIC, task(0, i))
        n.run(0.1)
    n.run(5)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, i) for i in range(50)]
    assert n.r[GW].out[R0].stats["resent"] > 0


def test_reroute_gap_delivers_everything_after_it():
    # cut 1 on the routers, 2026-11-13: ~3 s with nothing through
    n = pair()
    n.drop = lambda *a: True
    for i in range(6):
        n.local(GW, fu.TASKS_TOPIC, task(0, i))
        n.run(0.5)
    n.drop = lambda *a: False
    n.run(1.5)                                  # RTO is capped at 1 s
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, i) for i in range(6)]


def test_subscriber_restart_does_not_stop_delivery():
    # The bridge 1.5.1 failure: robot fleet_tasks restarts -> nothing from the
    # gateway reaches it again. Here the relay keeps no per-subscriber state:
    # its next local publish reaches the new node.
    n = pair()
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(1)
    n.local(GW, fu.TASKS_TOPIC, task(0, 2))
    n.run(1)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1), task(0, 2)]


def test_out_of_order_is_held_back():
    gw = fu.Relay("gateway", [R0], stream=1)
    r0 = fu.Relay("robot_0", [GW], stream=2)
    p = [gw.local(fu.TASKS_TOPIC, task(0, i), 0)[0][1] for i in range(3)]
    assert r0.packet(p[0], GW, 0)[0] == [(fu.TASKS_TOPIC, task(0, 0))]
    assert r0.packet(p[2], GW, 0)[0] == []      # 1 missing: wait
    assert r0.packet(p[2], GW, 0)[0] == []      # duplicate
    assert r0.packet(p[1], GW, 0)[0] == [(fu.TASKS_TOPIC, task(0, 1)), (fu.TASKS_TOPIC, task(0, 2))]
    assert r0.packet(p[1], GW, 0)[0] == []      # duplicate after delivery


def test_messages_too_old_are_given_up_and_the_receiver_moves_on():
    n = pair()
    n.drop = lambda *a: True                    # peer gone (powered off)
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(fu.MAX_AGE_S + 1)
    assert len(n.r[GW].out[R0].held) == 0       # never queued forever
    assert n.r[GW].out[R0].stats["expired"] == 1
    n.drop = lambda *a: False
    n.local(GW, fu.TASKS_TOPIC, task(0, 2))
    n.run(1)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 2)]
    assert n.r[R0].inb[GW].stats["skipped"] == 0  # receiver had not seen the stream yet


def test_gap_skipped_mid_stream_keeps_order():
    n = pair()
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(0.5)
    n.drop = lambda *a: True
    n.local(GW, fu.TASKS_TOPIC, task(0, 2))     # never arrives
    n.run(fu.MAX_AGE_S + 1)
    n.drop = lambda *a: False
    n.local(GW, fu.TASKS_TOPIC, task(0, 3))
    n.run(1)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1), task(0, 3)]
    assert n.r[R0].inb[GW].stats["skipped"] == 1


def test_sender_restart_starts_a_new_stream():
    n = pair()
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(0.5)
    n.r[GW] = fu.Relay("gateway", [R0], stream=101, now=n.now)   # seq back at 1
    n.local(GW, fu.TASKS_TOPIC, task(0, 7))
    n.run(0.5)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1), task(0, 7)]


def test_late_packet_from_a_previous_run_is_ignored():
    old = fu.Relay("gateway", [R0], stream=100)
    new = fu.Relay("gateway", [R0], stream=101)
    r0 = fu.Relay("robot_0", [GW], stream=2)
    late = old.local(fu.TASKS_TOPIC, task(0, 1), 0)[0][1]
    assert r0.packet(new.local(fu.TASKS_TOPIC, task(0, 2), 0)[0][1], GW, 0)[0]
    assert r0.packet(late, GW, 1.0) == ([], [])


def test_receiver_restart_resumes_from_what_the_sender_holds():
    n = pair()
    n.drop = lambda pkt, src, dst: src == R0     # acks lost: gateway still holds 1
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(0.1)
    n.r[R0] = fu.Relay("robot_0", [GW], stream=201)  # robot relay restarts
    n.drop = lambda *a: False
    n.local(GW, fu.TASKS_TOPIC, task(0, 2))
    n.run(1)
    # task 1 again: fleet_tasks' RecentIds drops the repeat (same mid/boot)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1), task(0, 1), task(0, 2)]


def test_intent_rides_the_reliable_stream_with_tasks():
    n = pair()
    n.drop = lambda *a: True
    n.local(R0, fu.INTENT_TOPIC, intent("robot_0", 1.0))
    n.local(R0, fu.TASKS_TOPIC, task(1, 1))
    n.local(R0, fu.INTENT_TOPIC, intent("robot_0", 1.0, released=True))
    n.local(R0, fu.INTENT_TOPIC, intent("robot_1", 9.0))   # not ours
    n.drop = lambda *a: False
    n.run(1.5)
    assert n.got[GW] == [(fu.INTENT_TOPIC, intent("robot_0", 1.0)),
                         (fu.TASKS_TOPIC, task(1, 1)),
                         (fu.INTENT_TOPIC, intent("robot_0", 1.0, released=True))]


def test_three_hosts_each_peer_separately():
    r = {GW: fu.Relay("gateway", [R0, R1], stream=1),
         R0: fu.Relay("robot_0", [GW, R1], stream=2),
         R1: fu.Relay("robot_1", [GW, R0], stream=3)}
    n = Net(r)
    n.drop = lambda pkt, src, dst: dst == R1    # robot_1 cut off
    n.local(GW, fu.TASKS_TOPIC, task(0, 1))
    n.run(0.5)
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, 1)]
    assert len(r[GW].out[R0].held) == 0 and len(r[GW].out[R1].held) == 1
    n.drop = lambda *a: False
    n.run(1.5)
    assert n.topic(R1, fu.TASKS_TOPIC) == [task(0, 1)]


def test_topics_not_listed_are_neither_sent_nor_published():
    gw = fu.Relay("gateway", [R0], topics=[fu.STATUS_TOPIC], stream=1)
    r0 = fu.Relay("robot_0", [GW], stream=2)
    assert gw.local(fu.TASKS_TOPIC, task(0, 1), 0) == []
    pkt = r0.local(fu.TASKS_TOPIC, task(1, 1), 0)[0][1]
    assert gw.packet(pkt, R0, 0)[0] == []


def test_foreign_garbage_and_unknown_senders_are_rejected():
    b = fu.Relay("gateway", [R0])
    r0 = fu.Relay("robot_0", [GW])
    for pkt in (b"", b"\x00" * 20, fu.STATUS_H.pack(fu.MAGIC, fu.VERSION, fu.STATUS, 0, 0) + b"not json"):
        assert b.packet(pkt, R0, 0) == ([], [])
    good = r0.local(fu.STATUS_TOPIC, status("robot_0"), 0)[0][1]
    assert b.packet(good, ("192.168.1.5", 7450), 0) == ([], [])   # campus Wi-Fi, say
    assert b.stats["bad"] == 4


def test_bundle_must_not_bind_every_interface(tmp_path):
    p = tmp_path / "f.json"
    p.write_text('{"bind": "0.0.0.0:7450", "peers": []}')
    with pytest.raises(ValueError):
        fu.load_bundle(p)
    p.write_text(json.dumps({"bind": "10.42.0.2:7450", "peers": ["10.42.0.1:7450"],
                             "topics": ["/fleet/status", "/fleet/tasks"]}))
    assert fu.load_bundle(p) == (("10.42.0.2", 7450), [("10.42.0.1", 7450)],
                                 ["/fleet/status", "/fleet/tasks"])
    p.write_text('{"bind": "10.42.0.2:7450", "peers": [], "topics": ["/robot_0/image"]}')
    with pytest.raises(ValueError):
        fu.load_bundle(p)


# ---- probing an unreachable peer (DES band_loss storm, 2026-11-13) ---------

def test_unreachable_peer_is_probed_not_flooded():
    n = pair()
    sent = []
    n.drop = lambda pkt, src, dst: sent.append((src, dst)) or True   # peer gone
    for i in range(40):
        n.local(GW, fu.TASKS_TOPIC, task(0, i))
        n.run(0.25)                                 # 10 s of beacons
    out = n.r[GW].out[R0]
    assert out.probing()
    # one burst after the first timeout, then one probe per timeout and
    # nothing for new messages: TCP-like, not 64 resends a second
    assert len([s for s in sent if s[0] == GW]) < 40 + fu.RESEND_BURST // 2


def test_messages_held_while_probing_all_go_once_the_peer_acks():
    n = pair()
    n.drop = lambda *a: True
    for i in range(8):
        n.local(GW, fu.TASKS_TOPIC, task(0, i))
        n.run(0.5)
    assert n.r[GW].out[R0].probing()
    n.drop = lambda *a: False
    n.run(1.5)                                      # next probe acked, the rest flushed
    assert n.topic(R0, fu.TASKS_TOPIC) == [task(0, i) for i in range(8)]
    assert not n.r[GW].out[R0].probing() and not n.r[GW].out[R0].held
