"""Sanity checks of the DES medium against textbook 802.11 behavior."""
import pytest

from commsim.core.fleet import load_config
from commsim.des import radio as R
from commsim.des.sim import Sim, Frame
from commsim.tests.fleet_test import BASE


def test_airtime_arithmetic():
    # 100 B at HT MCS0 (6.5 Mbps): 36 µs preamble + 32 symbols + 6 µs signal ext,
    # then SIFS (10) + legacy ACK at 24 Mbps (20 + 2 symbols + 6) = 214 µs.
    assert R.frame_airtime_us(100, 6.5, "g24", unicast=True) == pytest.approx(214.0)
    assert R.frame_airtime_us(100, 6.5, "g5", unicast=False) == pytest.approx(164.0)


def saturate(k, size=1500, seconds=2.0):
    """k saturated senders at the gateway position, all sending to the gateway."""
    cfg = load_config(BASE)
    sim = Sim(cfg, "V2", n=k, warmup_s=0.0, steady_s=seconds, layout="open_floor")
    for r in sim.nodes.values():
        r.pos = sim.layout.gateway_pos  # everyone at max SNR
    sim.topo()
    ch = sim.ch["g24"]
    delivered = [0]
    sim.on_frame_rx = lambda node, f: delivered.__setitem__(0, delivered[0] + 1)

    def refill():
        for i in range(1, k + 1):
            st = sim.st[(i, "g24")]
            while len(st.q) < 5:
                f = Frame("seg", size, i, final=0)
                f.nh, f.band = 0, "g24"
                ch.enqueue(st, f)
        sim.at(sim.now + 1e-3, refill)
    sim.at(0.0, refill)
    while sim._q:
        t, _, fn, a = __import__("heapq").heappop(sim._q)
        if t > seconds:
            break
        sim.now = t
        fn(*a)
    goodput = delivered[0] * size * 8 / seconds / 1e6
    return goodput, ch.collisions / max(ch.tx, 1)


def test_single_link_saturation_efficiency():
    # One sender, 1500 B at 65 Mbps, no A-MPDU: 230 µs data + 44 µs SIFS/ACK
    # + 28 µs DIFS + 67.5 µs mean backoff = 370 µs/frame -> 32.4 Mbps.
    g, coll = saturate(1)
    assert g == pytest.approx(32.4, rel=0.03) and coll == 0


def test_collisions_grow_with_contenders():
    _, c2 = saturate(2)
    _, c10 = saturate(10)
    assert c2 < c10
    assert 0.05 < c10 < 0.35  # Bianchi-order collision rate at CWmin 15


def test_background_share_is_realized_on_an_idle_channel():
    cfg = load_config(BASE)
    sim = Sim(cfg, "V2", n=1, bg_share=0.3, warmup_s=0.0, steady_s=20.0)
    sim.at(0.0, sim.background, "g24")
    while sim._q:
        t, _, fn, a = __import__("heapq").heappop(sim._q)
        if t > 20.0:
            break
        sim.now = t
        fn(*a)
    assert sim.ch["g24"].busy_acc / 20.0 == pytest.approx(0.3, abs=0.04)


def test_tiny_fleet_run_is_clean():
    cfg = load_config(BASE)
    # open floor: a 3-robot fleet in the racked warehouse is coverage-limited
    # by design (see commsim/docs/sim_log.md@6501799), which is not what this test is about.
    r = Sim(cfg, "V3", n=3, warmup_s=5, steady_s=20, layout="open_floor",
            lease_beacon_hz=1.0).run()
    assert r["failed"] == [] and r["ctl_samples"] > 100


def test_gateway_relays_between_robots_that_cannot_hear_each_other():
    # The GUI access point is a mesh router like the robots' (hw/: same image;
    # gw_mode=off there is about internet, not forwarding). Robots 1 and 2 out
    # of each other's range, both in the gateway's: the route must be
    # 1 -> 0 -> 2 and a frame must physically cross the gateway's radio.
    cfg = load_config(BASE)
    sim = Sim(cfg, "V3", n=2, warmup_s=0.0, steady_s=5.0, layout="open_floor",
              fixed_snr={(0, 1): 25.0, (0, 2): 25.0, (1, 2): -20.0},
              positions=[(5, 0), (0, 0), (10, 0)])
    sim.topo()
    assert sim.hop(1, 2) == (0, "g24") and sim.hop(2, 1) == (0, "g24")  # 0 = gateway
    seen = []
    orig = sim.on_frame_rx
    sim.on_frame_rx = lambda node, f: (seen.append(node), orig(node, f))
    msg = {"type": "Status", "src": 1, "t0": 0.0, "data": {"owned": []},
           "reliable": False, "wire": 0}
    sim.net_send(1, Frame("udp", 200, 1, final=2, msg=msg))
    while sim._q and 2 not in seen:
        t, _, fn, a = __import__("heapq").heappop(sim._q)
        if t > 1.0:
            break
        sim.now = t
        fn(*a)
    assert seen == [0, 2]


def test_gateway_hears_every_reachable_robot_within_the_status_timeout():
    # Requirement (2026-10-20): battery, heartbeat and owned tasks of every
    # robot reach the operator GUI at the gateway no matter who else the robot
    # talks to. V4 is neighbor-only Status, so this rides the 1 Hz gateway copy.
    cfg = load_config(BASE)
    r = Sim(cfg, "V4", n=6, warmup_s=5, steady_s=30, layout="open_floor").run()
    assert r["gw_view_violations"] == 0 and r["gw_view_max_s"] < r["status_timeout_s"]
    assert "gateway_view" not in r["failed"]
    # Negative: a design that never sends Status to the gateway must FAIL it.
    sim = Sim(cfg, "V4", n=4, warmup_s=5, steady_s=25, layout="open_floor")
    orig = sim.publish

    def without_gateway(pub_id, typ, size, dsts, data=None, reliable=None):
        if typ == "Status":
            dsts = [d for d in dsts if d != 0]  # 0 = gateway
        return orig(pub_id, typ, size, dsts, data, reliable)
    sim.publish = without_gateway
    r = sim.run()
    assert r["gw_view_violations"] > 0 and "gateway_view" in r["failed"]


def test_same_seed_same_result_across_processes():
    # Station objects in a set iterated in memory order -> results changed
    # between processes for one seed. Run in two fresh interpreters.
    import subprocess
    import sys
    code = ("from commsim.core.fleet import load_config; from commsim.des.sim import Sim; "
            "from commsim.tests.fleet_test import BASE; "
            "r = Sim(load_config(BASE), 'V3', n=8, seed=5, warmup_s=5, steady_s=15).run(); "
            "print(r['ctl_p95_ms'], r['busy_g24'], r['mac_drops'])")
    root = str(BASE.parents[2])
    outs = {subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                           cwd=root).stdout for _ in range(2)}
    assert len(outs) == 1 and outs != {""}


def test_per_has_no_long_tail_below_threshold():
    # 5.7 dB under the 12 Mb/s threshold a 100 B frame must essentially never
    # get through (the old length scaling let 32% through -> routing over dead links)
    assert R.per(1.3, R.bcast_threshold(12.0), 100) > 0.999
    assert R.per(30.0, 7.0, 1500) < 1e-6
    assert R.per(7.0, 7.0, 1000) == pytest.approx(0.5)
    assert R.per(7.0, 7.0, 100) < R.per(7.0, 7.0, 1500)  # short frames slightly easier


def test_legacy_rate_table_exists_and_runs():
    # the per() rewrite once deleted LEGACY_RATES -> NameError for any ht=0 run
    assert R.pick_unicast_rate(20.0, ht=False) == (36.0, 16.0)
    assert R.pick_unicast_rate(20.0, ht=False, cap=12.0) == (12.0, 7.0)
    cfg = load_config(BASE)
    cfg.setdefault("radio_model", {}).update(ht=0.0, max_rate_mbps=12.0)
    assert Sim(cfg, "V3", n=3, warmup_s=2, steady_s=5, layout="open_floor").run()["ctl_samples"] > 0


def test_tcp_session_delivers_to_app_in_order():
    sim = Sim(load_config(BASE), "V2", n=1, warmup_s=0, steady_s=1, layout="open_floor")
    times = []
    sim.at = lambda t, fn, *a: times.append(t) if fn == sim.deliver else None
    fl = sim.flows[(1, 0)]
    from commsim.des.sim import Segment
    msgs = [{"type": "Status", "src": 1, "t0": 0.0, "data": {"owned": []}, "reliable": False,
             "wire": 100} for _ in range(50)]
    fl._deliver(Segment(fl, 0, msgs, 1000))
    fl._deliver(Segment(fl, 1, msgs[:5], 100))
    assert times == sorted(times) and len(set(times)) == len(times)


def test_obstacle_burst_actually_bursts():
    sim = Sim(load_config(BASE), "V3", n=10, warmup_s=0, steady_s=1)
    n = []
    sim.at = lambda t, fn, *a: n.append(t) if fn == sim._publish_obstacle else None
    sim.obstacle_burst(10 * sim.obstacle_rate, 10.0)  # 0.2/s x 10 robots x 10 s ~ 20
    assert 8 <= len(n) <= 40 and all(0 <= t < 10.0 for t in n)


# ---- nodes/fleet_udp.py model (UdpStream, variant HW), 2026-11-13 ----------

def _fleet_udp():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(BASE).parents[2] / "nodes"))
    import fleet_udp
    return fleet_udp


def test_udp_stream_constants_match_the_relay():
    fu = _fleet_udp()
    from commsim.des.sim import UdpStream as U
    assert (U.RTO_MIN_S, U.RTO_MAX_S, U.RESEND_BURST, U.MAX_AGE_S, U.MAX_HELD, U.PROBE_AFTER) == \
        (fu.RTO_MIN_S, fu.RTO_MAX_S, fu.RESEND_BURST, fu.MAX_AGE_S, fu.MAX_HELD, fu.PROBE_AFTER)
    assert (R.FLEET_UDP_STATUS, R.FLEET_UDP_DATA, R.FLEET_UDP_ACK) == \
        (fu.STATUS_H.size, fu.DATA_H.size, fu.ACK_H.size)


def _pair(**kw):
    """Gateway and one robot on a clean fixed link, fleet_udp only."""
    sim = Sim(load_config(BASE), "HW", n=1, warmup_s=0, steady_s=30, layout="open_floor",
              fixed_snr={(0, 1): 25.0}, positions=[(0, 0), (5, 0)], **kw)
    sim.topo()
    got = []
    sim.deliver = lambda dst, m, hops, via_bcast=False: got.append(m["data"]["i"])
    return sim, got, lambda i: sim.publish(1, "Claim", 127, [0], {"i": i})


def test_udp_stream_resends_through_an_outage_in_order():
    sim, got, send = _pair()
    for i in range(5):
        sim.at(0.1 * i, send, i)
    sim.at(1.0, sim.block_link, 0, 1)
    for i in range(5, 15):
        sim.at(1.1 + 0.1 * (i - 5), send, i)
    sim.at(4.0, sim.unblock_link, 0, 1)
    sim.step(20.0)
    assert got == list(range(15))
    assert sim.m["udp_resent"] > 0 and sim.m["udp_expired"] == 0
    assert not any(f.inflight for f in sim.flows.values())  # zenoh carried nothing


def test_udp_stream_gives_up_after_max_age_and_the_receiver_skips_the_gap():
    sim, got, send = _pair()
    sim.at(0.1, send, 0)
    sim.at(0.5, sim.block_link, 0, 1)
    for i in (1, 2, 3):
        sim.at(1.0 + 0.1 * i, send, i)
    sim.at(13.0, sim.unblock_link, 0, 1)
    sim.at(15.0, send, 4)
    sim.step(20.0)
    assert got == [0, 4]  # 1-3 expired; 4 did not wait behind them
    assert sim.m["udp_expired"] == 3 and sim.m["udp_skipped"] == 3


def test_udp_stream_follows_a_restarted_sender():
    sim, got, send = _pair()
    for i in range(3):
        sim.at(0.1 * i, send, i)
    sim.at(1.0, sim.streams[(1, 0)].restart_sender)  # relay restart: seq back to 1
    sim.at(1.1, send, 3)
    sim.step(5.0)
    assert got == [0, 1, 2, 3]


def test_hw_variant_is_clean_and_zenoh_free():
    cfg = load_config(BASE)
    r = Sim(cfg, "HW", n=3, warmup_s=5, steady_s=40, layout="open_floor").run()
    assert r["failed"] == [] and r["tasks_transport"] == "udp" and r["status_hz"] == 5.0
    assert not any(k.startswith(("seg", "tcp")) for k in r["airtime_share"])
    assert "udata:Claim" in r["airtime_share"] or "udata:LeaseBeacon" in r["airtime_share"]


def test_gateway_heartbeat_keeps_a_lone_robot_bidding():
    # One robot and the gateway (the demo): without zenoh's transport
    # liveness the robot hears only the gateway, so fleet_tasks' 1 Hz
    # heartbeat is all that keeps it from calling itself isolated.
    cfg = load_config(BASE)
    isolations = []
    for heartbeat in (True, False):
        sim = Sim(cfg, "HW", n=1, warmup_s=5, steady_s=40, layout="open_floor")
        sim.nodes[1].pos = (10.0, 4.0)
        sim.fleet_gw = heartbeat
        isolations.append(sim.run()["isolated_events"])
    assert isolations[0] == 0 and isolations[1] > 0


# ---- shared obstacle tracks on the mesh (issue #62) ------------------------

def _track_share():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "nodes"))
    import fleet_radio
    import track_share
    return fleet_radio, track_share


def test_fleet_tracks_budget_matches_the_node_and_the_encoder():
    fr, ts = _track_share()
    ft = load_config(BASE)["fleet_tracks"]
    node = ts.load_config(ts.DEFAULT_CONFIG)
    assert (ft["hz"], ft["max_tracks"]) == (node["share_hz"], node["max_tracks"])
    tr = {"id": 137, "p": [12.25, -2.43], "v": [0.39, -0.92], "r": 0.25, "t": 1234.56,
          "lag": 0.12, "P": [0.004, 0.0, 0.008, 0.0, 0.004, 0.0, 0.008, 0.04, -0.0, 0.04]}
    size = lambda n: len(fr.encode_tracks("robot_0", 4211, [tr] * n, stamp=1765000000.12))  # noqa: E731
    per = (size(8) - size(1)) / 7
    assert abs(per - ft["track_bytes"]) <= 5
    assert abs(size(1) - per - ft["envelope_bytes"]) <= 5
    # a full snapshot plus mesh and relay headers stays inside one 1500 B frame
    assert size(ft["max_tracks"]) + R.BATMAN_UNICAST + R.IP_UDP + R.FLEET_UDP_STATUS <= 1500


def test_hw_variant_carries_tracks_inside_the_thresholds():
    cfg = load_config(BASE)
    r = Sim(cfg, "HW", n=3, warmup_s=5, steady_s=40, layout="open_floor").run()
    assert r["failed"] == []
    assert r["tracks_sent"] > 0 and r["tracks_delivery"] >= 0.95
    assert r["tracks_p95_ms"] < 150
    assert 0 < r["airtime_share"]["udp:ObstacleTracks"] < 0.5
    # every robot reporting a full snapshot all the time is still not what
    # fills the channel
    worst = load_config(BASE)
    worst["fleet_tracks"] |= {"duty": 1.0, "tracks_per_msg": worst["fleet_tracks"]["max_tracks"]}
    w = Sim(worst, "HW", n=3, warmup_s=5, steady_s=40, layout="open_floor").run()
    assert w["failed"] == [] and max(w["busy_g24"], w["busy_g5"]) < 0.10


def test_tracks_off_leaves_the_rest_of_the_run_unchanged():
    off = load_config(BASE)
    off["fleet_tracks"]["hz"] = 0
    r = Sim(off, "HW", n=3, warmup_s=5, steady_s=40, layout="open_floor").run()
    assert r["tracks_sent"] == 0 and "udp:ObstacleTracks" not in r["airtime_share"]
    assert r["failed"] == []
