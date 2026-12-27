"""One fleet list -> every node's addresses, radio MACs and middleware config.

Pure python (PyYAML only), no ROS: it runs on the host for offline tests and
inside the VM to generate what each emulated namespace loads.

    python3 -m commsim.core.fleet gen commsim/configs/base.yaml --out OUT_DIR
    python3 -m commsim.core.fleet check OUT_DIR --subnet 10.42.0.0/24

`check` is the static half of scripts/check_isolation.sh: a config that
listens or connects outside the fleet subnet (e.g. on the eduroam interface
of an operator laptop) or leaves multicast scouting on is a violation.
"""
from __future__ import annotations

import argparse
import copy
import ipaddress
import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

BAND_INDEX = {"g24": 1, "g5": 2}
# nodes/fleet_radio.py / fleet_tasks.py topic names (commsim stays importable
# without nodes/; tests/fleet_bridge_test.py keeps them equal).
STATUS_TOPIC = "/fleet/status"
TASKS_TOPIC = "/fleet/tasks"
INTENT_TOPIC = "/fleet/intent"
TRACKS_TOPIC = "/fleet/tracks"


def deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load_config(*paths: str | Path) -> dict:
    """Merge YAML layers left to right (base, variant, layout, scenario, sweep)."""
    cfg: dict = {}
    for p in paths:
        with open(p, encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if not isinstance(raw, dict):
            raise ValueError(f"{p}: expected a mapping")
        cfg = deep_merge(cfg, raw)
    return cfg


@dataclass(frozen=True)
class Node:
    robot_id: int
    name: str
    ip: str
    is_gateway: bool
    macs: dict = field(default_factory=dict, compare=False, hash=False)


def build_fleet(cfg: dict) -> list[Node]:
    fl = cfg["fleet"]
    net = ipaddress.ip_network(fl["subnet"])
    gw = int(fl.get("gateway_id", 0))
    n = int(fl["robots"])
    ids = [gw] + [i for i in range(1, n + 2) if i != gw][:n]
    # robot_id is uint8 on the wire (FleetHeader); the host part must also fit.
    if max(ids) > 255:
        raise ValueError(f"robot_id {max(ids)} does not fit uint8")
    if max(ids) + 1 >= net.num_addresses - 1:
        raise ValueError(f"subnet {net} too small for {n} robots + gateway")
    bands = fl.get("bands", ["g24"])
    nodes = []
    for rid in ids:
        macs = {b: f"02:{BAND_INDEX[b]:02x}:00:00:00:{rid:02x}" for b in bands}
        nodes.append(Node(
            robot_id=rid,
            name="gateway" if rid == gw else f"robot_{rid}",
            ip=str(net.network_address + 1 + rid),
            is_gateway=rid == gw,
            macs=macs,
        ))
    return nodes


def zenoh_router_config(node: Node, fleet: list[Node], cfg: dict) -> dict:
    """zenohd config for one machine. Nodes reach it on tcp/localhost:7447."""
    port = int(cfg["fleet"].get("zenoh_port", 7447))
    z = cfg.get("zenoh", {})
    return {
        "mode": "router",
        "listen": {"endpoints": [f"tcp/{node.ip}:{port}", f"tcp/127.0.0.1:{port}"]},
        # lower_id: dial only lower ids -> one TCP session per pair (see base.yaml)
        "connect": {"endpoints": [f"tcp/{p.ip}:{port}" for p in fleet if p != node and (
            z.get("connect", "lower_id") == "all" or p.robot_id < node.robot_id)]},
        # Explicit peers from the fleet list only: no multicast discovery, no
        # gossip — discovery must never depend on whatever else is on the air.
        "scouting": {"multicast": {"enabled": False}, "gossip": {"enabled": False}},
        "transport": {
            "link": {"tx": {
                "lease": int(z.get("transport_lease_ms", 10000)),
                "keep_alive": int(z.get("keep_alive", 4)),
            }},
            # Emulated robots share the host's /dev/shm; SHM would let data
            # skip the radio entirely and make every latency number a lie.
            "shared_memory": {"enabled": bool(z.get("shared_memory", False))},
        },
    }


def udp_topics(cfg: dict) -> list[str]:
    """Fleet topics nodes/fleet_udp.py carries on real hardware; the zenoh
    bridge carries the rest. One split, so a topic is never on both (every
    peer would get it twice) or on neither."""
    rb = cfg.get("hardware", {}).get("ros_bridge", {})
    udp = set()
    if cfg.get("protocol", {}).get("status_transport", "tcp") == "udp":
        # Tracks ride with Status: the same newest-wins class in fleet_udp.
        udp |= {STATUS_TOPIC, TRACKS_TOPIC}
    if rb.get("tasks_transport", "tcp") == "udp":
        udp |= {TASKS_TOPIC, INTENT_TOPIC}
    return [t for t in rb.get("topics", []) if t in udp]


def ros_bridge_config(node: Node, fleet: list[Node], cfg: dict) -> dict | None:
    """zenoh-bridge-ros2dds config for one real host: the zenohd router config
    above (same endpoints, lease, scouting) plus the ROS side, which exposes
    only the fleet topics. Without an allow list the bridge forwards every
    topic it discovers, cameras included (check_bridge_config refuses that).
    None when nodes/fleet_udp.py carries every fleet topic: no bridge runs."""
    rb = cfg.get("hardware", {}).get("ros_bridge", {})
    udp = udp_topics(cfg)
    topics = [t for t in rb.get("topics", []) if t not in udp]
    if not topics:
        return None
    # Anchored: the bridge matches allow entries as regexes, and an
    # unanchored "/fleet/status" would also pass "/fleet/status_debug".
    allow = ["^" + re.escape(t) + "$" for t in topics]
    conf = zenoh_router_config(node, fleet, cfg)
    # Fleet address only: nothing on the host speaks zenoh to the bridge (the
    # ROS side is DDS over loopback), so the localhost listener zenohd keeps
    # for rmw_zenoh nodes would just be one more open port.
    conf["listen"]["endpoints"] = [f"tcp/{node.ip}:{int(cfg['fleet'].get('zenoh_port', 7447))}"]
    # Re-dial the lower-id peer forever with a capped backoff. 2026-11-11: the
    # robot's session to the gateway dropped at 03:26:54 UTC (mesh link fine
    # the whole time) and never came back; both bridges logged "Remote ROS 2
    # bridge left" and nothing crossed until the robot's bridge was restarted.
    if conf["connect"]["endpoints"]:
        conf["connect"]["exit_on_failure"] = False
        conf["connect"]["retry"] = {"period_init_ms": 1000, "period_max_ms": 4000,
                                    "period_increase_factor": 2}
    conf["plugins"] = {"ros2dds": {
        "domain": int(rb.get("domain", {}).get("gateway" if node.is_gateway else "robot", 0)),
        "ros_automatic_discovery_range": "LOCALHOST",
        "allow": {"publishers": allow, "subscribers": allow},
        "pub_priorities": [f"^{re.escape(t)}$={p}" for t, p in rb.get("priorities", {}).items()],
    }}
    return conf


def zenoh_override(conf: dict) -> str:
    """The same router config as a ZENOH_CONFIG_OVERRIDE string, layered on
    rmw_zenoh's DEFAULT_RMW_ZENOH_ROUTER_CONFIG. Those defaults are a 60 s
    lease / keep_alive 2 — far outside our timer ordering, so the override is
    load-bearing, not cosmetic."""
    def j(v):
        return json.dumps(v).replace(" ", "")
    tx = conf["transport"]["link"]["tx"]
    return ";".join([
        f"listen/endpoints={j(conf['listen']['endpoints'])}",
        f"connect/endpoints={j(conf['connect']['endpoints'])}",
        "scouting/multicast/enabled=false",
        "scouting/gossip/enabled=false",
        f"transport/link/tx/lease={tx['lease']}",
        f"transport/link/tx/keep_alive={tx['keep_alive']}",
        f"transport/shared_memory/enabled={j(conf['transport']['shared_memory']['enabled'])}",
    ])


def fleet_udp_config(node: Node, fleet: list[Node], cfg: dict) -> dict:
    """nodes/fleet_udp.py endpoint for one machine. Bound to the MESH address
    only — never 0.0.0.0, which would also accept packets on an operator
    laptop's campus Wi-Fi interface. Recipients: every peer (V2-style).
    Neighbor-only recipient selection over UDP needs a subscription mechanism
    (open item). `topics` empty = the bridge carries everything, no relay."""
    port = int(cfg["protocol"].get("status_udp_port", 7450))
    return {"bind": f"{node.ip}:{port}",
            "peers": [f"{p.ip}:{port}" for p in fleet if p != node],
            "topics": udp_topics(cfg)}


def cyclone_config_xml(node: Node, fleet: list[Node]) -> str:
    peers = "\n".join(f'        <Peer Address="{p.ip}"/>' for p in fleet if p != node)
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces><NetworkInterface address="{node.ip}"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <Peers>
{peers}
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
"""


def write_lf(path: Path, text: str) -> None:
    """Bundle files land on Linux hosts and OpenWrt: LF + UTF-8 even when
    generated on Windows, whose defaults (CRLF, cp1252) break `sh` (2026-11-09)."""
    path.write_text(text, encoding="utf-8", newline="\n")


def generate(cfg: dict, out: Path) -> list[Node]:
    fleet = build_fleet(cfg)
    out.mkdir(parents=True, exist_ok=True)
    for node in fleet:
        d = out / node.name
        d.mkdir(exist_ok=True)
        write_lf(d / "zenohd.json5",
                 json.dumps(zenoh_router_config(node, fleet, cfg), indent=2) + "\n")
        write_lf(d / "cyclonedds.xml", cyclone_config_xml(node, fleet))
        (d / "status_udp.json").unlink(missing_ok=True)  # fleet_udp.json's old name
        write_lf(d / "fleet_udp.json",
                 json.dumps(fleet_udp_config(node, fleet, cfg), indent=2) + "\n")
        write_lf(d / "zenoh_override.txt",
                 zenoh_override(zenoh_router_config(node, fleet, cfg)) + "\n")
    write_lf(out / "fleet.json", json.dumps(
        [{"robot_id": n.robot_id, "name": n.name, "ip": n.ip,
          "is_gateway": n.is_gateway, "macs": n.macs} for n in fleet], indent=2) + "\n")
    return fleet


_ENDPOINT = re.compile(r"^(tcp|udp|quic|tls)/\[?([0-9a-fA-F:.]+)\]?:(\d+)$")


def check_zenoh_config(conf: dict, subnet: str) -> list[str]:
    """Violations of the network-isolation rules for one zenohd config."""
    net = ipaddress.ip_network(subnet)
    bad = []
    for section in ("listen", "connect"):
        for ep in conf.get(section, {}).get("endpoints", []):
            m = _ENDPOINT.match(ep)
            if not m:
                bad.append(f"{section}: unparseable or non-IP endpoint {ep!r}")
                continue
            addr = ipaddress.ip_address(m.group(2))
            if addr.is_unspecified:
                bad.append(f"{section}: {ep} binds every interface (incl. campus Wi-Fi)")
            elif not (addr in net or (section == "listen" and addr.is_loopback)):
                bad.append(f"{section}: {ep} is outside fleet subnet {net}")
    scout = conf.get("scouting", {})
    if scout.get("multicast", {}).get("enabled", True):
        bad.append("scouting.multicast is not disabled")
    if conf.get("transport", {}).get("shared_memory", {}).get("enabled", False):
        bad.append("transport.shared_memory is enabled")
    return bad


def check_bridge_config(conf: dict, subnet: str) -> list[str]:
    bad = check_zenoh_config(conf, subnet)
    ros = conf.get("plugins", {}).get("ros2dds", {})
    allow = ros.get("allow", {})
    if not allow.get("publishers") or not allow.get("subscribers"):
        bad.append("ros2dds.allow is empty: the bridge would put every ROS topic on the mesh")
    for kind in ("service_servers", "service_clients", "action_servers", "action_clients"):
        if allow.get(kind):
            bad.append(f"ros2dds.allow.{kind} is set: only fleet topics cross the mesh")
    if ros.get("ros_automatic_discovery_range") != "LOCALHOST":
        bad.append("ros2dds discovery is not LOCALHOST: "
                   "the bridge's DDS side would reach other hosts")
    if "rest" in conf.get("plugins", {}):
        bad.append("rest plugin enabled: unauthenticated admin API")
    return bad


def check_fleet_udp_config(conf: dict, subnet: str) -> list[str]:
    net = ipaddress.ip_network(subnet)
    bad = []
    for label, ep in [("bind", conf["bind"])] + [("peer", e) for e in conf["peers"]]:
        addr = ipaddress.ip_address(ep.rsplit(":", 1)[0])
        if addr.is_unspecified:
            bad.append(f"fleet udp {label} {ep} binds every interface (incl. campus Wi-Fi)")
        elif addr not in net:
            bad.append(f"fleet udp {label} {ep} is outside fleet subnet {net}")
    return bad


def check_dir(out: Path, subnet: str) -> list[str]:
    bad = []
    files = sorted(out.glob("*/zenohd.json5"))
    if not files:
        return [f"{out}: no */zenohd.json5 found"]
    for f in files:
        bad += [f"{f}: {v}" for v in check_zenoh_config(json.loads(f.read_text()), subnet)]
    for f in sorted(out.glob("*/bridge.json5")):
        bad += [f"{f}: {v}" for v in check_bridge_config(json.loads(f.read_text()), subnet)]
    for f in sorted(out.glob("*/fleet_udp.json")):
        conf = json.loads(f.read_text())
        bad += [f"{f}: {v}" for v in check_fleet_udp_config(conf, subnet)]
        b = f.parent / "bridge.json5"
        ros = json.loads(b.read_text()).get("plugins", {}).get("ros2dds", {}) if b.exists() else {}
        bridged = ros.get("allow", {}).get("publishers", [])
        for t in conf.get("topics", []):
            if "^" + re.escape(t) + "$" in bridged:
                bad.append(f"{f}: {t} is carried by both fleet_udp and the bridge")
    return bad


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gen")
    g.add_argument("configs", nargs="+")
    g.add_argument("--out", required=True, type=Path)
    g.add_argument("--allow-timer-violations", action="store_true",
                   help="write configs anyway (e.g. to reproduce spec_original.yaml)")
    c = sub.add_parser("check")
    c.add_argument("dir", type=Path)
    c.add_argument("--subnet", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "gen":
        cfg = load_config(*a.configs)
        from commsim.core.timers import check as check_timers
        bad = check_timers(cfg)
        for v in bad:
            print(f"TIMER ORDER: {v}", file=sys.stderr)
        if bad and not a.allow_timer_violations:
            print("refusing to write configs (--allow-timer-violations to override)",
                  file=sys.stderr)
            return 2
        fleet = generate(cfg, a.out)
        print(f"generated {len(fleet)} nodes in {a.out}")
        return 0
    bad = check_dir(a.dir, a.subnet)
    for v in bad:
        print(f"VIOLATION {v}", file=sys.stderr)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
