#!/usr/bin/env python3
"""The README's comms test grid: issue #18's cases run in fleetsim and drawn
top-down into one GIF (docs/media/demos/comms_tests_grid.gif).

No GPU, no Isaac, no ROS: every case is a headless fleetsim run (seconds on
a laptop CPU), and each frame is drawn from the run's recorded events with
PIL. The Isaac obstacle grid next to it in the README needs a workstation
GPU for minutes per case; this one regenerates anywhere in about a minute.

    /usr/bin/python3 scripts/comms_gifs.py              # run every case, render the grid
    /usr/bin/python3 scripts/comms_gifs.py --no-run     # re-render the last runs only
    /usr/bin/python3 scripts/comms_gifs.py --only relay_chain --out /tmp/x.gif

System python3 with numpy, PyYAML and Pillow (requirements-dev.txt), from the
repo root. Runs land in data/fleetsim/readme_<case>/ (gitignored), so each
case can also be opened in the operator view's replay.

What is drawn: the floor (racks slate), the gateway (black triangle), radio
links (thin grey, radio runs only), each robot's route to the gateway as the
network model chose it (green; recorded in the `links` event's `routes` since
2026-12-26), a dashed red ring on a robot that can't reach the gateway, dead
robots grey, obstacle notices as an amber line from the robot that saw the
mover to the robot it warned, walkers orange, contacts as a red X. The badge
is the run's own verdict (score.json), not this script's opinion.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import subprocess
import sys
from bisect import bisect_right
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from simtest.events import MapGrid  # noqa: E402

RESULTS = REPO / "data" / "fleetsim"
OUT = REPO / "docs" / "media" / "demos" / "comms_tests_grid.gif"

# id, title, scenario, extra fleetsim args, crop [x0, y0, x1, y1] m, sim-time
# window [t0, t1] (None = the run's end), focus robot (its route is drawn
# heavy and its hop count captioned).
CASES = [
    dict(id="relay_chain", title="Relay chain: 3 hops", scenario="comms_relay_chain",
         args=[], crop=[0, 0, 60, 40], window=[0, 190], focus="robot_1"),
    dict(id="relay_dropout", title="Relay dies: cut off, rejoins", scenario="comms_relay_dropout",
         args=[], crop=[0, 0, 60, 40], window=[40, 130], focus="robot_1"),
    dict(id="blind_on", title="Blind corner: peer warns", scenario="comms_blind_corner",
         args=[], crop=[21, 13, 39, 25], window=[27, 47], focus="robot_0"),
    dict(id="blind_off", title="Blind corner: no warning", scenario="comms_blind_corner",
         args=["--set", "obstacle_share.enabled=false"], crop=[21, 13, 39, 25], window=[27, 47],
         focus="robot_0"),
    dict(id="partition", title="Partition: 4 of 10 cut off", scenario="partition_heal",
         args=[], crop=[0, 0, 60, 40], window=[40, 150], focus=None),
    dict(id="mesh", title="24-robot mesh routes", scenario="fleet_scale",
         args=["--robots", "24", "--duration", "300"], crop=[0, 0, 80, 50], window=[0, 300],
         focus=None),
]

TILE_W, TILE_H, HEAD_H, FOOT_H, COLS = 300, 200, 22, 30, 3
FRAMES, FRAME_MS = 100, 100

BG = (226, 231, 238)
FREE = (241, 244, 248)
RACK = (122, 133, 150)
HEAD_BG = (28, 31, 36)
HEAD_FG = (240, 240, 240)
PASS_BG, FAIL_BG = (110, 140, 60), (190, 60, 55)
LINK = (178, 188, 206)
ROUTE = (46, 160, 96)
ROUTE_FAINT = (128, 196, 152)
CUT = (214, 69, 69)
NOTICE = (240, 160, 32)
WALKER = (236, 120, 40)
DEAD = (150, 150, 150)
TEXT = (40, 44, 52)
# No orange: that is the walker's.
ROBOT_COLOURS = [(52, 110, 220), (140, 80, 200), (30, 150, 160), (200, 70, 130),
                 (90, 110, 140), (110, 130, 30)]

NOTICE_SHOW_S = 0.8     # an amber line stays this long after a delivery
CONTACT_SHOW_S = 4.0


def font(size: int, bold: bool = False):
    names = (["DejaVuSans-Bold.ttf", "NotoSans-Bold.ttf"] if bold
             else ["DejaVuSans.ttf", "NotoSans-Regular.ttf"])
    for d in ("/usr/share/fonts/truetype/dejavu", "/usr/share/fonts/truetype/noto"):
        for n in names:
            p = Path(d) / n
            if p.exists():
                return ImageFont.truetype(str(p), size)
    return ImageFont.load_default(size)


F_HEAD, F_BADGE, F_SMALL, F_LABEL = font(12, True), font(10, True), font(10), font(9, True)


# ---- running ---------------------------------------------------------------

def run_case(c: dict) -> Path:
    out = RESULTS / f"readme_{c['id']}"
    cmd = [sys.executable, "-m", "fleetsim", "run", c["scenario"], *c["args"],
           "--out", str(out), "--quiet"]
    print("$", " ".join(cmd[1:]), flush=True)
    # A FAIL verdict (exit 1) is a result, not an error: the no-warning case
    # is meant to fail. Only an invalid scenario (2) or a crash stops us.
    rc = subprocess.run(cmd, cwd=REPO).returncode
    if rc not in (0, 1):
        raise SystemExit(f"fleetsim exited {rc} on {c['scenario']}")
    return out


# ---- reading ---------------------------------------------------------------

class Run:
    def __init__(self, d: Path):
        self.dir = d
        self.score = json.loads((d / "score.json").read_text())
        scn = json.loads((d / "scenario.json").read_text())
        self.radio = scn["config"]["network"]["model"] == "radio"
        self.gt_t, self.gt = [], []
        self.links_t, self.links = [], []
        self.notices, self.contacts, self.disturb, self.blocked = [], [], [], []
        self.world = None
        self.t_end = 0.0
        with gzip.open(d / "events.jsonl.gz", "rt") as fh:
            for line in fh:
                ev = json.loads(line)
                s, t = ev["s"], float(ev.get("t", 0.0))
                self.t_end = max(self.t_end, t)
                if s == "gt":
                    self.gt_t.append(t)
                    self.gt.append((ev.get("robots") or {}, ev.get("actors") or {}))
                elif s == "world":
                    self.world = ev
                elif s == "links":
                    self.links_t.append(t)
                    self.links.append((ev.get("links") or [], ev.get("routes") or {}))
                elif s == "notice":
                    self.notices.append((t, ev["from"], ev["rid"], ev["x"], ev["y"]))
                elif s == "contact":
                    self.contacts.append((t, ev.get("x"), ev.get("y")))
                elif s == "disturb":
                    self.disturb.append((t, ev))
                elif s == "nav" and ev.get("event") in ("blocked", "unblocked"):
                    self.blocked.append((t, ev["rid"], ev["event"], ev.get("by")))
        if self.world is None:
            raise SystemExit(f"{d}: no world event (recorded before 2026-11-03?)")
        self.grid = MapGrid.from_json(self.world["grid"])
        self.gateway = self.world["gateway"]
        self.body_r = float(self.world.get("body_r", 0.25))
        self.rids = sorted(self.gt[0][0], key=lambda r: int(r.split("_")[1]))

    def at(self, t: float):
        i = max(0, bisect_right(self.gt_t, t) - 1)
        return self.gt[i]

    def links_at(self, t: float):
        i = bisect_right(self.links_t, t) - 1
        return self.links[i] if i >= 0 else ([], {})

    def dead_at(self, t: float) -> set:
        dead = set()
        for td, ev in self.disturb:
            if td > t or "kill" not in ev:
                continue
            who = ev["kill"] if isinstance(ev["kill"], str) else ev.get("rid")
            if who is None:
                continue
            (dead.add if ev.get("on") else dead.discard)(who)
        return dead

    def cut_at(self, t: float) -> set:
        """Robots in a partition's named group (the one without the gateway)."""
        cut = set()
        for td, ev in self.disturb:
            if td > t or "partition" not in ev:
                continue
            groups = ev["partition"]
            if ev.get("on"):
                cut = {r for g in groups if isinstance(g, list) for r in g}
            else:
                cut = set()
        return cut

    def blocked_by(self, rid: str, t: float):
        by = None
        for tb, r, e, b in self.blocked:
            if tb > t:
                break
            if r == rid:
                by = b if e == "blocked" else None
        return by


# ---- drawing ---------------------------------------------------------------

class View:
    def __init__(self, run: Run, crop):
        self.x0, self.y0, self.x1, self.y1 = crop
        sx = TILE_W / (self.x1 - self.x0)
        sy = (TILE_H) / (self.y1 - self.y0)
        self.s = min(sx, sy)
        self.ox = (TILE_W - self.s * (self.x1 - self.x0)) / 2
        self.oy = (TILE_H - self.s * (self.y1 - self.y0)) / 2
        g = run.grid
        rgb = np.empty((g.height, g.width, 3), np.uint8)
        rgb[:] = FREE
        rgb[g.data >= 50] = RACK
        img = Image.fromarray(rgb[::-1])  # row 0 is y = oy; images grow down
        # world -> pixels for the whole grid, then paste it under the crop
        gw_px = (g.width * g.resolution * self.s, g.height * g.resolution * self.s)
        big = img.resize((max(1, round(gw_px[0])), max(1, round(gw_px[1]))), Image.NEAREST)
        self.floor = Image.new("RGB", (TILE_W, TILE_H), BG)
        tlx, tly = self.px(g.ox, g.oy + g.height * g.resolution)
        self.floor.paste(big, (round(tlx), round(tly)))

    def px(self, x: float, y: float):
        return (self.ox + (x - self.x0) * self.s, self.oy + (self.y1 - y) * self.s)


def ring(d: ImageDraw.ImageDraw, c, r, colour, width=2, dashed=False):
    if not dashed:
        d.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], outline=colour, width=width)
        return
    for k in range(0, 360, 40):
        d.arc([c[0] - r, c[1] - r, c[0] + r, c[1] + r], k, k + 22, fill=colour, width=width)


def node_xy(run: Run, robots: dict, node: int):
    if node == 0:
        return run.gateway
    p = robots.get(f"robot_{node - 1}")
    return None if p is None else (p["x"], p["y"])


def draw_frame(case: dict, run: Run, view: View, t: float) -> Image.Image:
    im = view.floor.copy()
    d = ImageDraw.Draw(im)
    robots, actors = run.at(t)
    links, routes = run.links_at(t)
    dead = run.dead_at(t)
    cut = run.cut_at(t)
    few = len(run.rids) <= 6
    rpx = max(5.0, run.body_r * view.s)
    focus = case.get("focus")

    if run.radio:
        for a, b, _snr in links:
            pa, pb = node_xy(run, robots, a), node_xy(run, robots, b)
            if pa and pb:
                d.line([view.px(*pa), view.px(*pb)], fill=LINK, width=1)
        for rid in run.rids:
            route = routes.get(rid) or []
            if len(route) < 2 or rid in dead:
                continue
            pts = [node_xy(run, robots, n) for n in route]
            if any(p is None for p in pts):
                continue
            heavy = rid == focus or focus is None and few
            d.line([view.px(*p) for p in pts], fill=ROUTE if heavy else ROUTE_FAINT,
                   width=3 if heavy else (2 if focus is None else 1))

    gx, gy = view.px(*run.gateway)
    d.polygon([(gx, gy - 7), (gx - 6, gy + 5), (gx + 6, gy + 5)], fill=(20, 20, 20))

    # notices: who warned whom, about where
    for tn, src, dst, ox, oy in run.notices:
        if t - NOTICE_SHOW_S <= tn <= t:
            ps, pd = robots.get(src), robots.get(dst)
            if ps and pd:
                d.line([view.px(ps["x"], ps["y"]), view.px(pd["x"], pd["y"])], fill=NOTICE, width=2)
            ring(d, view.px(ox, oy), max(5, 0.35 * view.s), NOTICE, 2)

    for a in actors.values():
        if a is None:
            continue
        c = view.px(a["x"], a["y"])
        r = max(4.0, 0.25 * view.s)
        d.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=WALKER, outline=(150, 70, 20))

    for k, rid in enumerate(run.rids):
        p = robots.get(rid)
        if p is None:
            continue
        c = view.px(p["x"], p["y"])
        colour = DEAD if rid in dead else ROBOT_COLOURS[k % len(ROBOT_COLOURS)]
        d.ellipse([c[0] - rpx, c[1] - rpx, c[0] + rpx, c[1] + rpx], fill=colour,
                  outline=(255, 255, 255))
        hx, hy = math.cos(p["yaw"]), -math.sin(p["yaw"])
        d.line([c, (c[0] + hx * rpx, c[1] + hy * rpx)], fill=(255, 255, 255), width=1)
        if rid in dead:
            d.line([(c[0] - rpx, c[1] - rpx), (c[0] + rpx, c[1] + rpx)], fill=CUT, width=2)
            d.line([(c[0] - rpx, c[1] + rpx), (c[0] + rpx, c[1] - rpx)], fill=CUT, width=2)
        unreachable = (rid in cut) or (run.radio and run.links_t and not routes.get(rid)
                                        and rid not in dead)
        if unreachable:
            ring(d, c, rpx + 4, CUT, 2, dashed=True)
        if few:
            d.text((c[0] + rpx + 2, c[1] - rpx - 9), f"R{k}", fill=TEXT, font=F_LABEL)

    for tc, x, y in run.contacts:
        if t - CONTACT_SHOW_S <= tc <= t and x is not None:
            c, r = view.px(x, y), 7
            d.line([(c[0] - r, c[1] - r), (c[0] + r, c[1] + r)], fill=CUT, width=3)
            d.line([(c[0] - r, c[1] + r), (c[0] + r, c[1] - r)], fill=CUT, width=3)

    return im, caption(case, run, t, routes, cut)


def caption(case, run: Run, t, routes, cut) -> list[str]:
    lines = []
    f = case.get("focus")
    if f and run.radio:
        route = routes.get(f) or []
        k = run.rids.index(f)
        lines.append(f"R{k} cut off from gateway" if not route
                     else f"R{k} → gateway: {len(route) - 1} hop{'s' if len(route) > 2 else ''}")
    if f and not run.radio:
        k = run.rids.index(f)
        warned = any(t - NOTICE_SHOW_S <= tn <= t and dst == f for tn, _s, dst, _x, _y in run.notices)
        by = run.blocked_by(f, t)
        hit = any(t - CONTACT_SHOW_S <= tc <= t for tc, _x, _y in run.contacts)
        if hit:
            lines.append(f"contact: R{k} and the walker")
        elif by == "notice":
            lines.append(f"R{k} stopped on the warning")
        elif by == "actor":
            lines.append(f"R{k} sees the walker")
        elif warned:
            lines.append(f"R1 warns R{k}")
    if cut:
        lines.append(f"{len(cut)} robots partitioned")
    if not f and run.radio:
        n = sum(1 for r in run.rids if routes.get(r))
        hops = [len(routes[r]) - 1 for r in run.rids if routes.get(r)]
        if hops:
            lines.append(f"{n}/{len(run.rids)} reach gateway, max {max(hops)} hops")
    return lines[:2]


def tile(case: dict, frame: Image.Image, lines: list[str], t: float, ok: bool) -> Image.Image:
    out = Image.new("RGB", (TILE_W, TILE_H + HEAD_H + FOOT_H), (255, 255, 255))
    out.paste(frame, (0, HEAD_H))
    d = ImageDraw.Draw(out)
    d.rectangle([0, 0, TILE_W, HEAD_H - 1], fill=HEAD_BG)
    y = TILE_H + HEAD_H + 2
    for ln in lines:
        d.text((6, y), ln, fill=TEXT, font=F_SMALL)
        y += 13
    ts = f"t = {t:.0f} s"
    d.text((TILE_W - 6 - d.textlength(ts, font=F_SMALL), TILE_H + HEAD_H + 2), ts,
           fill=(110, 116, 128), font=F_SMALL)
    d.text((6, 4), case["title"], fill=HEAD_FG, font=F_HEAD)
    label = "PASS" if ok else "FAIL"
    w = d.textlength(label, font=F_BADGE) + 10
    d.rectangle([TILE_W - w - 4, 3, TILE_W - 4, HEAD_H - 4], fill=PASS_BG if ok else FAIL_BG)
    d.text((TILE_W - w + 1, 5), label, fill=(255, 255, 255), font=F_BADGE)
    return out


def render(cases, out: Path) -> None:
    runs = []
    for c in cases:
        d = RESULTS / f"readme_{c['id']}"
        if not (d / "events.jsonl.gz").exists():
            raise SystemExit(f"{d} missing: run without --no-run first")
        r = Run(d)
        runs.append((c, r, View(r, c["crop"])))
    rows = math.ceil(len(cases) / COLS)
    cols = min(COLS, len(cases))
    frames = []
    for i in range(FRAMES):
        th = TILE_H + HEAD_H + FOOT_H
        sheet = Image.new("RGB", (cols * TILE_W + (cols - 1) * 2, rows * th + (rows - 1) * 2),
                          (200, 204, 210))
        for j, (c, r, v) in enumerate(runs):
            t0, t1 = c["window"]
            t1 = min(r.t_end, t1 if t1 is not None else r.t_end)
            t = t0 + (t1 - t0) * i / (FRAMES - 1)
            frame, lines = draw_frame(c, r, v, t)
            im = tile(c, frame, lines, t, bool(r.score.get("ok")))
            sheet.paste(im, ((j % cols) * (TILE_W + 2), (j // cols) * (th + 2)))
        frames.append(sheet)
    # One palette for the whole GIF: the colours are few and fixed, and a
    # per-frame palette flickers on the flat floor.
    pal = frames[len(frames) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    out.parent.mkdir(parents=True, exist_ok=True)
    q[0].save(out, save_all=True, append_images=q[1:], duration=FRAME_MS, loop=0, optimize=True)
    print(f"wrote {out.relative_to(REPO) if out.is_relative_to(REPO) else out} "
          f"({out.stat().st_size / 1e6:.2f} MB, {len(frames)} frames)")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-run", action="store_true", help="re-render the last runs, don't re-run fleetsim")
    ap.add_argument("--only", action="append", metavar="CASE",
                    help=f"just these cases (of {', '.join(c['id'] for c in CASES)})")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    cases = [c for c in CASES if not a.only or c["id"] in a.only]
    if not cases:
        ap.error("--only matched no case")
    if not a.no_run:
        for c in cases:
            run_case(c)
    render(cases, a.out.resolve())
    return 0


if __name__ == "__main__":
    sys.exit(main())
