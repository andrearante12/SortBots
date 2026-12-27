#!/usr/bin/env python3
"""Fill in what the robot never saw: train a finished splat on views a video model painted.

    python3 splat/fill.py JOB_DIR [--dataset DIR] [--max-clips N] [--plan-only]
    python3 splat/fill.py --map NAME        # the map's newest job (scripts/splat.sh fill NAME)

Run by hand on a job that has finished, in the splat env, on the training GPU. Hours, not
minutes: every clip is about half an hour on the generator's machine. It can be stopped and
run again; clips already generated are kept (JOB_DIR/fill/cNN/frames).

The head camera is level and at one height, and the robot drives where it can. So a table
is seen from the aisle side, at eye level, and from anywhere else (above, behind) the splat
is the smear a level camera's gaussians make when looked at from over them. Clean hides
what was only seen from behind (splat/clean.py sides) and Refine repaints views a step off
the path (splat/refine.py); neither puts anything where no camera looked.

GEN3C (nv-tlabs/GEN3C, on NVIDIA's Cosmos video model) does: given a first frame and, for
every later frame of a camera path, what is already known of the scene from there, it
paints the video. Each clip here:

  plan     a path that starts ON a real keyframe (the first frame is that keyframe's own
           photo), backs off, climbs to `rise_m` over it and swings `orbit_deg` round what
           the keyframe was looking at. Which keyframes: plan(), greedily, until the room's
           objects have been looked at from every side a path can reach or `max_clips`;
  render   the map's CLEANED splat along the path, gaussians seen from behind left out,
           and a mask of where that render is solid. Not the raw depth of two keyframes,
           which is what GEN3C's own tooling warps: every keyframe's depth fused is ghosts
           and two cover a sliver of a view from above (2026-12-07);
  generate `gen_cmd` CLIP_DIR paints the `frames` frames (scripts/gen3c.sh: the model is
           29 GB and runs on another machine);
  train    refine.tune(): more steps on the real keyframes, as before, plus every
           `every`-th generated frame past the first `skip` at `weight`, colour only.
           A painted pixel counts only inside the render's outline and on what the robot
           saw from close by (close_cells); outside those cells the gaussians are put
           back as they were trained.

Measured on seh6040_4 (2026-12-07, two clips round one table): from where a clip looked,
the table went from smear to a flat top with separate chairs round it; from the far side
no clip covered, nothing changed. 26 min a clip on a Jetson Thor. 26.96 -> 26.70 dB on the
real keyframes: part of what it now shows was painted, not seen.

What was painted is a GUESS. It is in the splat only: the drop model, its surfaces and
every click on them are still the measured depth and nothing else. Clean still removes
any gaussian far from a measured cube, so an invented wall does not survive it; the backs
of things that were measured from the front do (clean `fill_margin_m`).

The trained model is kept beside the filled one (model.prefill.ply / .splat, written
once): a second run starts from it again, and copying both back undoes the fill.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import clean as C  # noqa: E402

CONFIG = HERE.parent / "configs" / "splat.yaml"
VIEWS_NAME = "views.json"     # JOB_DIR/fill/views.json: the cameras that were trained on

DEFAULTS = {
    "gen_cmd": "scripts/gen3c.sh run",   # + CLIP_DIR; relative to the repo root
    "gen_timeout_s": 3600,
    "max_clips": 12,
    # The clip. 121 frames at 1280x704 is what the model was trained at; it takes no other.
    "frames": 121,
    "width": 1280,
    "height": 704,
    # The path, from the start keyframe (metres, degrees).
    "rise_m": 2.6,           # up
    "back_m": 2.5,           # back along the keyframe's own heading
    "orbit_deg": 35.0,       # round the target, either way
    "ahead_m": 3.5,          # the target: this far in front of the keyframe, on the floor
    "target_up_m": 0.6,      # ...and this far over it: table height
    "alpha": 0.85,           # the render is "known" where it is this solid
    # Which keyframes (plan()).
    "cover_radius_m": 2.5,   # a clip covers the objects this close to its target
    "cover_cell_m": 0.25,
    "min_gain": 0.15,        # stop when a clip would add less than this share of the first one's cover
    "level_max": 0.4,        # a keyframe looking more steeply up or down than this (|z| of its axis) starts no path
    # Training (refine.tune).
    "skip": 24,              # frames from the start left out: the keyframes are better there
    "every": 4,              # of the rest
    "train_scale": 0.5,      # of the clip's size: the keyframes are 424 wide
    "iters_per_clip": 2500,
    "view_frac": 0.35,
    "weight": 0.5,
    # A painted pixel counts only inside the splat's own outline in that view, grown this
    # far (px of the clip): outside it the model had nothing to go on, and trained in, what
    # it made up past the walls doubled the spiky rim round the room (2026-12-09).
    "outline_grow_px": 24,
    # ...and only on what the robot saw from close by: floor cells (close_cell_m) that
    # close_views keyframes measured within close_m. The clutter along the far walls was
    # seen from across the room, is spikes in the splat, and a video model handed spikes
    # paints them solid: with the outline alone the rim still came out worse than before
    # the fill (2026-12-09). Past this the fill leaves the splat as it was trained.
    "close_m": 2.0,          # 3.0 took in 95% of seh6040_4's gaussians, the rim with them
    "close_cell_m": 0.25,
    "close_views": 5,
}


class FillError(RuntimeError):
    pass


# --------------------------------------------------------------------------
# Paths and which of them (numpy only: tested without a GPU)
# --------------------------------------------------------------------------

def _heading(c2w: np.ndarray) -> np.ndarray:
    """The camera's forward axis flattened onto the floor, unit length."""
    f = np.array(c2w[:3, 2], dtype=np.float64)
    f[2] = 0.0
    return f / max(np.linalg.norm(f), 1e-9)


def target_of(c2w: np.ndarray, floor_z: float, c: dict) -> np.ndarray:
    t = c2w[:3, 3] + float(c["ahead_m"]) * _heading(c2w)
    t[2] = floor_z + float(c["target_up_m"])
    return t


def path(c2w: np.ndarray, floor_z: float, cfg: dict | None = None, orbit_deg: float | None = None) -> np.ndarray:
    """(frames, 4, 4) OpenCV c2w. Frame 0 IS `c2w`; the rest ease back, up and round the
    target, turning to look at it within the first 40% so the model is never asked to
    paint a view with nothing known in it."""
    c = {**DEFAULTS, **(cfg or {})}
    c2w = np.asarray(c2w, dtype=np.float64)
    n = int(c["frames"])
    orbit = math.radians(float(c["orbit_deg"]) if orbit_deg is None else orbit_deg)
    fh, tgt = _heading(c2w), target_of(c2w, floor_z, c)
    out = np.empty((n, 4, 4))
    for i in range(n):
        t = i / (n - 1)
        s = t * t * (3 - 2 * t)
        p = c2w[:3, 3] - s * float(c["back_m"]) * fh + np.array([0, 0, s * float(c["rise_m"])])
        r, ct, st = p - tgt, math.cos(orbit * s), math.sin(orbit * s)
        p = tgt + np.array([ct * r[0] - st * r[1], st * r[0] + ct * r[1], r[2]])
        k = min(1.0, 2.5 * t)
        k = k * k * (3 - 2 * k)
        z = (1 - k) * c2w[:3, 2] + k * (tgt - p) / np.linalg.norm(tgt - p)
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, p
        out[i] = m
    out[0] = c2w
    return out


def intrinsics(f: dict, W: int, H: int) -> np.ndarray:
    """The keyframe's camera at the clip's size: scaled to W wide, cropped top and bottom
    to H (a D435 colour frame is 16:9, the clip a little wider)."""
    s = W / f["w"]
    return np.array([[f["fl_x"] * s, 0, f["cx"] * s],
                     [0, f["fl_y"] * s, f["cy"] * s - (f["h"] * s - H) / 2],
                     [0, 0, 1]])


def plan(c2w: np.ndarray, objects_xy: np.ndarray, floor_z: float, cfg: dict | None = None) -> list[dict]:
    """Which keyframes to start a clip from, and which way each swings: [{start, orbit_deg}].

    What a clip is for is to look at things from where no keyframe did, so cover is counted
    per floor cell that holds something AND per quarter of the compass it is looked at
    from: a table seen from the north-east is not yet seen from the south-west. Greedy:
    the clip that adds most, until one adds under `min_gain` of what the first did."""
    c = {**DEFAULTS, **(cfg or {})}
    c2w = np.asarray(c2w, dtype=np.float64)
    cell, rad = float(c["cover_cell_m"]), float(c["cover_radius_m"])
    if not len(objects_xy) or not len(c2w):
        return []
    cells = np.unique(np.floor(np.asarray(objects_xy, dtype=np.float64) / cell).astype(np.int64), axis=0)
    centres = (cells + 0.5) * cell
    cands, covers = [], []
    for i in range(len(c2w)):
        if abs(c2w[i, 2, 2]) > float(c["level_max"]):
            continue
        tgt = target_of(c2w[i], floor_z, c)[:2]
        near = np.nonzero(np.linalg.norm(centres - tgt, axis=1) <= rad)[0]
        if not len(near):
            continue
        for sign in (1.0, -1.0):
            orbit = sign * float(c["orbit_deg"])
            # where the path ends: the one frame of it furthest from the keyframe's own view
            r = c2w[i, :3, 3] - float(c["back_m"]) * _heading(c2w[i])
            r = r[:2] - tgt
            th = math.radians(orbit)
            end = tgt + np.array([math.cos(th) * r[0] - math.sin(th) * r[1],
                                  math.sin(th) * r[0] + math.cos(th) * r[1]])
            d = end - centres[near]
            quarter = (np.floor((np.arctan2(d[:, 1], d[:, 0]) + math.pi) / (math.pi / 2)).astype(np.int64)) % 4
            cands.append({"start": int(i), "orbit_deg": orbit})
            covers.append(near * 4 + quarter)
    picked, seen, first = [], np.zeros(len(cells) * 4, bool), None
    used = set()
    while len(picked) < int(c["max_clips"]) and cands:
        gains = [0 if cands[k]["start"] in used else int((~seen[covers[k]]).sum()) for k in range(len(cands))]
        k = int(np.argmax(gains))
        if gains[k] == 0 or (first is not None and gains[k] < float(c["min_gain"]) * first):
            break
        first = first or gains[k]
        seen[covers[k]] = True
        used.add(cands[k]["start"])
        picked.append({**cands[k], "gain": gains[k]})
    return picked


def object_cells(centres: np.ndarray, floor_z: float, lo: float = 0.25, hi: float = 1.8) -> np.ndarray:
    """xy of the drop model's cubes that are things standing on the floor, not the floor."""
    z = centres[:, 2] - floor_z
    return centres[(z > lo) & (z < hi), :2]


def find_dataset(job_dir: Path, n_frames: int | None) -> Path | None:
    """The keyframes this job was trained on: its own dataset/, else another job's of the
    map with as many frames. The worker deletes a job's dataset when it finishes
    (worker.keep_dataset), which is why the usual way in is a job that asks for the fill
    (scripts/splat.sh build NAME --fill) and not this file by hand."""
    def frames(d: Path) -> int | None:
        try:
            return len(json.loads((d / "transforms.json").read_text())["frames"])
        except (OSError, ValueError, KeyError):
            return None
    for d in [job_dir / "dataset"] + sorted(job_dir.parent.glob("*/dataset"), reverse=True):
        n = frames(d)
        if n and (n_frames is None or n == n_frames):
            return d
    return None


# --------------------------------------------------------------------------
# GPU
# --------------------------------------------------------------------------

def render_clip(splat: np.ndarray, views: np.ndarray, K: np.ndarray, c: dict, out: Path, seed_rgb) -> None:
    """out/cond/NNN.png + out/mask/NNN.png: the cleaned splat along the path, and where it
    is solid. Frame 0 is the keyframe's own photo, all known."""
    import torch
    from gsplat import rasterization
    from PIL import Image
    dev = torch.device("cuda")
    W, H = int(c["width"]), int(c["height"])

    def t(a):
        return torch.tensor(np.ascontiguousarray(a), dtype=torch.float32, device=dev)
    means, scales, quats = t(splat["pos"]), t(splat["scale"]), t(C._quat(splat))
    rgb, alpha, side = t(splat["rgba"][:, :3] / 255.0), t(splat["rgba"][:, 3] / 255.0), t(C.side_vectors(splat))
    ln = side.norm(dim=1)
    lo = torch.where(ln > 0.75, -0.30, -0.60)       # the viewer's own rule (operator_splat.js)
    (out / "cond").mkdir(parents=True, exist_ok=True)
    (out / "mask").mkdir(exist_ok=True)
    with torch.no_grad():
        for i, m in enumerate(views):
            to = torch.nn.functional.normalize(t(m[:3, 3])[None] - means, dim=1)
            k = (((side * to).sum(1) / ln.clamp(min=1e-6) - lo) / 0.25).clamp(0, 1)
            a = torch.where(ln > 0, alpha * k * k * (3 - 2 * k), alpha)
            img, acc, _ = rasterization(means=means, quats=quats, scales=scales, opacities=a, colors=rgb,
                                        viewmats=torch.linalg.inv(t(m))[None], Ks=t(K)[None],
                                        width=W, height=H, packed=False)
            im = (img[0].clamp(0, 1) * 255).round().byte().cpu().numpy()
            mk = (acc[0, ..., 0] > float(c["alpha"])).cpu().numpy()
            if i == 0:
                im, mk = seed_rgb, np.ones((H, W), bool)
            Image.fromarray(im).save(out / "cond" / f"{i:03d}.png")
            Image.fromarray(mk.astype(np.uint8) * 255).save(out / "mask" / f"{i:03d}.png")
    del means, scales, quats, rgb, alpha, side
    torch.cuda.empty_cache()


def inside(solid: np.ndarray, grow_px: int) -> np.ndarray:
    """Where a painted frame may teach: the render's solid part, grown, with its holes
    filled. A gap between things (the back of a chair, a table top) is inside; what
    reaches the frame's edge through empty space is not."""
    from scipy import ndimage
    m = np.asarray(solid, bool)
    if grow_px > 0:
        m = ndimage.binary_dilation(m, iterations=int(grow_px))
    return ndimage.binary_fill_holes(m)


def _cell_keys(xy: np.ndarray, cell: float) -> np.ndarray:
    ij = np.floor(np.asarray(xy, np.float64) / cell).astype(np.int64) + (1 << 20)
    return (ij[:, 0] << 21) | ij[:, 1]


def close_cells(frames_xy, cell: float, min_views: int) -> np.ndarray:
    """The floor cells that at least min_views of the frames have a point in, and the gaps
    they enclose (sorted keys).
    frames_xy: per keyframe, the xy of what it measured from close by."""
    per = [np.unique(_cell_keys(xy, cell)) for xy in frames_xy if len(xy)]
    if not per:
        return np.zeros(0, np.int64)
    k, n = np.unique(np.concatenate(per), return_counts=True)
    k = k[n >= int(min_views)]
    if not len(k):
        return k
    # The floor in the middle of the room is seen from close by least of all (the camera
    # looks ahead, not down): a gap enclosed by close cells is close too.
    from scipy import ndimage
    ij = np.column_stack([k >> 21, k & ((1 << 21) - 1)])
    lo = ij.min(0) - 1
    g = np.zeros(ij.max(0) - lo + 2, bool)
    g[tuple((ij - lo).T)] = True
    g = ndimage.binary_fill_holes(ndimage.binary_closing(g))
    ij = np.argwhere(g) + lo
    return np.sort((ij[:, 0] << 21) | ij[:, 1])


def in_cells(xy: np.ndarray, cells: np.ndarray, cell: float) -> np.ndarray:
    return np.isin(_cell_keys(xy, cell), cells)


def _world_xy(depth, K, c2w, dec: int = 1):
    """xy (world) of a depth image's pixels (torch, on its device), every dec-th."""
    import torch
    d = depth[::dec, ::dec].float()
    v, u = torch.meshgrid(torch.arange(0, depth.shape[0], dec, device=d.device),
                          torch.arange(0, depth.shape[1], dec, device=d.device), indexing="ij")
    cam = torch.stack([(u + 0.5 - K[0, 2]) / K[0, 0] * d, (v + 0.5 - K[1, 2]) / K[1, 1] * d, d], -1)
    return (cam @ c2w[:3, :3].T + c2w[:3, 3])[..., :2], d


def seed_image(ds: Path, f: dict, W: int, H: int) -> np.ndarray:
    from PIL import Image
    img = Image.open(ds / f["file_path"]).convert("RGB")
    img = img.resize((W, round(f["h"] * W / f["w"])), Image.LANCZOS)
    top = (img.height - H) // 2
    return np.ascontiguousarray(np.asarray(img)[top:top + H])


def run_gen(cmd: str, clip: Path, n: int, timeout: float, log=print) -> None:
    argv = shlex.split(cmd) + [str(clip)]
    log("$ " + " ".join(argv))
    try:
        r = subprocess.run(argv, cwd=str(HERE.parent), timeout=timeout,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise FillError(f"generator: {e}") from e
    for line in r.stdout.strip().splitlines()[-4:]:
        log("  " + line[-200:])
    if r.returncode != 0:
        raise FillError(f"generator exited {r.returncode}")
    if not have_frames(clip, n):
        raise FillError(f"generator returned fewer than {n} frames")


def have_frames(clip: Path, n: int) -> bool:
    return all((clip / "frames" / f"{i:03d}.png").is_file() for i in range(n))


_stop = False


def _on_term(signum, frame):
    global _stop
    _stop = True


def fill(dataset_dir: Path, job_dir: Path, tcfg: dict, cfg: dict, clean_cfg: dict | None = None,
         plan_only: bool = False, log=print) -> dict:
    c = {**DEFAULTS, **(cfg or {})}
    W, H, n = int(c["width"]), int(c["height"]), int(c["frames"])
    meta = json.loads((dataset_dir / "transforms.json").read_text())
    frames = meta["frames"]
    cams = C.read_cameras(job_dir, fill=False)
    if cams is None or len(cams) != len(frames):
        cams = np.array([f["transform_matrix"] for f in frames], dtype=np.float64)
    centres, drop = C.read_drop(job_dir)
    floor_z = float(drop["floor_z"])
    fdir = job_dir / "fill"
    fdir.mkdir(exist_ok=True)

    # The plan is made once and kept: a second run must find the clips it already paid for.
    pf = fdir / "plan.json"
    if pf.is_file():
        picked = json.loads(pf.read_text())
    else:
        picked = plan(cams, object_cells(centres, floor_z), floor_z, c)
        pf.write_text(json.dumps(picked))
    picked = picked[:int(c["max_clips"])]
    log(f"fill: {len(picked)} clips planned from keyframes {[p['start'] for p in picked]}")
    if plan_only or not picked:
        return {"clips": len(picked), "planned": picked}

    t0 = time.monotonic()
    splat = None
    clips = []
    for k, p in enumerate(picked):
        if _stop:
            break
        clip = fdir / f"c{k:02d}"
        f = frames[p["start"]]
        views, K = path(cams[p["start"]], floor_z, c, p["orbit_deg"]), intrinsics(f, W, H)
        if not have_frames(clip, n):
            if splat is None:
                src = job_dir / C.OUT_NAME
                if not src.is_file():
                    raise FillError(f"no {C.OUT_NAME} in {job_dir} (scripts/splat.sh clean)")
                splat = C.read_splat(src)
            render_clip(splat, views, K, c, clip, seed_image(dataset_dir, f, W, H))
            (clip / "views.json").write_text(json.dumps(
                {"c2w": views.tolist(), "K": K.tolist(), "w": W, "h": H, **p}))
            log(f"fill: clip {k + 1}/{len(picked)} from keyframe {p['start']}, generating")
            try:
                run_gen(c["gen_cmd"], clip, n, float(c["gen_timeout_s"]), log)
            except FillError as e:
                # One clip lost (the host rebooted, the tunnel dropped) is not the night lost.
                log(f"fill: clip {k + 1} failed ({e}); going on without it")
                continue
        clips.append((clip, views, K))
    if not clips:
        raise FillError("no clip was generated")
    del splat

    import torch
    from PIL import Image

    import refine as R
    import train as T
    dev = torch.device("cuda")
    torch.manual_seed(tcfg["seed"])
    kf = T.Keyframes(dataset_dir, tcfg["downscale"], dev, tcfg["depth_min"], tcfg["depth_max"])
    R.corrected(kf, job_dir, dev)
    # Always from the model as it was trained: a second fill is not a fill of a fill.
    for name in ("model.ply", "model.splat"):
        keep = job_dir / name.replace("model.", "model.prefill.")
        if not keep.is_file():
            shutil.copy2(job_dir / name, keep)
    params = R.load_params(job_dir / "model.prefill.ply", dev)
    s = float(c["train_scale"])
    w, h = int(W * s), int(H * s)
    imgs, c2ws, Ks, masks = [], [], [], []
    grow = max(1, round(int(c["outline_grow_px"]) * float(c["train_scale"])))
    for clip, views, K in clips:
        Kc = K.copy()
        Kc[:2] *= s
        for i in range(int(c["skip"]), n, int(c["every"])):
            imgs.append(np.asarray(Image.open(clip / "frames" / f"{i:03d}.png").convert("RGB")
                                   .resize((w, h), Image.LANCZOS)))
            masks.append(np.asarray(Image.open(clip / "mask" / f"{i:03d}.png").convert("L")
                                    .resize((w, h), Image.NEAREST)) > 127)
            c2ws.append(views[i])
            Ks.append(Kc)
    painted = torch.from_numpy(np.stack(imgs)).to(dev)
    vm = torch.linalg.inv(torch.tensor(np.array(c2ws), dtype=torch.float32, device=dev))
    vK = torch.tensor(np.array(Ks), dtype=torch.float32, device=dev)
    prog_path = job_dir / "progress.json"
    base = json.loads(prog_path.read_text()) if prog_path.is_file() else {}
    # Where a painted view may teach (DEFAULTS: outline_grow_px, close_m).
    cell = float(c["close_cell_m"])
    with torch.no_grad():
        near = []
        for i in range(len(kf)):
            xy, d = _world_xy(kf.depth[i], kf.K[i], torch.linalg.inv(kf.viewmat[i]), 4)
            near.append(xy[(d > 0) & (d <= float(c["close_m"]))].cpu().numpy())
        close = close_cells(near, cell, int(c["close_views"]))
        for i in range(len(masks)):
            out, _, _ = R._render(params, vm[i:i + 1], vK[i:i + 1], w, h, "RGB+ED")
            xy, _ = _world_xy(out[0, ..., 3], vK[i], torch.linalg.inv(vm[i]))
            seen = in_cells(xy.reshape(-1, 2).cpu().numpy(), close, cell).reshape(h, w)
            masks[i] = inside(masks[i] & seen, grow)
    masks = torch.from_numpy(np.stack(masks)).to(dev)
    log(f"fill: {len(close)} floor cells seen from close by; "
        f"{100 * masks.float().mean().item():.0f}% of the painted pixels count")
    summary = {"clips": len(clips), "views": len(painted), "psnr_before": round(R.keyframe_psnr(params, kf), 2)}
    tc = {**c, "iters": int(c["iters_per_clip"]) * len(clips)}
    log(f"fill: training {len(painted)} painted views from {len(clips)} clips into "
        f"{len(params['means'])} gaussians, {tc['iters']} steps; psnr on the real keyframes {summary['psnr_before']}")

    def progress(step):
        T.write_progress(job_dir, {**base, "phase": "fill", "step": step + 1, "iters": tc["iters"],
                                   "gaussians": len(params["means"]),
                                   "elapsed_s": round(time.monotonic() - t0, 1)})
    R.tune(params, kf, painted, vm, vK, w, h, tcfg, tc, np.random.default_rng(tcfg["seed"]),
           progress=progress, log=log, label="fill", view_masks=masks)
    # Outside the cells seen from close by, the model as it was trained: 30,000 more steps
    # sharpen the far clutter's spikes whatever the painted views are masked to, and that
    # rim came out worse than before the fill in every run that kept it (2026-12-09).
    pre = R.load_params(job_dir / "model.prefill.ply", dev)
    with torch.no_grad():
        new_in = torch.from_numpy(in_cells(params["means"][:, :2].cpu().numpy(), close, cell)).to(dev)
        old_out = torch.from_numpy(~in_cells(pre["means"][:, :2].cpu().numpy(), close, cell)).to(dev)
        params = {k: torch.cat([params[k].detach()[new_in], pre[k].detach()[old_out]]) for k in params}
    log(f"fill: {int(new_in.sum())} gaussians from the fill, {int(old_out.sum())} far ones as they were trained")
    del pre
    # The cameras first: Clean gives every gaussian the side it was seen from, and what a
    # painted view showed was seen from there.
    (fdir / VIEWS_NAME).write_text(json.dumps({"c2w": np.array(c2ws).tolist()}))
    g = T.export(params, job_dir, final=True)
    summary.update({"gaussians": g, "psnr_after": round(R.keyframe_psnr(params, kf), 2),
                    "elapsed_s": round(time.monotonic() - t0, 1)})
    T.write_progress(job_dir, {**base, "gaussians": g, "fill": summary})
    log(f"fill done: {g} gaussians, psnr on the real keyframes {summary['psnr_before']} -> {summary['psnr_after']}")
    del params, painted, kf
    torch.cuda.empty_cache()
    try:
        C.build(job_dir, clean_cfg, log=log)
    except C.CleanError as e:
        log(f"fill: clean failed ({e}); {C.OUT_NAME} is still the one from before the fill")
    return summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("job_dir", type=Path, nargs="?")
    ap.add_argument("--map", help="fill this map's newest job instead of naming a JOB_DIR")
    ap.add_argument("--dataset", type=Path, help="the job's keyframes (default: found beside it)")
    ap.add_argument("--config", type=Path, default=CONFIG)
    ap.add_argument("--max-clips", type=int)
    ap.add_argument("--plan-only", action="store_true", help="say which keyframes, generate nothing")
    args = ap.parse_args(argv)
    if (args.job_dir is None) == (args.map is None):
        ap.error("give a JOB_DIR or --map NAME")
    full = C.load_yaml(args.config) if args.config.is_file() else {}
    cfg = dict(full.get("fill") or {})
    if args.max_clips:
        cfg["max_clips"] = args.max_clips
    signal.signal(signal.SIGTERM, _on_term)
    try:
        job_dir = args.job_dir
        if args.map:
            root = os.environ.get("SORTBOTS_SPLAT_DIR") or (full.get("worker") or {}).get(
                "dir", "~/.cache/sortbots/splats")
            job_dir = C.latest_job_dir(Path(os.path.expanduser(root)), args.map)
            print(f"fill: {job_dir}", flush=True)
        cams = C.read_cameras(job_dir, fill=False)
        ds = args.dataset or find_dataset(job_dir, len(cams) if cams is not None else None)
        if ds is None:
            raise FillError(f"no dataset for {job_dir} (give --dataset)")
        import train as T
        fill(ds, job_dir, dict(T.load_config(args.config)["train"]), cfg, dict(full.get("clean") or {}),
             plan_only=args.plan_only, log=lambda m: print(m, flush=True))
    except (FillError, C.CleanError) as e:
        print(f"fill: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
