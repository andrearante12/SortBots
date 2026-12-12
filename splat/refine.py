#!/usr/bin/env python3
"""Refine a trained splat on views a diffusion "fixer" has repainted.

    python3 splat/refine.py DATASET_DIR JOB_DIR [--config configs/splat.yaml]

Runs after train.py, in the same env, on the same GPU; the worker does it when
`refine.enabled` is true or the job asks for it (scripts/splat.sh build NAME --refine).
Off by default: it needs a second machine and it is the one step that invents pixels.

A splat is only constrained where a keyframe looked from. Step off the recorded path
and it is streaks and smear, and no filter fixes that: the gaussians are in the wrong
place, not just surplus (splat/clean.py takes out the surplus). NVIDIA's Fixer
(nv-tlabs/Fixer, the commercial successor of Difix3D+) is a one-step diffusion model
trained to repaint exactly those artifacts in a rendered view. Each round here:

  render   `views` poses a step off the path: a keyframe moved sideways / up and turned;
  fix      `fixer_cmd` IN_DIR OUT_DIR repaints them (scripts/fixer.sh: the model runs on
           another machine, it does not fit beside training on an 8 GB card);
  select   keep the `keep_frac` of views Fixer changed LEAST. A view it had to repaint
           wholesale was garbage going in and what came out is invention
           (seh6040_4, 2026-12-06: shelving turned into grey mush);
  train    `iters` more steps on the real keyframes, as before, plus the kept views at
           `weight` and with no depth term: the real frames stay the authority.

What it buys, measured on seh6040_4 (two rounds, 80 then 240 views): fewer streaks and
smoother walls from off-path views; clutter seen from one side stays clutter; the second
round adds little. What it costs: ~0.5 dB on the real keyframes (26.4 -> 25.9), because
part of what it now shows was painted, not seen. The drop model never sees any of it.

Writes JOB_DIR/model.ply and model.splat over the trained ones and merges
{"refine": {...}} into progress.json; the views stay in JOB_DIR/refine/ for a look.
"""
from __future__ import annotations

import argparse
import json
import math
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from dataset import read_ply_vertices  # noqa: E402

CONFIG = HERE.parent / "configs" / "splat.yaml"

DEFAULTS = {
    "enabled": False,
    "fixer_cmd": "scripts/fixer.sh run",   # + IN_DIR OUT_DIR; relative to the repo root
    "fixer_timeout_s": 1800,
    "rounds": 1,             # the second adds little (module docstring)
    "views": 160,            # per round
    "width": 1024,           # Fixer's own resolution; it resizes anything else to this
    "height": 576,
    "keep_frac": 0.7,        # of the views, those Fixer changed least
    "iters": 5000,           # per round
    "view_frac": 0.35,       # of the steps, on a fixed view; the rest on real keyframes
    "weight": 0.5,           # loss weight of a fixed view
    # How far off the path, in the camera's own frame (x right, y DOWN, z forward).
    "shift_x_m": 0.4,        # +- sideways
    "shift_up_m": 0.35,      # up to this much up (and 5 cm down)
    "shift_back_m": 0.3,     # up to this much back (and 10 cm forward)
    "yaw_deg": 25.0,         # +-
    "pitch_down_deg": 20.0,  # 0..this: the head camera is level and never looks at the floor
}

_stop = False


def _on_term(signum, frame):
    global _stop
    _stop = True


class RefineError(RuntimeError):
    pass


# --------------------------------------------------------------------------
# Views (numpy only: tested without a GPU)
# --------------------------------------------------------------------------

def novel_views(frames: list[dict], n: int, cfg: dict, seed: int) -> list[dict]:
    """`n` poses, each a keyframe (spread evenly over the recording) moved and turned."""
    c = {**DEFAULTS, **(cfg or {})}
    W, H = int(c["width"]), int(c["height"])
    rng = np.random.default_rng(seed)
    out = []
    for i in np.linspace(0, len(frames) - 1, n).round().astype(int):
        f = frames[i]
        yaw = math.radians(rng.uniform(-c["yaw_deg"], c["yaw_deg"]))
        pitch = math.radians(rng.uniform(0, c["pitch_down_deg"]))
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        d = np.eye(4)
        # OpenCV camera: yaw about y, then pitch about x. The sign that looks DOWN there
        # is the one that moves the forward axis towards +y.
        d[:3, :3] = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) \
            @ np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
        d[:3, 3] = (rng.uniform(-c["shift_x_m"], c["shift_x_m"]),
                    rng.uniform(-c["shift_up_m"], 0.05),
                    rng.uniform(-c["shift_back_m"], 0.1))
        sx, sy_ = W / f["w"], H / f["h"]
        out.append({
            "c2w": (np.array(f["transform_matrix"], dtype=np.float64) @ d).tolist(),
            "K": [[f["fl_x"] * sx, 0, f["cx"] * sx], [0, f["fl_y"] * sy_, f["cy"] * sy_], [0, 0, 1]],
            "w": W, "h": H, "from": int(i),
        })
    return out


def least_changed(change: np.ndarray, keep_frac: float) -> np.ndarray:
    """Mask of the views to train on: the `keep_frac` Fixer changed least (at least one)."""
    change = np.asarray(change, dtype=np.float64)
    if not len(change):
        return np.zeros(0, bool)
    k = min(len(change), max(1, int(round(len(change) * float(keep_frac)))))
    keep = np.zeros(len(change), bool)
    keep[np.argsort(change, kind="stable")[:k]] = True
    return keep


def run_fixer(cmd: str, in_dir: Path, out_dir: Path, n: int, timeout: float, log=print) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    argv = shlex.split(cmd) + [str(in_dir), str(out_dir)]
    log("$ " + " ".join(argv))
    try:
        r = subprocess.run(argv, cwd=str(HERE.parent), timeout=timeout,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise RefineError(f"fixer: {e}") from e
    for line in r.stdout.strip().splitlines()[-4:]:
        log("  " + line[-200:])
    if r.returncode != 0:
        raise RefineError(f"fixer exited {r.returncode}")
    missing = [k for k in range(n) if not (out_dir / f"{k:04d}.png").is_file()]
    if missing:
        raise RefineError(f"fixer returned {n - len(missing)} of {n} views")


# --------------------------------------------------------------------------
# GPU
# --------------------------------------------------------------------------

def load_params(ply: Path, device):
    import torch
    v = read_ply_vertices(ply)

    def t(names):
        return torch.tensor(np.stack([v[n] for n in names], 1), dtype=torch.float32, device=device)
    return torch.nn.ParameterDict({
        "means": torch.nn.Parameter(t(["x", "y", "z"])),
        "scales": torch.nn.Parameter(t([f"scale_{i}" for i in range(3)])),
        "quats": torch.nn.Parameter(t([f"rot_{i}" for i in range(4)])),
        "opacities": torch.nn.Parameter(t(["opacity"])[:, 0]),
        "sh0": torch.nn.Parameter(t([f"f_dc_{i}" for i in range(3)])[:, None, :]),
    })


def _render(params, viewmat, K, w, h, mode="RGB"):
    import torch
    from gsplat import rasterization
    return rasterization(
        means=params["means"], quats=params["quats"], scales=torch.exp(params["scales"]),
        opacities=torch.sigmoid(params["opacities"]), colors=params["sh0"], sh_degree=0,
        viewmats=viewmat, Ks=K, width=w, height=h, render_mode=mode, packed=False)


def keyframe_psnr(params, kf, every: int = 4) -> float:
    import torch
    import torch.nn.functional as F
    ps = []
    with torch.no_grad():
        for i in range(0, len(kf), every):
            out, _, _ = _render(params, kf.viewmat[i:i + 1], kf.K[i:i + 1], kf.w, kf.h)
            mse = F.mse_loss(out[..., :3].clamp(0, 1), kf.rgb[i].float()[None] / 255).item()
            ps.append(-10 * math.log10(max(mse, 1e-10)))
    return float(np.mean(ps))


def tune(params, kf, views, vm, vK, W: int, H: int, tcfg: dict, c: dict, rng,
         progress=None, log=print, label: str = "refine", view_masks=None) -> None:
    """`c["iters"]` more steps on a trained model: the real keyframes as train.py has them
    (depth term and all), and on `c["view_frac"]` of the steps one of `views` (N,H,W,3 u8 on
    the device, cameras vm / vK) at `c["weight"]`, colour only. The real frames stay the
    authority. view_masks (N,H,W bool): where False a view's pixel teaches nothing.
    Shared by refine() and splat/fill.py."""
    import torch
    import train as T
    from gsplat.strategy import DefaultStrategy
    iters = int(c["iters"])
    scene = kf.scene_scale()
    window = T._gauss_window(device=params["means"].device)
    optimizers = T.make_optimizers(params, scene)
    for g in optimizers["means"].param_groups:
        g["lr"] *= 0.1          # a trained model: the end of train.py's schedule, not its start
    # No opacity reset: it is how a fresh run sheds floaters, and here it would wipe a
    # finished model a few thousand steps before the end.
    strategy = DefaultStrategy(refine_start_iter=100, refine_stop_iter=int(iters * 0.6),
                               reset_every=10 ** 9, verbose=False)
    strategy.check_sanity(params, optimizers)
    state = strategy.initialize_state(scene_scale=scene)
    max_g = int(tcfg["max_gaussians"])
    for step in range(iters):
        if _stop:
            log(f"{label}: stopping at step {step} (SIGTERM)")
            break
        on_view = rng.random() < float(c["view_frac"])
        if on_view:
            i = int(rng.integers(len(views)))
            gt = views[i].float()[None] / 255.0
            out, _, info = _render(params, vm[i:i + 1], vK[i:i + 1], W, H, "RGB+ED")
        else:
            i = int(rng.integers(len(kf)))
            gt = kf.rgb[i].float()[None] / 255.0
            out, _, info = _render(params, kf.viewmat[i:i + 1], kf.K[i:i + 1], kf.w, kf.h, "RGB+ED")
        rgb = out[..., :3].clamp(0, 1)
        if not on_view:
            gt = kf.unmasked(i, gt, rgb)
        elif view_masks is not None:
            gt = torch.where(view_masks[i][None, ..., None], gt, rgb.detach())
        strategy.step_pre_backward(params, optimizers, state, step, info)
        l1 = (rgb - gt).abs().mean()
        s = T.ssim(rgb.permute(0, 3, 1, 2), gt.permute(0, 3, 1, 2), window)
        loss = (1 - tcfg["ssim_lambda"]) * l1 + tcfg["ssim_lambda"] * (1 - s)
        if on_view:
            loss = loss * float(c["weight"])
        else:
            gt_depth = kf.depth[i].float()[None]
            valid = gt_depth > 0
            if tcfg["depth_lambda"] > 0 and valid.any():
                inv = 1.0 / out[..., 3][valid].clamp(min=tcfg["depth_min"])
                loss = loss + tcfg["depth_lambda"] * (inv - 1.0 / gt_depth[valid]).abs().mean()
        loss.backward()
        for opt in optimizers.values():
            opt.step()
            opt.zero_grad(set_to_none=True)
        strategy.step_post_backward(params, optimizers, state, step, info, packed=False)
        if len(params["means"]) >= max_g and strategy.refine_stop_iter > step:
            strategy.refine_stop_iter = step
        if progress and step % 50 == 0:
            progress(step)
        if step % 1000 == 0:
            log(f"{label} step {step}/{iters} gaussians {len(params['means'])}")


def corrected(kf, job_dir: Path, device) -> None:
    """Give `kf` train.py's own corrected cameras, when it trained them (train.pose_opt):
    the model is sharp from those, not from the dataset's."""
    import torch
    pf = job_dir / "keyframe_poses.json"
    if pf.is_file():
        c2w = json.loads(pf.read_text())
        if len(c2w) == len(kf):
            kf.viewmat = torch.linalg.inv(torch.tensor(c2w, dtype=torch.float32, device=device))
            for f, m in zip(kf.meta["frames"], c2w):
                f["transform_matrix"] = m


def refine(dataset_dir: Path, job_dir: Path, tcfg: dict, cfg: dict, log=print) -> dict:
    import torch
    from PIL import Image

    import train as T

    c = {**DEFAULTS, **(cfg or {})}
    W, H = int(c["width"]), int(c["height"])
    dev = torch.device("cuda")
    torch.manual_seed(tcfg["seed"])
    kf = T.Keyframes(dataset_dir, tcfg["downscale"], dev, tcfg["depth_min"], tcfg["depth_max"])
    corrected(kf, job_dir, dev)
    params = load_params(job_dir / "model.ply", dev)
    rng = np.random.default_rng(tcfg["seed"])
    prog_path = job_dir / "progress.json"
    base = json.loads(prog_path.read_text()) if prog_path.is_file() else {}
    summary = {"psnr_before": round(keyframe_psnr(params, kf), 2), "rounds": []}
    log(f"refine: {len(params['means'])} gaussians, psnr on the real keyframes {summary['psnr_before']}")
    rounds, iters = int(c["rounds"]), int(c["iters"])
    t0 = time.monotonic()

    for r in range(rounds):
        rdir = job_dir / "refine" / f"r{r + 1}"
        (rdir / "in").mkdir(parents=True, exist_ok=True)
        views = novel_views(kf.meta["frames"], int(c["views"]), c, seed=tcfg["seed"] + r + 1)
        vm = torch.linalg.inv(torch.tensor([v["c2w"] for v in views], dtype=torch.float32, device=dev))
        vK = torch.tensor([v["K"] for v in views], dtype=torch.float32, device=dev)
        # The views stay on the host until they are chosen: 160 of them as floats is
        # over a gigabyte the card does not have beside the model (first pipeline run,
        # 2026-12-06: out of memory on the comparison below).
        src = np.empty((len(views), H, W, 3), dtype=np.uint8)
        with torch.no_grad():
            for k in range(len(views)):
                img, _, _ = _render(params, vm[k:k + 1], vK[k:k + 1], W, H)
                src[k] = (img[0, ..., :3].clamp(0, 1) * 255).byte().cpu().numpy()
                Image.fromarray(src[k]).save(rdir / "in" / f"{k:04d}.png")
        (rdir / "views.json").write_text(json.dumps(views))
        run_fixer(c["fixer_cmd"], rdir / "in", rdir / "out", len(views), float(c["fixer_timeout_s"]), log)
        fixed = np.stack([np.array(
            Image.open(rdir / "out" / f"{k:04d}.png").convert("RGB").resize((W, H), Image.BILINEAR))
            for k in range(len(views))])
        change = np.array([np.abs(src[k].astype(np.int16) - fixed[k]).mean() / 255.0
                           for k in range(len(views))])
        keep = least_changed(change, c["keep_frac"])
        idx = torch.from_numpy(np.nonzero(keep)[0]).to(dev)
        fixed, vm, vK = torch.from_numpy(fixed[keep]).to(dev), vm[idx], vK[idx]
        del src
        log(f"refine round {r + 1}/{rounds}: {int(keep.sum())} of {len(views)} fixed views kept "
            f"(change {np.median(change):.3f} median, {change[keep].max():.3f} the most kept)")

        def progress(step, r=r):
            T.write_progress(job_dir, {**base, "phase": "refine", "step": r * iters + step + 1,
                                       "iters": rounds * iters,
                                       "gaussians": len(params["means"]),
                                       "elapsed_s": round(time.monotonic() - t0, 1)})
        tune(params, kf, fixed, vm, vK, W, H, tcfg, c, rng, progress=progress, log=log,
             label=f"refine round {r + 1}")
        summary["rounds"].append({"views": len(views), "kept": int(keep.sum()),
                                  "change_median": round(float(np.median(change)), 4)})
        del fixed
        if _stop:
            break

    n = T.export(params, job_dir, final=True)
    summary.update({"gaussians": n, "psnr_after": round(keyframe_psnr(params, kf), 2),
                    "elapsed_s": round(time.monotonic() - t0, 1)})
    T.write_progress(job_dir, {**base, "gaussians": n, "refine": summary})
    log(f"refine done: {n} gaussians, psnr on the real keyframes "
        f"{summary['psnr_before']} -> {summary['psnr_after']}")
    return summary


def main(argv=None) -> int:
    import torch

    import train as T
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", type=Path)
    ap.add_argument("job_dir", type=Path)
    ap.add_argument("--config", type=Path, default=CONFIG)
    args = ap.parse_args(argv)
    full = T.load_config(args.config)
    signal.signal(signal.SIGTERM, _on_term)
    if not torch.cuda.is_available():
        print("no CUDA device visible to torch", file=sys.stderr)
        return 1
    try:
        refine(args.dataset, args.job_dir, dict(full["train"]), dict(full.get("refine") or {}),
               log=lambda m: print(m, flush=True))
    except RefineError as e:
        print(f"refine: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
