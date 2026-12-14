#!/usr/bin/env python3
"""Mask what moves out of a keyframe set: people, carts, chairs.

A splat is trained as if the room stood still. A chair that was pushed in between two
passes is painted in both places, or as haze between them, and a map recorded before and
after the furniture moved cannot be trained at all. The robot's own masking
(nodes/dynamic_segment.py, docs/mapping-movers.md) only strips depth from what RTAB-Map
maps, only what moves while it watches, and never the colour image the trainer reads.

This is the offline half, on the workstation, between the keyframe set and everything that
reads it:

    <dataset>/masks/<stem>.png   mono8 at the image's size, 255 = not the room
    <dataset>/masks.json         how many keyframes, which classes

  * splat/train.py and refine.py take no colour and no depth loss on a masked pixel
    (train.Keyframes.keep), so nothing is asked to explain the chair. What was only ever
    seen masked gets no gradient and goes at the next opacity reset.
  * splat/dropmodel.py drops the masked depth, so the chair is not in the cubes either,
    and splat/clean.py, which keeps a gaussian only near a cube, takes out what is left.

The same detector and SAM as the robot's node, with its models and vocabulary
(configs/dynamic_segment.yaml, scripts/dynamic_seg_models.sh export + sam), through
onnxruntime. Here every listed class is masked on sight: there is no motion cue between
keyframes a metre apart, and "it may move before the next visit" is the whole point. So
the list (configs/splat.yaml `mask.classes`) holds furniture the robot's `if_moving` rule
keeps, and leaves out boxes and pallets, which are the stock on the shelves.

The detector alone is not enough. It misses a chair in some keyframes (far off, half out
of frame, another colour), and each of those paints it back: the first masked build of
seh6040_4 (2026-12-07; 361 of 419 keyframes masked, 817 chair masks) still had nearly
every chair. So the masks are made to agree in 3D (vote): every keyframe's depth goes
into 5 cm cubes, a cube that was masked in a fair share of the keyframes that saw it is
a mover, and every pixel whose depth lands in one is masked in every keyframe, found
there or not. The floor under a chair and the desk beside it are seen unmasked far more
often than masked, so they are not voted out with it.

Not seen: the floor under a chair no other keyframe looked at stays a hole (Clean's floor
fill covers it).

    python3 splat/movers.py DATASET_DIR
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
sys.path.insert(0, str(REPO_ROOT / "nodes"))
import seg_tracks  # noqa: E402

MASK_DIR = "masks"
INFO_NAME = "masks.json"

DEFAULTS = {
    "classes": ["person", "forklift", "pallet jack", "robot", "cart", "trolley", "chair"],
    "score_min": 0.3,       # a little over the robot's 0.25: a false mask here deletes real room
    "max_per_frame": 12,    # the best-scored; a lecture hall has forty chairs in one view
    # Grown by this many pixels of the full image: SAM's edge sits inside the object's
    # blurred outline, and that rim alone is enough to train a ghost of the chair.
    "grow_px": 6,
    "segment_config": "configs/dynamic_segment.yaml",
    # The 3D vote (vote()). A cube is a mover when at least vote_min_views keyframes
    # masked it and those are vote_frac of all that saw it.
    "vote": True,
    "vote_voxel_m": 0.05,
    "vote_frac": 0.25,      # a chair found in a quarter of its views is a chair in all of them
    "vote_min_views": 3,
    "vote_depth_max": 5.0,  # m: as the drop model's; D435 depth past this smears across cubes
    "vote_decimate": 2,
    "vote_close_px": 3,     # of the decimated image
}


class MoversError(RuntimeError):
    """The models or their runtime are not there; the build goes on unmasked."""


def mask_path(ds_dir: Path, frame: dict) -> Path:
    return Path(ds_dir) / MASK_DIR / (Path(frame["file_path"]).stem + ".png")


def load(ds_dir: Path, frame: dict, size: tuple[int, int] | None = None) -> np.ndarray | None:
    """Frame's mask as bool HxW (True = masked), at `size` (w, h) when given. None: no mask."""
    p = mask_path(ds_dir, frame)
    if not p.is_file():
        return None
    from PIL import Image
    m = Image.open(p).convert("L")
    if size is not None and m.size != tuple(size):
        m = m.resize(tuple(size), Image.NEAREST)
    return np.asarray(m) > 127


def grow(mask: np.ndarray, px: int) -> np.ndarray:
    if px <= 0 or not mask.any():
        return mask
    from scipy import ndimage
    return ndimage.binary_dilation(mask, iterations=int(px))


def frame_objects(rgb: np.ndarray, det, seg, cfg: dict | None = None) -> list:
    """One keyframe -> [(class, bool mask HxW)] of every listed object found, not grown."""
    c = {**DEFAULTS, **(cfg or {})}
    classes = set(c["classes"])
    dets = sorted((d for d in det.detect(rgb)
                   if d["cls"] in classes and d.get("score", 1.0) >= c["score_min"]),
                  key=lambda d: -d.get("score", 1.0))[: int(c["max_per_frame"])]
    if not dets:
        return []
    seg.set_image(rgb)
    out = []
    for d in dets:
        box = list(d["bbox"])
        m, _ = seg.segment(seg_tracks.Prompt(box, "always", d["cls"], d.get("score", 1.0)))
        # The node's own rule: a box on a chair at a desk can come back as the desk.
        if seg_tracks.accept_mask(m, box):
            out.append((d["cls"], m))
    return out


def frame_mask(rgb: np.ndarray, det, seg, cfg: dict | None = None):
    """One keyframe -> (bool mask HxW or None, [class of each object masked])."""
    c = {**DEFAULTS, **(cfg or {})}
    objs = frame_objects(rgb, det, seg, c)
    if not objs:
        return None, []
    mask = np.zeros(rgb.shape[:2], bool)
    for _, m in objs:
        mask |= m
    return grow(mask, int(c["grow_px"])), [cls for cls, _ in objs]


def _cubes(depth_m: np.ndarray, f: dict, voxel: float, dec: int, depth_max: float):
    """One keyframe's depth -> (packed cube key per valid pixel, v, u) on the decimated grid."""
    z = depth_m[::dec, ::dec].astype(np.float64)
    v, u = np.nonzero((z > 0.3) & (z <= depth_max))
    zz = z[v, u]
    dh, dw = depth_m.shape
    sx, sy = dw / f["w"], dh / f["h"]              # depth may be stored at another size
    cam = np.column_stack([(u * dec - f["cx"] * sx) / (f["fl_x"] * sx) * zz,
                           (v * dec - f["cy"] * sy) / (f["fl_y"] * sy) * zz, zz])
    T = np.asarray(f["transform_matrix"], np.float64)
    ijk = np.floor((cam @ T[:3, :3].T + T[:3, 3]) / voxel).astype(np.int64) + (1 << 20)
    return (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2], v, u


def vote(ds_dir: Path, cfg: dict | None = None, log=print, should_stop=None) -> dict | None:
    """Make the masks under ds_dir agree in 3D (the module docstring). Rewrites them.
    -> {voxels, frames_added, masked}, or None for a keyframe set with no depth or no mask,
    which is left as it is."""
    from PIL import Image

    c = {**DEFAULTS, **(cfg or {})}
    ds_dir = Path(ds_dir)
    meta = json.loads((ds_dir / "transforms.json").read_text())
    scale = float(meta.get("depth_unit_scale_factor", 0.001))
    frames = [f for f in meta.get("frames", []) if f.get("depth_file_path")]
    voxel, dec = float(c["vote_voxel_m"]), max(1, int(c["vote_decimate"]))

    def depth_of(f):
        return np.asarray(Image.open(ds_dir / f["depth_file_path"]), dtype=np.float32) * scale

    seen, hit = [], []
    for f in frames:
        if should_stop and should_stop():
            raise InterruptedError("cancelled")
        d = depth_of(f)
        keys, v, u = _cubes(d, f, voxel, dec, float(c["vote_depth_max"]))
        seen.append(np.unique(keys))
        m = load(ds_dir, f, (d.shape[1], d.shape[0]))
        if m is not None:
            hit.append(np.unique(keys[m[::dec, ::dec][v, u]]))
    if not hit:
        return None
    sk, sn = np.unique(np.concatenate(seen), return_counts=True)
    hk, hn = np.unique(np.concatenate(hit), return_counts=True)
    views = sn[np.searchsorted(sk, hk)]
    movers = hk[(hn >= int(c["vote_min_views"])) & (hn >= float(c["vote_frac"]) * views)]
    added = masked = 0
    for f in frames:
        if should_stop and should_stop():
            raise InterruptedError("cancelled")
        d = depth_of(f)
        keys, v, u = _cubes(d, f, voxel, dec, float(c["vote_depth_max"]))
        low = np.zeros(d[::dec, ::dec].shape, bool)
        low[v, u] = np.isin(keys, movers)
        if low.any() and int(c["vote_close_px"]) > 0:
            # A cube on a surface seen edge-on gets a pixel in few keyframes and misses the
            # vote, while its neighbours pass: the holes that leaves inside an object close.
            from scipy import ndimage
            n = int(c["vote_close_px"])
            low = ndimage.binary_closing(np.pad(low, n), iterations=n)[n:-n, n:-n]
        p = mask_path(ds_dir, f)
        had = p.is_file()
        masked += had or bool(low.any())
        if not low.any():
            continue
        w, h = Image.open(ds_dir / f["file_path"]).size
        full = grow(np.asarray(Image.fromarray(low).resize((w, h), Image.NEAREST)), int(c["grow_px"]))
        if had:
            # Added to what the detector found here, never instead of it: a pose a few cm
            # off puts part of a chair in the next cube over, and that part must stay masked.
            full = full | load(ds_dir, f, (w, h))
        Image.fromarray(full.astype(np.uint8) * 255).save(p)
        added += not had
    log(f"  vote: {len(movers)} cubes of {voxel * 100:.0f} cm are movers; "
        f"{added} keyframes masked that the detector missed")
    return {"voxels": int(len(movers)), "frames_added": int(added), "masked": int(masked)}


def open_models(cfg: dict | None = None):
    """(detector, segmenter) of nodes/dynamic_segment.py on onnxruntime."""
    c = {**DEFAULTS, **(cfg or {})}
    try:
        import dynamic_segment as ds
        import cv2  # noqa: F401  (dynamic_segment resizes with it, at the first frame)
        import onnxruntime  # noqa: F401
    except ImportError as e:
        raise MoversError(f"{e.name} is not installed in this env (scripts/install_splat.sh)") from e
    path = Path(c["segment_config"])
    scfg = ds.load_config(path if path.is_absolute() else REPO_ROOT / path, "sim")
    d, s = scfg["detector"], scfg["segmenter"]
    for f in (d["model"], s["encoder"], s["decoder"]):
        p = Path(f) if Path(f).is_absolute() else REPO_ROOT / f
        if not p.is_file():
            raise MoversError(f"{f} is missing (scripts/dynamic_seg_models.sh export, then sam)")
    missing = set(c["classes"]) - set(d["classes"])
    if missing:
        raise MoversError(f"classes {sorted(missing)} are not in the detector's vocabulary {d['classes']}")
    det = ds.Detector(ds.open_session(d["model"], "ort"), d["classes"], d["size"],
                      float(c["score_min"]), scfg.get("nms_iou", 0.5))
    seg = ds.Segmenter(ds.open_session(s["encoder"], "ort"), ds.open_session(s["decoder"], "ort"),
                       s.get("size", 1024), s.get("encoder_size"), s.get("normalize", True))
    return det, seg


def build(ds_dir: Path, cfg: dict | None = None, log=print, should_stop=None, models=None) -> dict:
    """Write a mask beside every keyframe that shows a listed class. Returns masks.json's
    content. models: (detector, segmenter), for the tests."""
    from PIL import Image

    c = {**DEFAULTS, **(cfg or {})}
    ds_dir = Path(ds_dir)
    frames = json.loads((ds_dir / "transforms.json").read_text()).get("frames", [])
    det, seg = models or open_models(c)
    out = ds_dir / MASK_DIR
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir()
    counts: dict[str, int] = {}
    masked = pixels = total = 0
    for n, f in enumerate(frames):
        if should_stop and should_stop():
            raise InterruptedError("cancelled")
        rgb = np.asarray(Image.open(ds_dir / f["file_path"]).convert("RGB"))
        total += rgb.shape[0] * rgb.shape[1]
        m, found = frame_mask(rgb, det, seg, c)
        if m is not None:
            Image.fromarray(m.astype(np.uint8) * 255).save(mask_path(ds_dir, f))
            masked += 1
            pixels += int(m.sum())
            for cls in found:
                counts[cls] = counts.get(cls, 0) + 1
        if n and n % 200 == 0:
            log(f"  {n}/{len(frames)} keyframes")
    # "asked" beside "classes": an ONNX exported before a class joined the vocabulary finds
    # none of it without a word here (dynamic_segment.Detector.engine_classes only warns).
    info = {"schema": 1, "frames": len(frames), "masked": masked,
            "pixels_frac": round(pixels / total, 4) if total else 0.0,
            "classes": dict(sorted(counts.items(), key=lambda kv: -kv[1])),
            "asked": list(c["classes"])}
    v = vote(ds_dir, c, log=log, should_stop=should_stop) if c["vote"] and masked else None
    if v:
        info["vote"] = {k: v[k] for k in ("voxels", "frames_added")}
        info["detected"], info["masked"] = masked, v["masked"]
    (ds_dir / INFO_NAME).write_text(json.dumps(info, indent=1))
    return info


def main(argv=None) -> int:
    import yaml
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("dataset", type=Path, help="keyframe set (transforms.json + images/)")
    ap.add_argument("--config", type=Path, default=REPO_ROOT / "configs" / "splat.yaml")
    a = ap.parse_args(argv)
    cfg = dict((yaml.safe_load(a.config.read_text()) or {}).get("mask") or {})
    cfg.pop("enabled", None)
    try:
        info = build(a.dataset, cfg)
    except MoversError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    print(json.dumps(info))
    return 0


if __name__ == "__main__":
    sys.exit(main())
