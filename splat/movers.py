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

A missed detection puts the object back for that keyframe: the mask thins a chair out, the
drop model's view count and Clean do the rest. Not seen: the floor under a chair no other
keyframe looked at stays a hole (Clean's floor fill covers it).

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


def frame_mask(rgb: np.ndarray, det, seg, cfg: dict | None = None):
    """One keyframe -> (bool mask HxW or None, [class of each object masked])."""
    c = {**DEFAULTS, **(cfg or {})}
    classes = set(c["classes"])
    dets = sorted((d for d in det.detect(rgb)
                   if d["cls"] in classes and d.get("score", 1.0) >= c["score_min"]),
                  key=lambda d: -d.get("score", 1.0))[: int(c["max_per_frame"])]
    if not dets:
        return None, []
    seg.set_image(rgb)
    mask = np.zeros(rgb.shape[:2], bool)
    found = []
    for d in dets:
        box = list(d["bbox"])
        m, _ = seg.segment(seg_tracks.Prompt(box, "always", d["cls"], d.get("score", 1.0)))
        # The node's own rule: a box on a chair at a desk can come back as the desk.
        if not seg_tracks.accept_mask(m, box):
            continue
        mask |= m
        found.append(d["cls"])
    if not found:
        return None, []
    return grow(mask, int(c["grow_px"])), found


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
