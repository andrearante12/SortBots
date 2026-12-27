#!/usr/bin/env python3
"""Say which gaussians of a splat are a chair, so the viewer can hide them on request.

    python3 splat/hide.py JOB_DIR --dataset DATASET_DIR   # detect, vote, label that job
    python3 splat/hide.py JOB_DIR                          # label again from classes.bin
                                                           # (after a clean by hand)

Masking (splat/movers.py) takes chairs out before training: they are gone for good, and
a build that wants them back is a new build. This is the other way round. The splat is
trained with everything in it, and beside it goes one byte per gaussian naming its class,
so the Splat view's Hide buttons drop a class and bring it back without a rebuild.

  1. The same detector and SAM as movers, on every keyframe, one mask per object.
  2. The same 3D vote: each keyframe's depth goes into 5 cm cubes, and a cube that was
     inside a class's mask in a fair share of the keyframes that saw it is that class.
     A chair the detector missed in some keyframes is still a chair; the floor under it
     and the desk beside it, seen unmasked far more often, are not.
       JOB/classes.bin    the cubes: centre (3 x f4) + class (u1, 1 = classes[0])
       JOB/classes.json   {classes, voxel, reach_m, floor_keep_m, cubes: {class: n}, frames, detected}
  3. A gaussian within reach_m of such a cube takes its class (labels()):
       JOB/model.labels, JOB/model.clean.labels   one u1 per gaussian, in the file's order,
                                                  0 = the room

The labels hang on POSITION alone, so any splat of the job can be labelled from
classes.bin: splat/clean.py writes them again each time it rewrites model.clean.splat
(by hand, or at the end of a fill), with no detector and no dataset. The viewer checks
the label count against the splat's and ignores labels that are not for that file.

Hidden, a chair leaves what the camera never saw behind it: a hole in the floor where it
stood (Clean's floor fill is made before the labels and knows nothing of them) and a gap
in the desk edge it was pushed under.

A class that is also in `mask.classes` of a masked build has no gaussians left to hide.

numpy + scipy for the labels; onnxruntime, opencv and the models only for step 1.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from convert import SPLAT_DTYPE  # noqa: E402

CUBES_NAME = "classes.bin"
INFO_NAME = "classes.json"
CUBE_DTYPE = np.dtype([("pos", "<f4", 3), ("cls", "u1")])
SPLATS = ("model.splat", "model.clean.splat")

DEFAULTS = {
    "classes": ["chair"],
    # As the masks' (movers.DEFAULTS), but for the rim: a mask grown 6 px votes the wall
    # behind a chair's edge into the class, and here that hides wall instead of masking it.
    "grow_px": 2,
    "vote_voxel_m": 0.05,
    "vote_frac": 0.25,
    "vote_min_views": 3,
    "vote_depth_max": 5.0,
    "vote_decimate": 2,
    # A gaussian this far from a class cube's centre is of the class: one and a half
    # cubes, so a cube that missed the vote inside the object does not leave a speck.
    "reach_m": 0.075,
    # ...unless it lies this close to the floor: the floor under a chair's feet stays.
    "floor_keep_m": 0.02,
}


class HideError(RuntimeError):
    pass


def labels_path(splat_path: Path) -> Path:
    return splat_path.with_suffix(".labels")


def read_cubes(job_dir: Path) -> tuple[np.ndarray, dict] | None:
    """(cubes, info) of a job that has class cubes, else None."""
    try:
        info = json.loads((Path(job_dir) / INFO_NAME).read_text())
        cubes = np.fromfile(Path(job_dir) / CUBES_NAME, dtype=CUBE_DTYPE)
    except (OSError, ValueError):
        return None
    return (cubes, info) if isinstance(info.get("classes"), list) else None


def labels(pos: np.ndarray, cubes: np.ndarray, cfg: dict | None = None,
           floor_z: float | None = None) -> np.ndarray:
    """u1 per position: the class of the nearest class cube within reach_m, 0 for none."""
    c = {**DEFAULTS, **(cfg or {})}
    out = np.zeros(len(pos), np.uint8)
    if not len(cubes) or not len(pos):
        return out
    from scipy.spatial import cKDTree
    d, i = cKDTree(cubes["pos"]).query(pos, distance_upper_bound=float(c["reach_m"]))
    near = np.isfinite(d)
    if floor_z is not None:
        near &= pos[:, 2] > floor_z + float(c["floor_keep_m"])
    out[near] = cubes["cls"][i[near]]
    return out


def write_labels(job_dir: Path, cfg: dict | None = None, log=print) -> dict:
    """Label every splat file of the job from its class cubes. -> {file: {class: n}};
    empty, and nothing written, for a job that has no cubes."""
    job_dir = Path(job_dir)
    got = read_cubes(job_dir)
    if got is None:
        return {}
    cubes, info = got
    cfg = {**{k: info[k] for k in ("reach_m", "floor_keep_m") if k in info}, **(cfg or {})}
    try:
        floor_z = float(json.loads((job_dir / "drop.json").read_text())["floor_z"])
    except (OSError, ValueError, KeyError, TypeError):
        floor_z = None
    out = {}
    for name in SPLATS:
        f = job_dir / name
        if not f.is_file():
            continue
        lab = labels(np.fromfile(f, dtype=SPLAT_DTYPE)["pos"], cubes, cfg, floor_z)
        tmp = labels_path(f).with_suffix(".labels.tmp")
        lab.tofile(tmp)
        tmp.replace(labels_path(f))
        n = np.bincount(lab, minlength=len(info["classes"]) + 1)
        out[name] = {cls: int(n[k + 1]) for k, cls in enumerate(info["classes"])}
        log(f"  hide: {name}: " + ", ".join(f"{v} gaussians are {k}" for k, v in out[name].items()))
    return out


def vote(ds_dir: Path, cfg: dict | None = None, poses=None, log=print, should_stop=None,
         models=None) -> tuple[np.ndarray, dict]:
    """Detect cfg's classes in every keyframe and vote them into cubes. -> (cubes, info).
    poses: one c2w per frame of transforms.json in place of the dataset's (the trainer's
    corrected cameras, so the cubes sit where the splat does). models: (detector,
    segmenter), for the tests."""
    import movers
    from PIL import Image

    c = {**DEFAULTS, **(cfg or {})}
    names = list(c["classes"])
    if not names:
        raise HideError("no class to hide (hide.classes)")
    ds_dir = Path(ds_dir)
    meta = json.loads((ds_dir / "transforms.json").read_text())
    scale = float(meta.get("depth_unit_scale_factor", 0.001))
    all_frames = meta.get("frames", [])
    if poses is not None and len(poses) != len(all_frames):
        poses = None
    frames = [(f if poses is None else {**f, "transform_matrix": poses[k]})
              for k, f in enumerate(all_frames) if f.get("depth_file_path")]
    if not frames:
        raise HideError("the keyframe set has no depth")
    mcfg = {k: c[k] for k in ("classes", "score_min", "max_per_frame", "segment_config") if k in c}
    try:
        det, seg = models or movers.open_models(mcfg)
    except movers.MoversError as e:
        raise HideError(str(e)) from e
    voxel, dec = float(c["vote_voxel_m"]), max(1, int(c["vote_decimate"]))
    seen, hit = [], [[] for _ in names]
    detected = dict.fromkeys(names, 0)
    for n, f in enumerate(frames):
        if should_stop and should_stop():
            raise InterruptedError("cancelled")
        d = np.asarray(Image.open(ds_dir / f["depth_file_path"]), dtype=np.float32) * scale
        keys, v, u = movers._cubes(d, f, voxel, dec, float(c["vote_depth_max"]))
        seen.append(np.unique(keys))
        rgb = np.asarray(Image.open(ds_dir / f["file_path"]).convert("RGB"))
        per = {}
        for cls, m in movers.frame_objects(rgb, det, seg, mcfg):
            per[cls] = per[cls] | m if cls in per else m
            detected[cls] += 1
        for cls, m in per.items():
            m = movers.grow(m, int(c["grow_px"]))
            if m.shape != d.shape:
                m = np.asarray(Image.fromarray(m).resize((d.shape[1], d.shape[0]), Image.NEAREST))
            hit[names.index(cls)].append(np.unique(keys[m[::dec, ::dec][v, u]]))
        if n and n % 200 == 0:
            log(f"  {n}/{len(frames)} keyframes")
    sk, sn = np.unique(np.concatenate(seen), return_counts=True)
    parts, best = [], {}
    for k, h in enumerate(hit):
        if not h:
            continue
        hk, hn = np.unique(np.concatenate(h), return_counts=True)
        ok = (hn >= int(c["vote_min_views"])) & (hn >= float(c["vote_frac"]) * sn[np.searchsorted(sk, hk)])
        # A cube two classes claim (a person on a chair) goes to the one that saw it more.
        for key, cnt in zip(hk[ok].tolist(), hn[ok].tolist()):
            if cnt > best.get(key, (0, 0))[0]:
                best[key] = (cnt, k + 1)
    cubes = np.zeros(len(best), CUBE_DTYPE)
    if best:
        key = np.fromiter(best.keys(), np.int64, len(best))
        ijk = np.column_stack([key >> 42, (key >> 21) & ((1 << 21) - 1), key & ((1 << 21) - 1)]) - (1 << 20)
        cubes["pos"] = (ijk + 0.5) * voxel
        cubes["cls"] = [v[1] for v in best.values()]
    n = np.bincount(cubes["cls"], minlength=len(names) + 1)
    # reach_m and floor_keep_m go with the cubes: clean.py labels again without this config.
    info = {"schema": 1, "classes": names, "voxel": voxel, "frames": len(frames),
            "reach_m": float(c["reach_m"]), "floor_keep_m": float(c["floor_keep_m"]),
            "detected": detected, "cubes": {cls: int(n[k + 1]) for k, cls in enumerate(names)}}
    return cubes, info


def build(ds_dir: Path, job_dir: Path, cfg: dict | None = None, poses=None, log=print,
          should_stop=None, models=None) -> dict:
    """The whole step for one job: class cubes from the keyframe set, then the labels of
    every splat file it has. Returns classes.json's content with `labelled` added."""
    job_dir = Path(job_dir)
    cubes, info = vote(ds_dir, cfg, poses=poses, log=log, should_stop=should_stop, models=models)
    cubes.tofile(job_dir / CUBES_NAME)
    (job_dir / INFO_NAME).write_text(json.dumps(info))
    log("  hide: " + ", ".join(f"{k} in {info['detected'][k]} detections, {v} cubes"
                               for k, v in info["cubes"].items()))
    return {**info, "labelled": write_labels(job_dir, cfg, log=log)}


def main(argv=None) -> int:
    import clean as C
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("job_dir", nargs="?", type=Path)
    ap.add_argument("--map", help="the map's newest finished splat job, instead of JOB_DIR")
    ap.add_argument("--dataset", type=Path, help="the keyframe set: detect and vote first")
    ap.add_argument("--config", type=Path, default=C.CONFIG)
    a = ap.parse_args(argv)
    full = C.load_yaml(a.config)
    cfg = dict(full.get("hide") or {})
    cfg.pop("enabled", None)
    try:
        if a.map:
            import worker
            a.job_dir = C.latest_job_dir(worker.splat_root(full), a.map)
        if a.job_dir is None:
            ap.error("JOB_DIR or --map NAME")
        if a.dataset:
            import dropmodel
            frames = json.loads((a.dataset / "transforms.json").read_text()).get("frames", [])
            build(a.dataset, a.job_dir, cfg,
                  poses=dropmodel.load_poses(a.job_dir / "keyframe_poses.json", frames))
        elif not write_labels(a.job_dir, cfg):
            raise HideError(f"no {CUBES_NAME} in {a.job_dir} (run with --dataset first)")
    except (HideError, C.CleanError, OSError, ValueError) as e:
        print(f"hide: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
