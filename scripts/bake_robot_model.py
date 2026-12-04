#!/usr/bin/env python3
"""Bake the XLeRobot URDF's visual meshes into one small model for the operator view.

The 3D view's waypoints show the robot standing where it will park (webui/operator_droppoint.js).
Loading the URDF in the browser would mean 30 meshes, 5 MB and a URDF loader; this runs once,
offline, and writes one indexed, decimated, per-vertex-coloured mesh in base_link's frame
(x forward, z up, the floor at z = 0), with every joint at zero.

    ~/miniconda3/bin/python3 scripts/bake_robot_model.py              # conda base: trimesh + fast_simplification
    ~/miniconda3/bin/python3 scripts/bake_robot_model.py --faces 30000

Rerun only when the URDF changes. Output: webui/vendor/xlerobot.bin, little-endian:
    b"SBRM", uint32 version (1), uint32 nverts, uint32 ntris,
    int16[nverts][3] position in mm, uint8[nverts][4] rgb + pad, uint32[ntris][3] indices.
"""
from __future__ import annotations

import argparse
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

try:
    import fast_simplification
    import trimesh
except ImportError as exc:   # the system python3 has neither
    sys.exit(f"needs trimesh and fast_simplification ({exc}); run with ~/miniconda3/bin/python3")

REPO = Path(__file__).resolve().parent.parent
URDF_CANDIDATES = [
    REPO / "third_party/XLeRobot/simulation/Maniskill/assets/xlerobot/xlerobot.urdf",   # what spawn_warehouse imports
    Path.home() / "sortbots_ws/third_party/XLeRobot/simulation/Maniskill/assets/xlerobot/xlerobot.urdf",
]
OUT = REPO / "webui" / "vendor" / "xlerobot.bin"
MIN_AREA = 0.9   # a decimated part keeps at least this much of its surface area


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin(el):
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        T[:3, :3] = rpy_matrix(*rpy)
        T[:3, 3] = xyz
    return T


def link_poses(root):
    """Every link's pose in the URDF root, all joints at zero (a zero joint is its origin)."""
    child_of = {j.find("child").get("link"): (j.find("parent").get("link"), origin(j)) for j in root.iter("joint")}
    poses = {}

    def pose(name):
        if name not in poses:
            if name not in child_of:
                poses[name] = np.eye(4)
            else:
                parent, T = child_of[name]
                poses[name] = pose(parent) @ T
        return poses[name]

    for link in root.iter("link"):
        pose(link.get("name"))
    return poses


def visual_mesh(vis, base_dir):
    g = vis.find("geometry")
    if g is None:
        return None
    if (m := g.find("mesh")) is not None:
        mesh = trimesh.load(base_dir / m.get("filename"), force="mesh", process=False)
        scale = [float(v) for v in m.get("scale", "1 1 1").split()]
        mesh.apply_scale(scale)
        return mesh
    if (b := g.find("box")) is not None:
        return trimesh.creation.box([float(v) for v in b.get("size").split()])
    if (c := g.find("cylinder")) is not None:
        return trimesh.creation.cylinder(radius=float(c.get("radius")), height=float(c.get("length")))
    if (s := g.find("sphere")) is not None:
        return trimesh.creation.icosphere(radius=float(s.get("radius")))
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", type=Path, help="default: the XLeRobot checkout spawn_warehouse uses")
    ap.add_argument("--faces", type=int, default=24000, help="triangle budget for the whole robot")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args()
    urdf = args.urdf or next((p for p in URDF_CANDIDATES if p.is_file()), None)
    if urdf is None:
        sys.exit("no xlerobot.urdf found; pass --urdf")
    root = ET.parse(urdf).getroot()
    colors = {m.get("name"): [float(v) for v in m.find("color").get("rgba").split()[:3]]
              for m in root.findall("material") if m.find("color") is not None}
    poses = link_poses(root)
    # base_link is the robot's frame: the planar joints above it sit at the URDF root.
    to_base = np.linalg.inv(poses.get("base_link", np.eye(4)))

    parts = []
    for link in root.iter("link"):
        for vis in link.findall("visual"):
            mesh = visual_mesh(vis, urdf.parent)
            if mesh is None or not len(mesh.faces):
                continue
            mesh.apply_transform(to_base @ poses[link.get("name")] @ origin(vis))
            mat = vis.find("material")
            rgb = [0.5, 0.5, 0.5]
            if mat is not None:
                c = mat.find("color")
                rgb = [float(v) for v in c.get("rgba").split()[:3]] if c is not None else colors.get(mat.get("name"), rgb)
            parts.append((mesh, rgb))
    total = sum(len(m.faces) for m, _ in parts)
    print(f"{urdf}: {len(parts)} visuals, {total:,} triangles")

    # Each part decimated to its share of the budget, so a small motor keeps a few faces.
    V, C, F = [], [], []
    n = 0
    for mesh, rgb in parts:
        mesh.merge_vertices()
        share = max(12, int(args.faces * len(mesh.faces) / total))
        v, f = np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.int64)
        # A thin, already low-poly part (the head's mast) falls apart under decimation: at its
        # share it kept 38% of its area and the robot had no neck (2026-12-04). So each part
        # gets less and less reduction until it keeps MIN_AREA of its surface, or none at all.
        area = mesh.area
        keep = share / len(f)
        while keep < 1:
            v2, f2 = fast_simplification.simplify(v, f, target_reduction=1 - keep)
            if trimesh.Trimesh(v2, f2, process=False).area >= MIN_AREA * area:
                v, f = v2, f2
                break
            keep *= 2
        V.append(v)
        C.append(np.tile(np.array([*np.clip(np.array(rgb) * 255, 0, 255), 0], np.uint8), (len(v), 1)))
        F.append(f + n)
        n += len(v)
    V, C, F = np.concatenate(V), np.concatenate(C), np.concatenate(F).astype("<u4")
    lo, hi = V.min(0), V.max(0)
    print(f"baked: {len(V):,} vertices, {len(F):,} triangles; "
          f"x {lo[0]:.2f}..{hi[0]:.2f}  y {lo[1]:.2f}..{hi[1]:.2f}  z {lo[2]:.2f}..{hi[2]:.2f} m")
    mm = np.round(V * 1000).astype("<i2")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with open(args.out, "wb") as fh:
        fh.write(b"SBRM" + struct.pack("<III", 1, len(V), len(F)))
        fh.write(mm.tobytes()); fh.write(C.tobytes()); fh.write(F.tobytes())
    print(f"wrote {args.out} ({args.out.stat().st_size / 1024:.0f} KB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
