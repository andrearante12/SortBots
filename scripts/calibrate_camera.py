#!/usr/bin/env python3
"""Calibrate the support robot's CSI camera from a printed checkerboard, headless.

    # in the robot's container (scripts/jetson.sh shell), with `jetson.sh cam start` up:
    python3 scripts/calibrate_camera.py [--cols 9 --rows 6 --square-mm 25]

Hold the board in front of the camera and move it slowly: near and far, left and right,
top and bottom, tilted each way. A frame is kept whenever the board is found somewhere new
(its centre, size or tilt differs from every kept one); after --frames kept it solves and
writes configs/calibration/ugv_imx219_640x480.yaml in the ROS camera_info layout, which
nodes/csi_camera.py and nodes/mono_depth.py load. --cols/--rows count INNER corners (a board
of 10x7 squares has 9x6). Reads the host's 640x480 JPEG stream (127.0.0.1:7330), so it
calibrates exactly the frames the robot uses. RMS reprojection error under ~0.5 px is good;
over 1 px, reprint flatter or recapture.
"""
from __future__ import annotations

import argparse
import socket
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
from csi_camera import split_jpegs  # noqa: E402

OUT = REPO / "configs" / "calibration" / "ugv_imx219_640x480.yaml"


def board_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    """The board's inner corners in its own plane (z = 0), metres, OpenCV's corner order."""
    g = np.zeros((rows * cols, 3), np.float32)
    g[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    return g


def view_signature(corners: np.ndarray, w: int, h: int) -> np.ndarray:
    """Where the board is and how it sits: centre (x, y), size, and two skew measures, each
    roughly 0..1, so one distance compares views."""
    c = corners.reshape(-1, 2)
    lo, hi = c.min(0), c.max(0)
    size = float(np.sqrt((hi - lo).prod() / (w * h)))
    centre = (lo + hi) / 2 / [w, h]
    # Tilt: where the last corner sits relative to the first changes as the board leans/turns.
    return np.array([centre[0], centre[1], size, (c[-1, 0] - c[0, 0]) / w, (c[-1, 1] - c[0, 1]) / h])


def is_new_view(sig: np.ndarray, kept: list[np.ndarray], min_dist: float = 0.12) -> bool:
    return all(np.linalg.norm(sig - k) >= min_dist for k in kept)


def camera_info_yaml(K: np.ndarray, D: np.ndarray, w: int, h: int, rms: float, n: int) -> str:
    """The ROS camera_info YAML (camera_calibration_parsers' layout)."""
    P = np.zeros((3, 4))
    P[:, :3] = K

    def mat(name, rows, cols, a):
        vals = ", ".join(f"{float(v):.6f}" for v in np.asarray(a).ravel())
        return f"{name}:\n  rows: {rows}\n  cols: {cols}\n  data: [{vals}]\n"
    return (f"# scripts/calibrate_camera.py, {time.strftime('%Y-%m-%d')}: {n} views, RMS {rms:.3f} px\n"
            f"image_width: {w}\nimage_height: {h}\ncamera_name: ugv_imx219\n"
            + mat("camera_matrix", 3, 3, K)
            + "distortion_model: plumb_bob\n"
            + mat("distortion_coefficients", 1, 5, np.asarray(D).ravel()[:5])
            + mat("rectification_matrix", 3, 3, np.eye(3))
            + mat("projection_matrix", 3, 4, P))


def find_board(gray: np.ndarray, pattern: tuple[int, int]):
    """Corners (N x 1 x 2 float32) or None. The sector-based detector first: it tolerates the
    blur of a hand-held board in a dim room and a real chessboard's dark frame touching its
    dark corner squares, both of which the classic one gave up on (2026-12-06: a wooden board
    waved for two minutes, not one detection). The classic one + subpixel is the fallback."""
    import cv2
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, corners = cv2.findChessboardCornersSB(gray, pattern, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            return corners.astype(np.float32)
    ok, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH
                                            | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))


def file_frames(path: Path):
    """The JPEGs in a recording of the same stream (multipart JPEG, as `jetson.sh cam` serves
    it): calibrate offline from a clip, every frame, no live-detector pacing."""
    buf = b""
    with open(path, "rb") as f:
        while chunk := f.read(1 << 20):
            buf += chunk
            got, buf = split_jpegs(buf)
            yield from got


def frames(host: str, port: int):
    sock = socket.create_connection((host, port), timeout=5.0)
    buf = b""
    try:
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                return
            buf += chunk
            got, buf = split_jpegs(buf)
            yield from got
    finally:
        sock.close()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cols", type=int, default=9, help="inner corners across")
    p.add_argument("--rows", type=int, default=6, help="inner corners down")
    p.add_argument("--square-mm", type=float, default=25.0, help="measured square size on the print")
    p.add_argument("--frames", type=int, default=25)
    p.add_argument("--port", type=int, default=7330)
    p.add_argument("--out", type=Path, default=OUT)
    p.add_argument("--video", type=Path, default=None,
                   help="calibrate from a recording of the stream instead of the live camera")
    a = p.parse_args(argv)
    import cv2

    pattern = (a.cols, a.rows)
    obj = board_points(a.cols, a.rows, a.square_mm / 1000.0)
    kept_sigs, img_pts, size = [], [], None
    last_try, tried, found, last_note = 0.0, 0, 0, time.monotonic()
    print(f"looking for a {a.cols}x{a.rows} inner-corner board; keep moving it ({a.frames} views)")
    source = file_frames(a.video) if a.video else frames("127.0.0.1", a.port)
    for jpeg in source:
        if not a.video and time.monotonic() - last_try < 0.25:   # live: the detector is slow on a miss
            continue
        last_try = time.monotonic()
        if last_try - last_note >= 5.0:
            # Proof of life while nothing is found: frames are arriving, the board just isn't seen.
            print(f"  ... {tried} frames tried, board found in {found}, {len(img_pts)} views kept", flush=True)
            last_note = last_try
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        size = gray.shape[::-1]
        tried += 1
        corners = find_board(gray, pattern)
        if corners is None:
            continue
        found += 1
        sig = view_signature(corners, *size)
        if not is_new_view(sig, kept_sigs):
            continue
        kept_sigs.append(sig)
        img_pts.append(corners)
        print(f"  view {len(img_pts)}/{a.frames}: centre ({sig[0]:.2f}, {sig[1]:.2f}) size {sig[2]:.2f}", flush=True)
        if len(img_pts) >= a.frames:
            break
    if len(img_pts) < 8:
        print(f"only {len(img_pts)} views: not enough to calibrate")
        return 1
    rms, K, D, _, _ = cv2.calibrateCamera([obj] * len(img_pts), img_pts, size, None, None)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(camera_info_yaml(K, D, size[0], size[1], rms, len(img_pts)))
    print(f"RMS {rms:.3f} px, fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}")
    print(f"wrote {a.out}  (commit it; restart the scenario to load it)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
