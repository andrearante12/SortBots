"""Head camera -> arm base: the model, its fit from hand-eye samples, and applying it. numpy only.

A point the D435 sees (camera optical frame: x right, y down, z out of the lens) becomes a
point in the SO-101's base_link (x forward along the reach at pan 0, z up, the shoulder_pan
axis at x = 0.0388) through the head's two joints:

    T_base_cam(pan, tilt) = A @ Rz(pan) @ B @ Ry(tilt) @ C

    A  base_link <- pan frame: where the pan axis is (its z) and how it is tilted (6)
    B  pan -> tilt frame: tilt axis forward offset and roll about it (2; offsets along
       either axis commute with that axis' rotation, so A and C carry them)
    C  tilt frame -> camera optical frame (6)

plus the magnet face's distance out along the roll axis (1): 15 numbers. Ruler measurements
only seed them; `fit` solves them from samples of (arm joints, head joints, the 3-D point the
camera measured at a marker taped on the magnet face), so what the ruler, the URDF and
"URDF zero = middle of the calibrated range" got wrong is partly absorbed and the rest shows
up as residual. Which way the head servos turn is not assumed: `fit` tries all four sign pairs
from upright seeds and keeps the best. A flipped sign is also expressible as a half-turn in A or
B, so the signs it reports are a parametrisation, not a statement about the servos.
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

PAN_AXIS_X_M = 0.0388   # shoulder_pan axis in base_link (configs/so101_new_calib.urdf)
MAGNET_FACE_M = 0.0381  # flange to magnet face along the roll axis (hardware params.py; was 47.1
# until 2026-11-29, three days after simtest/magnet.py moved to the uxcell 38.1 mm)


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _T(R, t):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R, t
    return out


def _rpy(r, p, y):
    return _rz(y) @ _ry(p) @ _rx(r)


def rpy_of(R):
    """3x3 -> (roll, pitch, yaw), the inverse of _rpy away from pitch = +/-90 deg."""
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


class HeadCam:
    def __init__(self, params, pan_sign=1.0, tilt_sign=1.0):
        self.p = np.asarray(params, float)
        self.pan_sign, self.tilt_sign = float(pan_sign), float(tilt_sign)

    @property
    def magnet_m(self):
        return float(self.p[14])

    def matrix(self, pan_deg, tilt_deg):
        """base_link <- camera optical frame, 4x4, at these head angles (degrees, as the bus
        reports them)."""
        p = self.p
        A = _T(_rpy(*p[3:6]), p[0:3])
        B = _T(_rx(p[7]), (p[6], 0.0, 0.0))
        C = _T(_rpy(*p[11:14]), p[8:11])
        Rp = _T(_rz(self.pan_sign * math.radians(pan_deg)), (0, 0, 0))
        Rt = _T(_ry(self.tilt_sign * math.radians(tilt_deg)), (0, 0, 0))
        return A @ Rp @ B @ Rt @ C

    def to_base(self, p_cam, pan_deg, tilt_deg):
        return (self.matrix(pan_deg, tilt_deg) @ np.append(np.asarray(p_cam, float), 1.0))[:3]

    def to_dict(self):
        return {"params": [float(v) for v in self.p], "pan_sign": self.pan_sign,
                "tilt_sign": self.tilt_sign}

    @classmethod
    def from_dict(cls, d):
        return cls(d["params"], d["pan_sign"], d["tilt_sign"])

    def save(self, path, extra=None):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({**self.to_dict(), **(extra or {})}, indent=2))

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(path.read_text()))


def kabsch(src, dst):
    """Rigid 4x4 that maps points src (n,3) onto dst (n,3), least squares."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    cs, cd = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((src - cs).T @ (dst - cd))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return _T(R, cd - R @ cs)


def tool_vec(kin, magnet_m):
    """The magnet face in the flange frame (homogeneous): kin's effector offset if it has one
    (so101_kin.TOOL_FILE, the off-axis effector of 2026-12-08), else straight down the axis."""
    f = getattr(kin, "tool_vec", None)
    return f(magnet_m) if f else np.array([0.0, 0.0, -magnet_m, 1.0])


def fit_tool(samples, kin, hc, radius_m, fit_radius=False, length_m=MAGNET_FACE_M, fit_length=True):
    """The off-axis effector from touch samples, the head camera HELD: each sample's circle
    (camera -> base_link) against the flange at its arm angles. Fits the offset's angle about
    the roll axis and the face's length down it, and the radius only if asked (the CAD's 66 mm
    is better than a fit on a few samples). Unlike `fit`, the length is well posed here: the
    camera isn't free to trade height against it, so a camera-height error lands in the length,
    the same convention every pick already relies on. -> (angle rad, length m, radius m, errors mm)."""
    pts = np.array([hc.to_base(s["p_cam"], *s["head_deg"]) for s in samples])
    F = np.array([kin.flange(np.radians(s["arm_deg"])) for s in samples])

    def res(x):
        a = x[0]
        L = x[1] if fit_length else length_m
        r = x[-1] if fit_radius else radius_m
        v = np.array([r * math.cos(a), r * math.sin(a), -L, 1.0])
        return ((F @ v)[:, :3] - pts).ravel()

    best = None
    for a0 in np.radians(np.arange(0, 360, 45)):   # the 4 horn positions and between
        x0 = np.array([a0] + ([length_m] if fit_length else []) + ([radius_m] if fit_radius else []))
        x, r = _lm(res, x0, iters=120)
        cost = float(r @ r)
        if best is None or cost < best[0]:
            best = (cost, np.array(x, float))
    x = best[1]
    err = np.linalg.norm(res(x).reshape(-1, 3), axis=1) * 1000
    a = (float(x[0]) + math.pi) % (2 * math.pi) - math.pi
    return (a, float(x[1]) if fit_length else float(length_m),
            float(x[-1]) if fit_radius else float(radius_m), err)


def tcp_of(kin, sample, magnet_m, off=None):
    """FK magnet face for a sample; `off` = (lift, elbow, wrist) radians added to its angles."""
    q = np.radians(sample["arm_deg"])
    if off is not None:
        q = q + np.array([0.0, off[0], off[1], off[2], 0.0])
    return kin.tool_point(q, magnet_m)


def residuals(params, samples, kin, signs, fit_magnet=True, magnet_m=MAGNET_FACE_M, touch_z=None):
    """Per-sample base-frame error (camera's point minus FK's magnet face), flattened. params
    past the 15 head-camera numbers, if any, are joint offsets (lift, elbow, wrist; radians)."""
    p = np.array(params, float)
    if not fit_magnet:
        p[14] = magnet_m
    hc = HeadCam(p[:15], *signs)
    off = p[15:18] if len(p) > 15 else None
    out = []
    for s in samples:
        tcp = tcp_of(kin, s, p[14], off)
        out.append(hc.to_base(s["p_cam"], *s["head_deg"]) - tcp)
        if touch_z is not None and s.get("kind") == "touch":
            out.append([tcp[2] - s.get("surface_z", touch_z)])
    return np.concatenate(out)


def _lm(f, x, iters=300, lam=1e-3):
    """Levenberg-Marquardt with a forward-difference Jacobian. 15 parameters: plain numpy is
    plenty, and the lerobot env has no scipy."""
    r = f(x)
    cost = r @ r
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        for k in range(x.size):
            dx = np.zeros_like(x)
            dx[k] = 1e-6
            J[:, k] = (f(x + dx) - r) / 1e-6
        g, H = J.T @ r, J.T @ J
        while True:
            step = np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-9), -g)
            r_new = f(x + step)
            if r_new @ r_new < cost:
                x, r, cost, lam = x + step, r_new, r_new @ r_new, max(lam / 3, 1e-9)
                break
            lam *= 4
            if lam > 1e8:
                return x, r
        if np.linalg.norm(step) < 1e-10:
            break
    return x, r


def head_groups(samples, bin_deg=2.0):
    groups = {}
    for s in samples:
        groups.setdefault(tuple(round(v / bin_deg) for v in s["head_deg"]), []).append(s)
    return groups


def fit(samples, kin, pan_axis=None, tilt_fwd=0.02, magnet_m=MAGNET_FACE_M, fit_magnet=True,
        fit_offsets=False, touch_z=None):
    """-> (HeadCam, per-sample error in mm[, joint offsets deg]). Needs >= 4 samples at one head
    pose to seed, and several head poses for the pan and tilt axes to be determined at all.

    fit_offsets: also solve shoulder_lift / elbow_flex / wrist_flex offsets (the arm's "middle
    of the swept range" vs the URDF's zero; 11 cm at the magnet on our arm, 2026-11-11). Touching
    a flat table can't see them (lift +d, elbow -2d, wrist +d keeps the face flat and level);
    the camera sees the reach that combination changes. Pan's offset is a rigid turn the camera
    pose absorbs. Returns the offsets as a third value.

    touch_z: the touched surface's height in base_link (m), for touch samples. Touches all on
    one surface leave height loose: the camera's height and the joint offsets trade (a real set
    put the lens 9 cm low and wrist_flex 26 deg out, 2026-11-11). A sample's own "surface_z"
    wins over it."""
    groups = head_groups(samples)
    g0 = max(groups.values(), key=len)
    if len(g0) < 4:
        raise ValueError(f"need >= 4 samples at one head pose to seed the fit, best has {len(g0)}")
    # Seed from the biggest group's rigid fit, treated as if it were taken at its own head
    # angles: put those angles into the seed by undoing them through upright axes.
    T_g = kabsch([s["p_cam"] for s in g0], [tcp_of(kin, s, magnet_m) for s in g0])
    if pan_axis is None:  # a head usually sits behind and below the lens it carries
        pan_axis = T_g[:3, 3] + np.array([-0.03, 0.0, -0.05])
    pan0, tilt0 = g0[0]["head_deg"]
    multi_pose = len(groups) > 1
    best = None
    for signs in (itertools.product((1.0, -1.0), repeat=2) if multi_pose else [(1.0, 1.0)]):
        A = _T(np.eye(3), pan_axis)
        B = _T(np.eye(3), (tilt_fwd, 0.0, 0.0))
        Rp = _T(_rz(signs[0] * math.radians(pan0)), (0, 0, 0))
        Rt = _T(_ry(signs[1] * math.radians(tilt0)), (0, 0, 0))
        C = np.linalg.inv(A @ Rp @ B @ Rt) @ T_g
        x0 = np.array([*pan_axis, 0, 0, 0, tilt_fwd, 0, *C[:3, 3], *rpy_of(C[:3, :3]), magnet_m]
                      + ([0.0, 0.0, 0.0] if fit_offsets else []))
        f = lambda x, sg=signs: residuals(x, samples, kin, sg, fit_magnet, magnet_m, touch_z)
        x, r = _lm(f, x0)
        if best is None or r @ r < best[2] @ best[2]:
            best = (x, signs, r)
    x, signs, r = best
    if not fit_magnet:
        x[14] = magnet_m
    r = residuals(x, samples, kin, signs, fit_magnet, magnet_m)  # the 3-D part only, for the report
    err = np.linalg.norm(r.reshape(-1, 3), axis=1) * 1000.0
    if fit_offsets:
        return HeadCam(x[:15], *signs), err, dict(zip(("shoulder_lift", "elbow_flex", "wrist_flex"),
                                                      np.degrees(x[15:18])))
    return HeadCam(x[:15], *signs), err


# -- the package: where the magnet goes, relative to the marker -----------------------------
# Measured on the packages (2026-11-11): the magnet circle's centre sits 35.68 mm left of and
# 47.93 mm below the MIDPOINT OF THE MARKER'S TOP BLACK EDGE, in the marker's own axes as
# printed (x right, y up; OpenCV's marker frame, corner 0 top-left). Same layout on every package.
TARGET_FROM_TOP_EDGE_M = (-0.03568, -0.04793)
# The packages, by ArUco id, measured the same way, live in configs/packages.yaml (scripts/
# box_registry.py; the operator view's Boxes popover edits it) and are read by refresh_packages.
# These are the defaults it falls back to when the file is missing or invalid, and the values
# before it is read. Box 4 (2026-11-28): the marker's top-edge midpoint is 30.95 mm right of and
# 44.04 mm above the magnet circle's centre. Box 6 (added 2026-11-29): placed like box 10's.
# box_registry.DEFAULT_BOXES says the same in mm (tests/box_registry_test.py keeps them equal).
DEFAULT_PACKAGE_TARGETS_M = {10: TARGET_FROM_TOP_EDGE_M, 4: (-0.03095, -0.04404), 6: TARGET_FROM_TOP_EDGE_M}
# Markers on a package's other faces, by ArUco id -> the package (its top marker's id). They carry
# no magnet target: seen alone they say where the box is, so the robot can drive up and read the
# top marker, which a metre off is ~10 px and decodes in some frames, not others, while a front
# marker seen face-on reads every frame (2026-11-28). Box 10 (white): 0 on its front; box 4
# (brown): 7 on its front and 5 on another side (read beside 4 and 7; unknown, it sent the robot
# after box 4 once that was in the basket).
DEFAULT_PACKAGE_LOCATORS = {0: 10, 7: 4, 5: 4}

# What the pick uses. Filled IN PLACE, never rebound, so every `head_cam.PACKAGE_*` reader (pick_core
# reads them at call time) sees a reload.
PACKAGE_TARGETS_M = dict(DEFAULT_PACKAGE_TARGETS_M)
PACKAGE_LOCATORS = dict(DEFAULT_PACKAGE_LOCATORS)
# {top marker id: height m} for boxes with a height_mm: the table place plans from it
DEFAULT_PACKAGE_HEIGHTS_M = {10: 0.055}
PACKAGE_HEIGHTS_M = dict(DEFAULT_PACKAGE_HEIGHTS_M)
_registry = {"key": None, "problem": None}


def refresh_packages(path=None, force=False):
    """Re-read configs/packages.yaml into PACKAGE_TARGETS_M / PACKAGE_LOCATORS if it changed.

    Called at import and by PickCore.__init__, i.e. at the start of every pick: arm_driver builds
    a PickCore per pick, so a box added from the operator view counts from the next Pick with no
    stack restart and no extra "reload" command for the page to forget to send. Per pick, not per
    frame: one pick never sees two registries (the box it is after can't change under it). The
    check is one stat; the file is parsed only when its path, mtime or size changed. Returns the
    problem with the file (None when it was used); the dicts then hold the defaults above."""
    try:
        import box_registry
    except ImportError as e:   # no PyYAML in this env: the built-in boxes, said once
        problem = f"package registry unavailable ({e}): the built-in boxes"
        key = ("import", None, None)
        box_registry = None
    if box_registry is not None:
        p = Path(path or box_registry.REGISTRY)
        try:
            st = os.stat(p)
            key = (str(p), st.st_mtime_ns, st.st_size)
        except OSError:
            key = (str(p), None, None)
    if key == _registry["key"] and not force:
        return _registry["problem"]
    targets, locs, heights = DEFAULT_PACKAGE_TARGETS_M, DEFAULT_PACKAGE_LOCATORS, DEFAULT_PACKAGE_HEIGHTS_M
    if box_registry is not None:
        boxes, problem = box_registry.load(p)
        if problem is None:
            targets, locs = box_registry.targets_m(boxes), box_registry.locators(boxes)
            heights = box_registry.heights_m(boxes)
    PACKAGE_TARGETS_M.clear()
    PACKAGE_TARGETS_M.update(targets)
    PACKAGE_LOCATORS.clear()
    PACKAGE_LOCATORS.update(locs)
    PACKAGE_HEIGHTS_M.clear()
    PACKAGE_HEIGHTS_M.update(heights)
    if problem and problem != _registry["problem"]:
        print(f"head_cam: {problem}", file=sys.stderr)
    _registry.update(key=key, problem=problem)
    return problem


def target_offset(marker_id):
    """The magnet target's offset from marker `marker_id`'s top-edge midpoint (x right, y up, m)."""
    return PACKAGE_TARGETS_M.get(int(marker_id), TARGET_FROM_TOP_EDGE_M)


refresh_packages()


def target_in_marker(marker_m, from_top_edge=TARGET_FROM_TOP_EDGE_M):
    """The magnet target in the marker frame (origin at the marker centre), metres."""
    return np.array([from_top_edge[0], marker_m / 2 + from_top_edge[1], 0.0])


def plane_fit(points, inlier_m=0.005):
    """(centroid, unit normal) of an (n,3) cloud, refit once without points > inlier_m off."""
    pts = np.asarray(points, float)
    for _ in range(2):
        c = pts.mean(0)
        n = np.linalg.svd(pts - c)[2][2]
        keep = np.abs((pts - c) @ n) < inlier_m
        if keep.sum() < 10 or keep.all():
            break
        pts = pts[keep]
    return c, n / np.linalg.norm(n)


def align_z(R, n):
    """R with its z axis turned onto the plane normal n by the smallest rotation: keeps the
    marker's in-plane rotation (which a small marker gets right) and replaces its tilt (which a
    2 cm marker gets wrong by degrees) with the depth plane's."""
    z = R[:, 2]
    n = np.asarray(n, float) * (1.0 if np.dot(n, z) >= 0 else -1.0)
    v, c = np.cross(z, n), float(np.dot(z, n))
    if np.linalg.norm(v) < 1e-9:
        return R.copy()
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return (np.eye(3) + k + k @ k / (1 + c)) @ R


def align_z_facing(R, n, centre):
    """align_z, with the depth plane's normal turned toward the camera first (the camera sits at
    the optical frame's origin; `centre` is the marker there). align_z takes the normal's sign
    from the marker's own PnP z, and a small marker seen obliquely can have that z more than 90
    deg out (IPPE's other solution, or plain tilt error): the good depth normal then came out
    flipped, pointing away from the camera, and the pick refused the lock as a misread ("face
    turned 135 deg away", box 6's side marker, 2026-12-08). A face the camera sees faces it, so
    that is the sign. Where PnP's z agrees with it, this is align_z exactly; where it doesn't,
    the frame is rebuilt on the normal, keeping the marker's in-plane x (its rotation in the
    image, which even a small marker gets right) projected onto the face."""
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    if float(np.dot(n, -np.asarray(centre, float))) < 0:
        n = -n
    if float(np.dot(R[:, 2], n)) >= 0:
        return align_z(R, n)
    x = R[:, 0] - np.dot(R[:, 0], n) * n
    if np.linalg.norm(x) < 1e-6:   # x along the normal: the marker's y carries the in-plane turn
        y = R[:, 1] - np.dot(R[:, 1], n) * n
        y /= np.linalg.norm(y)
        x = np.cross(y, n)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(n, x), n])


# -- picking: the magnet straight down on a point -----------------------------------------------
DOWN_W = 0.2  # metres of position error one radian of tool tilt is worth in ik_down


def arm_radial(p):
    """Horizontal unit vector from the shoulder_pan axis to p: the arm's vertical plane through
    p contains it. The pan axis sits PAN_AXIS_X_M in front of base_link's origin, so measuring
    from the origin tilted a side face's normal out of that plane and nothing solved for a box
    off to the side (2026-11-15)."""
    d = np.array([p[0] - PAN_AXIS_X_M, p[1]], float)
    return d / max(1e-9, float(np.linalg.norm(d)))


def face_normal_trimmed(rad, axis=None, pitch_deg=0.0):
    """`axis` (default straight up) turned by pitch_deg about t = z x rad, the horizontal axis
    square to the arm's vertical plane through the target (rad: horizontal unit vector, base ->
    target). For the top face that gives [sin p * rad, cos p], + = magnet face toward the base."""
    n = np.array([0.0, 0.0, 1.0]) if axis is None else np.asarray(axis, float) / np.linalg.norm(axis)
    t = np.cross([0.0, 0.0, 1.0], [rad[0], rad[1], 0.0])
    p = math.radians(pitch_deg)
    return n * math.cos(p) + np.cross(t, n) * math.sin(p) + t * float(t @ n) * (1 - math.cos(p))


def face_pitch(flange_z, rad, axis=None):
    """flange_z's signed angle from `axis` (default up) about t = z x rad, deg: the inverse of
    face_normal_trimmed, for recording a pose taught flat on a face."""
    n = np.array([0.0, 0.0, 1.0]) if axis is None else np.asarray(axis, float) / np.linalg.norm(axis)
    t = np.cross([0.0, 0.0, 1.0], [rad[0], rad[1], 0.0])
    z = np.asarray(flange_z, float)
    return math.degrees(math.atan2(float(np.cross(n, z) @ t), float(n @ z)))


def ik_down(kin, face_target, seeds, lo, hi, magnet_m=MAGNET_FACE_M, roll=0.0,
            pos_tol_m=0.002, tilt_tol_deg=2.0, pitch_deg=0.0, axis=None):
    """Robot angles (radians, 5) that put the magnet face on `face_target` (base_link, m) with
    the tool pointing straight down, inside [lo, hi], or None. SO101Kin.ik works on the wrist ->
    tip elevation, which folds at straight down (-90 deg) and stalls there (the same fold that
    froze wrist_flex, 2026-11-10); this works on the flange's axis instead, so straight down is
    an ordinary point. `seeds`: start poses (radians; the calibration's own touches are good
    ones, they are all magnet-down). `pitch_deg` leans the flange axis in the vertical plane
    through the base and the target, + = magnet face turned toward the base: the model's
    "straight down" is not the real one, and a magnet flat on the package read -3.6 deg in the
    model (2026-11-13, taught by hand); "down" then means that measured flat. Returns (q,
    position error m, tilt deg from that axis) of the best fit.

    `axis`: the face's outward normal (base_link) for a face that isn't the top one: the magnet
    then presses flat against it, flange z along it (2026-11-15, boxes standing on end, marker on
    a side). The pitch turns it about the same horizontal axis, square to the arm's plane. A
    5-DOF arm can only reach normals lying in that plane, so the solve refuses the rest."""
    face_target = np.asarray(face_target, float)
    up = face_normal_trimmed(arm_radial(face_target), axis, pitch_deg)

    tool = tool_vec(kin, magnet_m)

    def res(q4):
        F = kin.flange(np.array([*q4, roll]))
        face = (F @ tool)[:3]
        # tool = flange -z: straight down means the flange z axis is +z
        return np.concatenate([face - face_target, DOWN_W * (F[:3, 2] - up)])

    best = None
    for s in seeds:
        x, r = _lm(res, np.array(s[:4], float), iters=120)
        x = np.array(x, float)
        F = kin.flange(np.array([*x, roll]))
        pos_err = float(np.linalg.norm(r[:3]))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(F[:3, 2] @ up)))))
        inside = bool(np.all(x >= lo[:4]) and np.all(x <= hi[:4]))
        score = (not inside, pos_err + DOWN_W * math.radians(tilt))
        if best is None or score < best[0]:
            best = (score, np.array([*x, roll]), pos_err, tilt, inside)
    if best is None:
        return None
    _, q, pos_err, tilt, inside = best
    if not inside or pos_err > pos_tol_m or tilt > tilt_tol_deg:
        return None
    return q, pos_err, tilt


# -- the same solve, every seed at once ----------------------------------------------------------
# ik_down runs one LM per seed and pick planning calls it dozens of times with ~30 seeds:
# do_plan took 17.5 s on the Jetson (2026-11-16), nearly all of it Python overhead round
# kin.flange's ten 4x4 products. ik_down_batch gives the SAME answer bit for bit: each seed's LM
# is _lm's own control flow (_lm_steps below, a line-for-line copy that yields the points it wants
# evaluated), and only the residuals are computed together, by kin.flange_many, whose slices are
# flange() exactly. The small linear algebra is stacked too (lm_many, below). A kin whose
# flange_many doesn't match flange bit for bit on this machine (another BLAS) falls back to
# flange() per point: slower, never different.

def _lm_steps(x, iters=300, lam=1e-3):
    """_lm(f, x) as a generator: yields the list of points it needs f of, is sent their
    residuals, returns (x, r) as _lm does. The same arithmetic in the same order; keep it in
    step with _lm."""
    r = (yield [x])[0]
    cost = r @ r
    nudge = np.eye(x.size) * 1e-6  # row k: _lm's dx for column k, the same values
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        rs = yield [x + nudge[k] for k in range(x.size)]
        for k in range(x.size):
            J[:, k] = (rs[k] - r) / 1e-6
        g, H = J.T @ r, J.T @ J
        while True:
            step = np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-9), -g)
            r_new = (yield [x + step])[0]
            if r_new @ r_new < cost:
                x, r, cost, lam = x + step, r_new, r_new @ r_new, max(lam / 3, 1e-9)
                break
            lam *= 4
            if lam > 1e8:
                return x, r
        if np.linalg.norm(step) < 1e-10:
            break
    return x, r


def lm_many(f_many, x0s, iters=300, lam=1e-3):
    """_lm from each start in x0s, in lockstep: f_many(points) -> one residual row per point.
    -> [(x, r)] in x0s order, each what _lm(f, x0) returns."""
    if len(x0s) and _lm_stack_exact():
        return _lm_many_stacked(f_many, x0s, iters, lam)
    return _lm_many_gens(f_many, x0s, iters, lam)


# _lm_steps' small linear algebra, every seed at once. Per seed it was a dozen numpy calls on
# 4x4s, ~45 us of Python overhead each, and 60% of ik_down_batch once flange_many had taken
# the residuals (2026-12-25: a pick test made 367 calls x ~81 seeds). Elementwise steps are
# the same arithmetic stacked; the matmuls and the solve are numpy's per-slice kernels, and
# _lm_stack_exact checks once that each slice comes out as the 2-D call's, else lm_many keeps
# the generators. The Jacobians' steps and the rejected trials' re-solves share one stacked
# solve per round. The scalar tests (cost, step size) stay per seed, in _lm_steps' own calls.

def _lm_stack_gH(J, r):
    """g = J.T @ r and H = J.T @ J, for J (n, m, d) C-ordered as _lm_steps builds its J."""
    Jt = J.transpose(0, 2, 1)
    return (Jt @ r[:, :, None])[:, :, 0], Jt @ J


def _lm_stack_step(H, g, lam):
    d = H.shape[-1]
    i = np.arange(d)
    D = np.zeros_like(H)
    D[:, i, i] = H[:, i, i] + 1e-9                     # np.diag(np.diag(H) + 1e-9)
    return np.linalg.solve(H + lam[:, None, None] * D, -g[:, :, None])[:, :, 0]


_LM_STACK_OK = []


def _lm_stack_exact():
    """Do _lm_stack_gH and _lm_stack_step match _lm_steps' per-seed calls bit for bit here?
    Checked once per process, over LM-like scales (lam 1e-9..1e8, residuals near and far)."""
    if not _LM_STACK_OK:
        rng = np.random.default_rng(0)
        n, m, d = 96, 6, 4
        J = rng.normal(size=(n, m, d)) * 10.0 ** rng.uniform(-3, 3, (n, 1, 1))
        r = rng.normal(size=(n, m)) * 10.0 ** rng.uniform(-6, 0, (n, 1))
        lam = 10.0 ** rng.uniform(-9, 8, n)
        g, H = _lm_stack_gH(J, r)
        step = _lm_stack_step(H, g, lam)
        ok = True
        for k in range(n):
            gk, Hk = J[k].T @ r[k], J[k].T @ J[k]
            sk = np.linalg.solve(Hk + lam[k] * np.diag(np.diag(Hk) + 1e-9), -gk)
            ok = ok and gk.tobytes() == g[k].tobytes() and Hk.tobytes() == H[k].tobytes() \
                and sk.tobytes() == step[k].tobytes()
        _LM_STACK_OK.append(ok)
    return _LM_STACK_OK[0]


def _lm_many_stacked(f_many, x0s, iters, lam0):
    """_lm_many_gens' answer, with each round's linear algebra stacked over the seeds. The
    rounds are the generators' rounds: every seed still running asks for its Jacobian's d
    points or one trial point, in seed order, and f_many sees the same points in the same
    order."""
    X = np.array([np.array(x0, float) for x0 in x0s])
    n, d = X.shape
    R = np.array(f_many(X), float)
    cost = np.array([r @ r for r in R])
    out = [None] * n
    if iters <= 0:
        return [(X[i].copy(), R[i].copy()) for i in range(n)]
    m = R.shape[1]
    nudge = np.eye(d) * 1e-6
    lam = np.full(n, float(lam0))
    done_iters = np.zeros(n, int)
    need_jac = np.ones(n, bool)
    H = np.zeros((n, d, d))
    g = np.zeros((n, d))
    step = np.zeros((n, d))
    active = np.arange(n)
    ar = np.arange(d)
    while active.size:
        jac = need_jac[active]
        J_ids, T_ids = active[jac], active[~jac]
        counts = np.where(jac, d, 1)
        start = np.cumsum(counts) - counts
        P = np.empty((int(counts.sum()), d))
        jrows = (start[jac][:, None] + ar).ravel()
        P[jrows] = (X[J_ids][:, None, :] + nudge).reshape(-1, d)      # x + nudge[k]
        trows = start[~jac]
        P[trows] = X[T_ids] + step[T_ids]                               # x + step
        rows = np.asarray(f_many(P), float)

        resolve = J_ids                                     # seeds whose step is (re)computed
        if T_ids.size:
            RT = rows[trows]
            c = np.array([r @ r for r in RT])
            acc = c < cost[T_ids]
            a, b = T_ids[acc], T_ids[~acc]
            if a.size:
                X[a] = X[a] + step[a]
                R[a], cost[a] = RT[acc], c[acc]
                lam[a] = np.maximum(lam[a] / 3, 1e-9)
                done_iters[a] += 1
                small = np.array([math.sqrt(s.dot(s)) < 1e-10 for s in step[a]])
                fin = small | (done_iters[a] >= iters)
                for i in a[fin]:
                    out[i] = (X[i].copy(), R[i].copy())
                need_jac[a[~fin]] = True
            if b.size:
                lam[b] *= 4
                over = lam[b] > 1e8
                for i in b[over]:
                    out[i] = (X[i].copy(), R[i].copy())
                resolve = np.concatenate([J_ids, b[~over]])
        if J_ids.size:
            RS = rows[jrows].reshape(len(J_ids), d, m)
            Jm = np.ascontiguousarray(((RS - R[J_ids][:, None, :]) / 1e-6).transpose(0, 2, 1))
            g[J_ids], H[J_ids] = _lm_stack_gH(Jm, R[J_ids])
            need_jac[J_ids] = False
        if resolve.size:
            step[resolve] = _lm_stack_step(H[resolve], g[resolve], lam[resolve])
        active = np.array([i for i in active if out[i] is None], int)
    return out


def _lm_many_gens(f_many, x0s, iters=300, lam=1e-3):
    """lm_many with one _lm_steps generator per seed: the reference the stacked path matches."""
    gens = [_lm_steps(np.array(x0, float), iters, lam) for x0 in x0s]
    out = [None] * len(gens)
    want = {i: g.send(None) for i, g in enumerate(gens)}
    while want:
        order = list(want)
        rows = f_many([p for i in order for p in want[i]])
        j, nxt = 0, {}
        for i in order:
            n = len(want[i])
            try:
                nxt[i] = gens[i].send([rows[j + m] for m in range(n)])
            except StopIteration as e:
                out[i] = e.value
            j += n
        want = nxt
    return out


_BATCH_OK = {}


def _flange_many_exact(kin):
    """Does kin.flange_many match kin.flange bit for bit here? Checked once per kin."""
    key = id(kin)
    if key not in _BATCH_OK:
        ok = hasattr(kin, "flange_many")
        if ok:
            Q = np.random.default_rng(0).uniform(-3.0, 3.0, (64, 5))
            ok = bool(np.array_equal(kin.flange_many(Q), np.array([kin.flange(q) for q in Q])))
        _BATCH_OK[key] = (kin, ok)  # kin kept so its id isn't reused by another object
    return _BATCH_OK[key][1]


def ik_down_batch(kin, face_target, seeds, lo, hi, magnet_m=MAGNET_FACE_M, roll=0.0,
                  pos_tol_m=0.002, tilt_tol_deg=2.0, pitch_deg=0.0, axis=None, chunk=None):
    """ik_down, every seed's solve at once: the same arguments, the same result bit for bit.

    chunk (not ik_down's): the seeds whose magnet lands nearest the target first, `chunk` at a
    time, stopping at the first group with an answer in tolerance. For "does this pose solve at
    all": pick_core's line-up asks it of 33 poses x ~90 seeds, 7-9 s on the Jetson per look
    (2026-11-29). A reachable pose is nearly always solved by its nearest seeds; an unreachable
    one still tries them all, so the yes/no is the full search's. Which solution comes back can
    differ from the full search's: never use it for a move."""
    face_target = np.asarray(face_target, float)
    up = face_normal_trimmed(arm_radial(face_target), axis, pitch_deg)
    tool = tool_vec(kin, magnet_m)
    exact = _flange_many_exact(kin)

    def res_many(pts):
        P = np.asarray(pts, float)                       # the same values as [[*p, roll], ...]
        Q = np.empty((len(P), P.shape[1] + 1))
        Q[:, :-1], Q[:, -1] = P, roll
        F = kin.flange_many(Q) if exact else np.array([kin.flange(q) for q in Q])
        face = (F @ tool)[:, :3]
        return np.concatenate([face - face_target, DOWN_W * (F[:, :3, 2] - up)], axis=1)

    starts = [s[:4] for s in seeds]
    groups = [starts]
    if chunk and len(starts) > chunk:
        Q = np.array([[*x0, roll] for x0 in starts])
        F0 = kin.flange_many(Q) if exact else np.array([kin.flange(q) for q in Q])
        order = np.argsort(np.linalg.norm((F0 @ tool)[:, :3] - face_target, axis=1), kind="stable")
        groups = [[starts[i] for i in order[j:j + chunk]] for j in range(0, len(order), chunk)]
    # The first group alone (a reachable pose's answer is nearly always there), then every
    # other group in ONE lockstep run, read back group by group in the same order. A seed's LM
    # doesn't depend on which seeds share its run, so this is the one-group-at-a-time answer;
    # an unreachable pose ran its ~11 groups one after another, ~11x the rounds (2026-12-25).
    solved = [lm_many(res_many, groups[0], iters=120)]
    if len(groups) > 1:
        rest = lm_many(res_many, [x0 for g in groups[1:] for x0 in g], iters=120)
        sizes = np.cumsum([len(g) for g in groups[1:]])
        solved += [rest[a:b] for a, b in zip(np.concatenate([[0], sizes[:-1]]), sizes)]
    for results in solved:
        best = None
        for x, r in results:
            x = np.array(x, float)
            F = kin.flange(np.array([*x, roll]))
            pos_err = float(np.linalg.norm(r[:3]))
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(F[:3, 2] @ up)))))
            inside = bool(np.all(x >= lo[:4]) and np.all(x <= hi[:4]))
            score = (not inside, pos_err + DOWN_W * math.radians(tilt))
            if best is None or score < best[0]:
                best = (score, np.array([*x, roll]), pos_err, tilt, inside)
        if best is None:
            continue
        _, q, pos_err, tilt, inside = best
        if inside and pos_err <= pos_tol_m and tilt <= tilt_tol_deg:
            return q, pos_err, tilt
    return None
