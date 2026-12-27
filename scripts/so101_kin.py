"""Numpy-only FK/IK for the 5-DOF SO-101, parsed from configs/so101_new_calib.urdf.

No torch / pytorch-kinematics (see nodes/arm_ik.py for why that is a trap): the arm is
four joints in a chain plus a roll, so a damped-least-squares solve on a numeric Jacobian
is plenty and imports in milliseconds. URDF zero is ASSUMED to be the middle of each joint's
calibrated range (lerobot's DEGREES zero), so robot degrees map to URDF radians plus a per-joint
offset. That assumption was 11 cm wrong at the magnet on our arm (2026-11-11: the magnet flat on
the table read z = -11 cm), because "the middle of the swept range" is not the URDF's zero for
joints the table and base cut short. `handeye table` measures the offsets by touching the
table; they live in OFFSETS_FILE and are applied here, inside fk/flange, so every caller passes
robot angles (radians) and gets the corrected model: IK solves in robot angles too.

Task space is (x, y, z, pitch) in base_link metres/radians over pan, lift, elbow,
wrist_flex. `pitch` is the elevation of the wrist-joint -> tip vector, not a tool-frame
Euler angle, so wrist_roll cannot change it. wrist_roll is left to the caller.
"""
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(__file__).resolve().parent.parent / "configs" / "so101_new_calib.urdf"
# next to lerobot's own arm calibration (HF_LEROBOT_CALIBRATION, as lerobot resolves it)
OFFSETS_FILE = (Path(os.environ.get("HF_LEROBOT_CALIBRATION",
                                    Path.home() / ".cache/huggingface/lerobot/calibration")).expanduser()
                / "robots" / "so_follower" / "sortbots_arm_kin_offsets.json")


# The end effector: where the magnet face sits in the flange frame (gripper_link: +z the roll
# axis, the tool along -z). The first effector put the magnet ON the roll axis, so the face was
# just `length` down -z and wrist_roll moved nothing. The 2026-12-08 one (Updated_Arm_end.3mf)
# hangs it on a plate 66 mm off the axis, so the face is (r cos a, r sin a, -length) and roll
# swings it round. `a` depends on which of the horn's 4 holes the part went on: `handeye tool`
# fits it (and the length) from Look/Touch samples and writes it here. No file = on the axis.
TOOL_FILE = OFFSETS_FILE.parent / "sortbots_tool.json"


def load_tool(path=TOOL_FILE):
    """(radius m, angle rad) of the magnet face off the roll axis, in the flange frame; (0, 0)
    if no file."""
    try:
        d = json.loads(Path(path).read_text())
        return float(d["radius_m"]), math.radians(float(d["angle_deg"]))
    except (OSError, KeyError, ValueError, TypeError):
        return 0.0, 0.0


def load_roll_range(path=TOOL_FILE):
    """(lo, hi) degrees the wrist roll may use with this end effector, or None (the servo's
    calibrated range). Not the calibration's range_min/max: re-recording that moves the roll's
    zero (lerobot centres its degrees on the range's middle) and with it the fitted tool angle
    and every taught roll. arm_end_v9 (2026-12-12) has a plastic stop inside the servo's range."""
    try:
        lo, hi = json.loads(Path(path).read_text())["roll_range_deg"]
        return float(lo), float(hi)
    except (OSError, KeyError, ValueError, TypeError):
        return None


def load_offsets(path=OFFSETS_FILE):
    """Joint offsets (radians, ARM order) to ADD to robot angles to get URDF angles; zeros if
    no file."""
    try:
        d = json.loads(Path(path).read_text())["offsets_deg"]
        return np.radians([d.get(j, 0.0) for j in ARM])
    except (OSError, KeyError, ValueError):
        return np.zeros(len(ARM))
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
CHAIN = ARM + ["gripper_frame_joint"]  # last one is fixed: wrist_roll frame -> tool tip
PITCH_W = 0.1  # metres per radian: weight of pitch error against position error


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _rot_z(q):
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class SO101Kin:
    def __init__(self, urdf=URDF, offsets="auto", tool="auto"):
        """offsets: "auto" (OFFSETS_FILE if it exists), None (none), or 5 radians.
        tool: "auto" (TOOL_FILE if it exists), None (on the roll axis), or (radius m, angle rad)."""
        self.off = (load_offsets() if isinstance(offsets, str) else
                    np.zeros(len(ARM)) if offsets is None else np.asarray(offsets, float))
        r, a = load_tool() if isinstance(tool, str) else (0.0, 0.0) if tool is None else map(float, tool)
        self.tool_r, self.tool_a = r, a
        root = ET.parse(urdf).getroot()
        self.joints = []
        for name in CHAIN:
            j = next(x for x in root.findall("joint") if x.get("name") == name)
            o = j.find("origin")
            T = np.eye(4)
            T[:3, :3] = _rpy(*map(float, o.get("rpy").split()))
            T[:3, 3] = list(map(float, o.get("xyz").split()))
            self.joints.append((T, j.get("type") == "revolute"))
        lim = {x.get("name"): x.find("limit") for x in root.findall("joint") if x.find("limit") is not None}
        # in robot angles, like everything else here
        self.urdf_limits = {n: (float(lim[n].get("lower")) - self.off[i], float(lim[n].get("upper")) - self.off[i])
                            for i, n in enumerate(ARM)}

    def fk(self, q):
        """q: 5 robot radians (ARM order) -> (tip xyz, wrist-joint xyz)."""
        q = np.asarray(q, float) + self.off
        T = np.eye(4)
        wrist = None
        for i, (To, rev) in enumerate(self.joints):
            T = T @ To
            if CHAIN[i] == "wrist_flex":
                wrist = T[:3, 3].copy()  # origin of the wrist_flex joint frame
            if rev:
                R = np.eye(4)
                R[:3, :3] = _rot_z(q[i])
                T = T @ R
        return T[:3, 3], wrist

    def flange(self, q):
        """4x4 base_link <- gripper_link (the link wrist_roll turns, where the magnet's horn
        mounts). Its +z is the roll axis; the stock jaw tip sits at z = -0.098, so a tool
        on the axis points along -z."""
        q = np.asarray(q, float) + self.off
        T = np.eye(4)
        for i, (To, rev) in enumerate(self.joints[:len(ARM)]):
            T = T @ To
            if rev:
                R = np.eye(4)
                R[:3, :3] = _rot_z(q[i])
                T = T @ R
        return T

    def flange_many(self, Q):
        """flange() of every row of Q (n x 5 robot radians) at once: (n, 4, 4). The SAME
        products as flange(), in the same order and association, only stacked: numpy's matmul
        runs the 2-D kernel per stacked slice, and cos/sin come from math as there, so each slice
        is bit-identical to flange() of that row (pick planning's batched IK relies on it,
        2026-11-16: do_plan took 17 s on the Jetson, nearly all of it flange() overhead)."""
        Q = np.asarray(Q, float) + self.off
        n = len(Q)
        T = np.eye(4)
        for i, (To, rev) in enumerate(self.joints[:len(ARM)]):
            T = T @ To
            if rev:
                R = np.zeros((n, 4, 4))
                # math's cos/sin as flange() uses, not numpy's (which can differ in the last
                # bit); over a plain list, since iterating numpy scalars was a third of
                # flange_many's time (2026-12-25)
                col = Q[:, i].tolist()
                c = np.fromiter(map(math.cos, col), float, n)
                s = np.fromiter(map(math.sin, col), float, n)
                R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1] = c, -s, s, c
                R[:, 2, 2] = R[:, 3, 3] = 1.0
                T = T @ R
        return T if T.ndim == 3 else np.broadcast_to(T, (n, 4, 4)).copy()

    def tool_vec(self, length):
        """The magnet face in the flange frame, homogeneous: `length` down the roll axis and the
        effector's offset off it (TOOL_FILE)."""
        return np.array([self.tool_r * math.cos(self.tool_a), self.tool_r * math.sin(self.tool_a), -length, 1.0])

    def tool_point(self, q, length):
        """The magnet face, `length` metres down the roll axis from the flange plus the
        effector's offset off it: base_link xyz."""
        return (self.flange(q) @ self.tool_vec(length))[:3]

    def pose(self, q):
        """-> (x, y, z, pitch)"""
        tip, wrist = self.fk(q)
        d = tip - wrist
        return np.array([*tip, math.atan2(d[2], math.hypot(d[0], d[1]))])

    def ik(self, target, q0, lo, hi, iters=30, lam=0.02, pitch_w=PITCH_W):
        """Solve pan/lift/elbow/wrist_flex for target (x,y,z,pitch); roll fixed at q0[4].
        Returns (q, ok). `ok` means converged AND inside [lo, hi]."""
        q = np.array(q0, float)
        for _ in range(iters):
            p = self.pose(q)
            e = np.array(target, float) - p
            e[3] = (e[3] + math.pi) % (2 * math.pi) - math.pi
            e[3] *= pitch_w
            if np.linalg.norm(e[:3]) < 5e-4 and abs(e[3]) < max(pitch_w, 1e-3) * 0.01:
                break
            J = np.zeros((4, 4))
            for k in range(4):
                dq = q.copy()
                dq[k] += 1e-4
                d = self.pose(dq) - p
                d[3] = ((d[3] + math.pi) % (2 * math.pi) - math.pi) * pitch_w
                J[:, k] = d / 1e-4
            step = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(4), e)
            q[:4] += np.clip(step, -0.2, 0.2)
        p = self.pose(q)
        err = np.array(target, float) - p
        err[3] = (err[3] + math.pi) % (2 * math.pi) - math.pi
        ok = np.linalg.norm(err[:3]) < 3e-3 and (pitch_w < PITCH_W or abs(err[3]) < math.radians(3)) and bool(
            np.all(q[:4] >= lo[:4]) and np.all(q[:4] <= hi[:4]))
        return q, ok
