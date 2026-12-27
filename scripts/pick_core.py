"""The real robot's one-button pick and place, without the hardware: what `handeye pick`'s PICK
button (scripts/handeye.py cmd_pick -> auto_pick) does, over injected interfaces so a ROS node
can drive it. numpy + head_cam + so101_kin; OpenCV only for the marker detector. No ROS, no
lerobot, no pyrealsense2.

    find_marker -> lock_with_step_aside (do_lock) -> do_plan -> raise_clear / do_go
                -> descend_and_pick -> do_place

The maths, constants, thresholds, step order and refusals are handeye's, copied rather than
re-derived: each piece names the handeye.py function it came from, and
tests/pick_core_test.py runs handeye's own closures beside these on the same fakes and checks
they write the same goals. handeye.py stays the team's working tool; a later change can make it
call this instead of carrying its own copy. Change one, change both, until then.

Interfaces (duck-typed; the node fills them from its topics and drivers):

    ArmIO     read() -> {joint: deg} for ARM + HEAD, lerobot DEGREES convention
              write({joint: deg})            sync goal write, any subset of ARM + HEAD
              set_torque_limit(joint, raw)   Torque_Limit, 0..1000 raw
              hold(joints)                   goal = present, then torque on (handeye set_hold)
    Camera    latest() -> None or {"color": BGR uint8 HxWx3, "depth": metres HxW aligned to
              colour, "K": 3x3, "stamp": anything that changes per frame, "head_deg": (pan, tilt)
              at capture, optional "dist": 5 coeffs}
    Magnet    on(seconds) / off() / rearm() (re-send on inside the firmware's 30 s cap) /
              status() -> "ON" / "OFF" / None (can't say). Confirmation is by status(), as
              handeye's MagnetLink trusts only what the board reports.
    SurfaceSeg (optional) mask(cls) -> (HxW bool aligned to the depth, or None, why): the pixels
              the segmenter calls a surface class now (the free-spot place)
    Base      move(dist_m, speed_mps) -> bool, + forward; False if it stopped short. It must
              watch the same abort Event and stop the wheels on it.
    abort     threading.Event: checked where handeye's moves read "any key". Abort holds the arm
              where it is and NEVER switches the magnet off: a caught package stays caught.
    report    report(phase, note, **extra): phase is handeye's flag (MOVING, DESCENDING, ...).
"""
from __future__ import annotations

import dataclasses
import json
import logging
import pathlib
import math
import threading
import time
from pathlib import Path

import numpy as np

import head_cam
import so101_kin
import surface_spot
from so101_kin import SO101Kin

log = logging.getLogger("pick_core")

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
HEAD = ["head_pan", "head_tilt"]
REPO = Path(__file__).resolve().parent.parent
CALIBRATION_DIR = REPO / "configs" / "calibration"   # the committed copy of the robot's files

# ---- constants: handeye.py 1154-1207, unchanged (the rationale for each lives there) ----------
HOME_HEAD = (90.4, 60.7)
PICK_HEAD = (9.0, 57.0)
MAGNET_REARM_S, MAGNET_ON_S = 10.0, 30
HIGH_M, HOVER_M = 0.12, 0.05
CONTACT_ABOVE_M, PRESS_BELOW_M = 0.01, 0.015
PRESS_TORQUE, FULL_TORQUE = 350, 1000
PICK_PITCH_DEG = -4.7
# SIDE_MAX_YAW_DEG 5, not 12: the arm can't yaw the magnet, so a side face up to the limit off the
# arm's plane was pressed square to the arm, that many degrees off flush; box 10 at 11 deg off
# didn't hold (seh5040 demo 2026-12-14). Past it the base turns square first (the line-up).
FACE_TOP_DEG, FACE_SIDE_DEG, SIDE_MAX_YAW_DEG = 35.0, 35.0, 5.0
TOP_HIGH_CANDS_M, TOP_HOVER_CANDS_M = (0.12, 0.09, 0.06), (0.05, 0.03, 0.02)
PITCH_FALLBACK_DEG = (-3, 3, -6, 6, -9, 9, -12, -15, -18, -21)
LIFT_PRE_M, LIFT_TILT_DEG = 0.015, 15.0
PULL_IN_CM, PULL_IN_OFF_FLAT_DEG, PULL_MPS = 7.0, 12.0, 0.02
SIDE_HIGH_M, SIDE_HOVER_M, SIDE_LIFT_M, SIDE_PRESS_MM = 0.06, 0.03, 0.08, 8.0
SIDE_STAGE_CANDS_M = (0.20, 0.16, 0.12, 0.09, 0.06)   # not handeye's: side stand-offs, furthest first
SIDE_HOLD_CHECK_M, SIDE_HOLD_CAME = 0.02, 0.5          # side_held: pull back this far; held if the box came half
SIDE_FEEL_LAG_M = 0.005                                # side_feel_mm: the arm this far behind its goal is a touch
WRIST_COMPLY_TORQUE = 100
PRESS_JOINTS = ("shoulder_lift", "elbow_flex", "wrist_flex")
GRIP_WAIT_S = 0.5
SEARCH_PAN_STEPS = (0, 20, -20, 40, -40, 60, -60, 80, -80)
SEARCH_TILT_STEPS = (0, -15, 15)
SEARCH_DPS, SEARCH_SETTLE_S = 60.0, 0.3
CLEAR_M = 0.08
PICK_DPS = 30.0
# The strain stop (not handeye's): in every full-torque move a joint falling this much further
# behind its goal than it was at the move's start, two reads in a row (STRAIN_EVERY ticks apart,
# each a bus read), is held where it is and the move ends. A joint swing through the table's
# edge overloaded the shoulder lift until its servo cut out (2026-12-12). Moves at the press
# torque and contact-watched ones lag on purpose and aren't checked.
STRAIN_LAG_DEG, STRAIN_EVERY = 12.0, 5
# track_box (not handeye's; for filming): while a box is held, each arm move turns the head onto
# where the model puts the magnet, every TRACK_EVERY ticks, at most TRACK_STEP_DEG an update, by a
# search TRACK_SPAN_DEG round its aim now (aim_head_at's full grid took ~100 ms: too slow at 50 Hz)
# The search is TRACK_GRIDS, (step, span) coarse then fine, 50 poses in all. Its first form, 1 deg
# over the whole span and then quarters (370 poses), took 35 ms on the Jetson inside a 20 ms tick,
# on the very tick of the strain stop's bus read: every fifth goal came late and the next jumped,
# so every carry with a box held stuttered at 10 Hz (2026-12-14). TRACK_PHASE keeps it off that tick.
TRACK_EVERY, TRACK_STEP_DEG, TRACK_SPAN_DEG = 5, 4.0, 8.0
TRACK_GRIDS, TRACK_PHASE = ((4.0, TRACK_SPAN_DEG), (1.0, 2.0)), 2
# go_rest always runs empty (it refuses with the magnet on): nothing to swing off the magnet, so
# faster than a carry; at PICK_DPS the trip back from the basket was ~6 s of every box (2026-11-29)
REST_DPS = 45.0
# face_ik(quick=True): seeds per group, nearest the target first (head_cam.ik_down_batch chunk)
IK_QUICK_CHUNK = 8
DESCEND_MPS, PRESS_MPS, LIFT_MPS = 0.06, 0.012, 0.06
LOCK_FRAMES, LOCK_MIN_FRAMES, LOCK_MAX_SPREAD_MM = 20, 12, 8.0
LOCK_ASIDE_DEG = 40.0
BASE_SPEED_MPS = 0.05   # scripts/base.py SPEED_MPS: the speed handeye's place backs off at
MAX_RES = 4095          # scripts/head.py MAX_RES (STS3215 ticks per turn)
# Not handeye's: the base lines up a side face (PickConfig.align_base). A side face is picked
# flat only from its normal, at a reach that depends on its height (about 18-34 cm from the
# pan axis at 20 cm up, the arm model, 2026-11-28), so the wheels put the shoulder_pan axis
# there, square to the face, instead of refusing. The wheels have no feedback (time x speed),
# so each move is followed by a fresh look and lock, up to ALIGN_MAX_MOVES.
ALIGN_RADII_M = tuple(round(0.14 + 0.02 * k, 2) for k in range(11))   # 14..34 cm from the pan axis
ALIGN_OK_YAW_DEG = 5.0      # square enough to stop moving (SIDE_MAX_YAW_DEG is what it refuses)
ALIGN_MAX_MOVES = 3
# The wrist roll the last plan took per face kind ("side", "top"): tried alone first by do_plan and
# side_reach. A side face took -87 every time, and searching all 8 rolls cost 6-9 s a plan plus
# 13 s a line-up on the Jetson (2026-12-12). Emptied when the module reloads.
_LAST_ROLL = {}
# Limits on a line-up move. Taken out on 2026-11-28 and put back the same day: a face misread as
# turned 125 deg away planned a 108 deg turn and 78 cm straight back, and the robot backed its
# neck into a table the camera can't see. Backing up is the blind direction, so it gets its own
# small limit.
ALIGN_MIN_STEP_M = 0.01     # under: already there
ALIGN_MAX_BACK_M = 0.10     # PickConfig.align_max_back_m's default: the most a line-up may back up
# A marker read on a face pointing more than this far from the camera is a misread normal (the
# camera can't see a face turned away from it): look again rather than drive on it.
FACE_VIEW_MAX_DEG = 80.0
FACE_MIN_R_M, FACE_AGREE_DEG = 0.02, 20.0   # MarkerDetector's face fit: RANSAC margin, agreement
# Not handeye's: the head search. handeye swept every pan at the starting tilt before trying
# another tilt, so a marker 15 deg low was found after ~10 empty looks (24.8 s twice, 2026-11-28).
# Now: where the marker was last found first, then the grid nearest-first, measured in fields of
# view (the D435's colour image is ~69 x 42 deg, so a 25 deg pan step still overlaps).
FIND_PAN_STEPS = (0, 25, -25, 50, -50, 75, -75)
FIND_TILT_STEPS = (0, -15, 15, -30)
FIND_FOV_DEG = (69.0, 42.0)
_LAST_SEEN_HEAD = {}   # marker id -> (pan, tilt) where it was last centred, for this process
# Not handeye's: place_hover sets a box down on whatever is already at the place pose. It comes
# in this far above the place pose (the first that solves), lowers at PLACE_FEEL_MPS with the
# press joints soft, and lets go when the arm lags its goal by PLACE_CONTACT_M (it sat on
# something) or at the hover height (nothing there). Two boxes in one run stack this way, with
# no box heights known (asked for 2026-11-28).
PLACE_ABOVE_CANDS_M = (0.16, 0.13, 0.10)
FIND_SURVEY_FRAMES = 6
# A box seen only by a front marker (head_cam.PACKAGE_LOCATORS): its top is taken as this far
# above that marker's centre for the line-up, and the robot drives up at most this many times
# before saying the top marker won't read.
LOCATOR_TOP_UP_M, LOCATOR_APPROACHES = 0.03, 2
# A guessed top out of flat reach: drive up so it is this far from the pan axis (mid ALIGN_RADII_M,
# where the head looking down reads a top marker) and look again rather than give up.
LOCATOR_GUESS_R_M = 0.24
# A box lying on its side (its locator faces up): its marked side face is taken as this far under
# the locator's face for the line-up; the look after the move measures the real one.
LYING_SIDE_DOWN_M = 0.05
ANY_MARKER = -1   # entries(): every marker in the frame, whatever its id
# approach_any_marker: a marker that isn't a package's this near the pan axis is the robot's own
# (one on its body, 16 cm off and 5 cm under the arm, was "driven up to": a 101 deg turn, and
# again from there, since it went along; 2026-11-29). In reach, a drive-up couldn't help anyway.
ANY_MIN_R_M = 0.35
# A package marker this near a place spot (xy), and under the place pose's magnet + BASKET_UP_M,
# is in the robot's own basket: Pick leaves it alone (only Unload takes boxes from there). Pick's
# head search found box 10 in the basket, 16 cm out, and moved it to the other half (2026-11-29).
BASKET_R_M = 0.12
BASKET_UP_M = 0.12
LOOK_FRAME_WAIT_S = 2.0   # look_in_basket: this long for a colour/depth pair
BACK_OUT_TILT_DEG = 30.0  # the head for the back-out after a task's pick: the table, not the basket
BASKET_CARGO_R_M = 0.20   # in_basket: a box the cargo lists, this far from the spots' line
# basket_survey: a spot whose depth points stand up less than this is read empty (a box reads
# well over PLACE_DEPTH_FRAC; the bare floor of the basket near 0)
BASKET_EMPTY_FRAC = 0.15
# A package's top marker found smaller than this (px across) is too far to lock: found in a few
# frames, it gave the lock 0-3 of 20 a metre off (box 4, 8-11 px, 2026-11-28), and stepping the arm
# aside can't help that. The base drives up to it first (approach), as for a front marker.
FAR_MARKER_PX = 16.0
PLACE_FEEL_MPS, PLACE_CONTACT_M = 0.02, 0.006
# place_spots_cm indices this process put a box in: tried last, so the next box goes straight to an
# empty half (asked for 2026-11-28). Still felt for, so a half emptied by hand is found; Unload
# clears it.
_FILLED_SPOTS = set()
# What the robot carries, oldest first: [{"id": marker, "spot": place_spots_cm index or None}].
# Kept on disk (cargo_attach, the arm driver's data/cargo_<robot>.json): a restart forgot the
# box already in the basket and the next one was dropped on it (2026-11-29). Unload takes a box
# out of it; it also seeds _FILLED_SPOTS, so a restart still sends the next box to the free half.
_CARGO = []
_CARGO_FILE = [None]


def cargo_attach(path):
    """Keep the cargo in `path` (JSON), loading it the first time; the same path again is a no-op."""
    path = Path(path)
    if _CARGO_FILE[0] == path:
        return
    _CARGO_FILE[0] = path
    try:
        raw = json.loads(path.read_text())
        items = [{"id": int(e["id"]), "spot": None if e.get("spot") is None else int(e["spot"])}
                 for e in raw.get("cargo", [])]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        items = []
    _CARGO[:] = items
    _FILLED_SPOTS.clear()
    _FILLED_SPOTS.update(e["spot"] for e in _CARGO if e["spot"] is not None)


def _cargo_save():
    path = _CARGO_FILE[0]
    if path is None:
        return
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"cargo": _CARGO}, indent=1))
        tmp.replace(path)   # a reader sees the old list or the new one, never half
    except OSError as e:
        log.warning("cargo: couldn't save %s: %s", path, e)


def cargo():
    """[{"id", "spot"}], oldest first: a copy."""
    return [dict(e) for e in _CARGO]


def cargo_add(marker_id, spot):
    """A box is in one place: an older entry for the same id (picked up again from wherever it
    was, by hand or by Pick) goes first."""
    left = {e["spot"] for e in _CARGO if e["id"] == int(marker_id)}
    _CARGO[:] = [e for e in _CARGO if e["id"] != int(marker_id)]
    # the half it left is free unless another box is listed there (a half felt full stays full)
    _FILLED_SPOTS.difference_update(left - {e["spot"] for e in _CARGO})
    _CARGO.append({"id": int(marker_id), "spot": None if spot is None else int(spot)})
    if spot is not None:
        _FILLED_SPOTS.add(int(spot))
    _cargo_save()


def cargo_remove(marker_id):
    """Takes the newest entry for this box out (a stacked box is the one on top). -> its spot
    entry or None. _FILLED_SPOTS follows what is left."""
    for i in range(len(_CARGO) - 1, -1, -1):
        if _CARGO[i]["id"] == int(marker_id):
            e = _CARGO.pop(i)
            _FILLED_SPOTS.clear()
            _FILLED_SPOTS.update(x["spot"] for x in _CARGO if x["spot"] is not None)
            _cargo_save()
            return e
    return None


def cargo_clear():
    _CARGO.clear()
    _FILLED_SPOTS.clear()
    _cargo_save()


def _dist_to_polyline(p, pts):
    """Distance from 2D point p to the polyline through pts (one point: to it)."""
    p = np.asarray(p, float)
    if len(pts) == 1:
        return float(np.linalg.norm(p - pts[0]))
    best = 1e9
    for a, b in zip(pts[:-1], pts[1:]):
        ab = b - a
        t = 0.0 if not ab.any() else float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
        best = min(best, float(np.linalg.norm(p - (a + t * ab))))
    return best


def cargo_reconcile(seen, empty):
    """The startup basket look's verdict into the cargo record. seen: {spot: marker id} for the
    boxes it identified; empty: the spots it read clearly empty. A box seen goes in its spot (and
    out of any other); a listed box in a spot read empty comes out. A spot neither seen nor read
    empty (an unreadable box, the arm in the way) is left as it was, and so is an entry with no
    spot. -> (added, removed) marker ids."""
    added, removed = [], []
    for spot, mid in sorted(seen.items()):
        if not any(e["id"] == int(mid) and e["spot"] == int(spot) for e in _CARGO):
            cargo_add(int(mid), int(spot))
            added.append(int(mid))
    for e in [e for e in _CARGO if e["spot"] is not None and e["spot"] in empty and e["spot"] not in seen]:
        cargo_remove(e["id"])
        removed.append(e["id"])
    return added, removed


PLACE_TAKEN_R_M = 0.08   # place_look: a marker this near a spot's centre means a box is there
# place_look by depth, not only markers: a box set down by its side face lies with its marker
# sideways or under it, and the look saw "0 marker sightings" over a full half (2026-11-29). The
# depth points within PLACE_DEPTH_R_M of a spot: over PLACE_DEPTH_FRAC of them higher than the
# place pose's magnet less PLACE_DEPTH_BELOW_M is a box (the place pose holds a box's side face
# at about its middle, so the floor is half a box below it and a box's top well above).
PLACE_DEPTH_R_M = 0.035
# table_free_shift (not handeye's): an Unload onto the taught table pose takes the first free one
# of "here", table_spot_shift_cm left, and right, the base strafed there with the box held up. A
# spot is read from depth this far round where the box would land, TABLE_BOX_AHEAD_M past the
# plate; taken with over TABLE_TAKEN_FRAC of its points TABLE_UP_M over the table (the 20th
# percentile height round the spots), off the table with under TABLE_ON_FRAC at the table's height.
TABLE_BOX_AHEAD_M, TABLE_SPOT_R_M, TABLE_UP_M = 0.05, 0.04, 0.03
# The unload's carry rolled the wrist to hold the box highest over the table, turned at the basket:
# off since the arm reaches out over the table first and turns there (out_over, 2026-12-12)
UNLOAD_HIGH_ROLL = False
# ...and high first: up at the basket to UNLOAD_OVER_M over the hover above the table pose, out over
# the table at that height, the wrist turned there, then straight down. One joint swing from the
# basket to just over the pose cut through the table's edge (2026-12-12, servo 2 cut out).
UNLOAD_OVER_M = 0.12
# ...or the operator's own unload, replayed (configs/unload_motion.json, recorded 2026-12-12): its
# lift relative to where the pick ended, its climb, wrist turn and reach out over the table as
# recorded, at UNLOAD_REPLAY_MPS of magnet travel; then straight down onto the table pose, which
# was set under the recording's end. The strain stop guards every move of it.
UNLOAD_MOTION_FILE = "configs/unload_motion.json"
# unload_carry (asked for 2026-12-12; a joint move from the basket to over the table caught the
# table's corner): up UNLOAD_UP_M, the wrist tilted UNLOAD_TILT_DEG up, raised to UNLOAD_HIGH_DEG
# (the operator's own pose 26 cm up, 20 cm out: straight up from the basket is out of reach),
# the wrist turned to the table pose's roll there, then a straight line across at the hover's
# height (never under it) to over the table pose, and down.
UNLOAD_UP_M, UNLOAD_TILT_DEG = 0.03, 15.0
UNLOAD_HIGH_DEG = (-22.0, -63.0, 26.0, 29.0)
UNLOAD_ACROSS_MIN = 0.8   # under this share of the line solved: refused, held where it is
UNLOAD_REPLAY_MPS = 0.06
# table_align (not handeye's): before an Unload onto the taught table pose the base turns square to
# the table's near edge and drives so the edge is table_edge_cm ahead of the arm's base: the pose
# was taught from there. The edge: per TABLE_EDGE_BIN_M of sideways, the nearest point at the
# table's height (within TABLE_LEVEL_M), a line fitted; within TABLE_ALIGN_TOL_M and
# TABLE_ALIGN_TOL_DEG it stops, at most TABLE_ALIGN_TRIES looks, TABLE_ALIGN_MAX_M a move.
TABLE_EDGE_BIN_M, TABLE_LEVEL_M, TABLE_EDGE_HALF_M = 0.02, 0.015, 0.25
TABLE_ALIGN_TOL_M, TABLE_ALIGN_TOL_DEG, TABLE_ALIGN_TRIES, TABLE_ALIGN_MAX_M = 0.015, 3.0, 3, 0.50
TABLE_TAKEN_FRAC, TABLE_ON_FRAC = 0.15, 0.5   # 0.3 read a box placed there 27% up: free (2026-12-12)
# ...each spot against the table right round it, the 20th percentile height of a TABLE_RING_M ring
# (a neighbouring box in it is above that): one height for the whole view read the near spot "off
# the table", the table seeming to slope 6-13 cm across the head's view (2026-12-12)
TABLE_RING_M = (0.08, 0.14)
PLACE_DEPTH_BELOW_M = 0.01
PLACE_DEPTH_FRAC = 0.4
# ...or the top of what stands there (90th percentile) this far up from the place pose's magnet or
# higher: a box lying flat (~5 cm) never reached the share's line 1 cm under the magnet, which the
# upright side-held box hangs ~8 cm over the floor from, and read empty; box 10 went on top of
# box 6 twice. The bare floor reads -7.9 to -8.6 cm, boxes -3.7 to +1.8 (2026-12-12). Relative to
# the place pose: re-taught at another height, this moves with it.
PLACE_DEPTH_TOP_M = -0.06
# Only points a box could be: higher than this over the place pose's magnet is the robot itself
# (its arm or mast in the look: "spot 1 87% up, top +22.7 cm" on an empty half, 2026-11-29).
PLACE_DEPTH_ABOVE_M = 0.12
# A half the depth calls empty (under PLACE_DEPTH_EMPTY_FRAC up, its top below the place pose's
# magnet less PLACE_DEPTH_BELOW_M) is gone down into fast to PLACE_FAST_ABOVE_M over the release
# height, then felt for the last few cm: the whole 14 cm at PLACE_FEEL_MPS took ~7 s a box.
PLACE_DEPTH_EMPTY_FRAC = 0.1
PLACE_FAST_ABOVE_M = 0.03
# align_turn: the base also turns, so the face ends up in front of the arm (align_face_pan_deg)
# rather than beside it. A strafe alone left the box ~90 deg of pan off to the side, and the arm
# swung the whole way round holding it on the way to the place pose (2026-11-28). The turn is
# about base_link's origin, which the arm's mount (arm_xy_m) is only roughly known from, so the
# looks after each move absorb that too.
ALIGN_OK_PAN_DEG = 15.0     # the face this close to align_face_pan_deg: no turn needed
ALIGN_MIN_TURN_DEG, ALIGN_MAX_TURN_DEG = 3.0, 120.0
ALIGN_TURN_REACH = 0.75     # turned to face: this far up the reach band, to keep the base off the table
BASE_TURN_DPS = 20.0        # scripts/base.py TURN_DPS
ALIGN_TOP_PITCH_DEG = 3.0   # a top face counts as lined up with the magnet this near its taught pitch
ALIGN_BLOCKED_M = 0.02      # a line-up that moved the box less than this: the base is blocked
ALIGN_RECOVER_BACK_M, ALIGN_RECOVERIES = 0.10, 2   # blocked and not pickable: back straight off, retry
# Not handeye's: carrying a box held by a side face. The swing from the lifted pose straight to
# rest (~90 deg of pan with the shoulder and elbow folding, at PICK_DPS, the box cantilevered off
# the magnet's face) jerked the arm on the first side pick (2026-11-28). The box is pulled back
# toward the robot at the lifted height first, then every joint move that carries it is slower.
SIDE_RETRACT_M, SIDE_CARRY_DPS = 0.08, 15.0
# Not handeye's: the off-axis effector (2026-12-08) is ~110 mm of plate and magnet off the roll
# axis. Folding to the rest pose taught with the old on-axis magnet, at roll 2 deg, hung the plate
# down into the basket at 45 deg/s and snapped it (2026-12-11). Every move to rest now turns the
# wrist in place first to a rest roll chosen clear of the basket, the head mast and the arm's own
# links (safe_rest), checks the whole move, and goes no faster than these.
LONG_EE_REST_DPS, LONG_EE_ROLL_DPS = 25.0, 30.0
CARRY_TURN_UP_M = 0.10   # turn_up_high: the box this far up (as far as solves) before the wrist turns...
CARRY_TILT_DEG = 20.0    # ...or first just the wrist tilted this far up, the turn made there if it clears
SELF_CLEAR_REST_M, SELF_CLEAR_PATH_M = 0.04, 0.02   # plate/magnet from the arm's own links
# Not handeye's: the free-spot place (PickConfig.unload_target "free_spot"). There are no markers
# at a drop station and no box heights known (contact only, asked for 2026-11-28): the magnet
# comes in high enough for the tallest package (place_max_pkg_m) plus SPOT_HOVER_M over the
# table plane the depth camera found, lowers at PLACE_FEEL_MPS with the press joints soft, and
# lets go on contact (the arm lagging its goal, as place_hover) or at the floor, the shortest
# package's height (place_min_pkg_m) over the plane, whichever first.
SPOT_HOVER_M = 0.04
# close_in: the table's nearest point is brought this far from the arm's pan axis (drop_approach's
# reach_m: the side place reaches 13-37 cm over a +15 cm table), within CLOSE_TOL_M, at most
# CLOSE_MAX_M a move and CLOSE_TRIES looks; with no look point it looks out to the arm's side.
CLOSE_EDGE_R_M, CLOSE_TOL_M, CLOSE_MAX_M, CLOSE_TRIES, CLOSE_MPS = 0.14, 0.04, 0.40, 3, 0.06
CLOSE_LOOK_BEARING_DEG, CLOSE_LOOK_R_M, CLOSE_LOOK_Z_M = -90.0, 0.45, 0.10
# ...and when the segmenter sees no table where the caller said one is (a drop at a map pin: the
# pin and its height come from the saved map's surface), the flattest top round the pin within
# CLOSE_PIN_DZ_M of the pin's height stands in for the mask. seh5040 2026-12-14: the segmenter
# said "no table detected" of a plainly visible white bench, the base never moved, and from 0.76 m
# out the glossy top's depth came apart into strips with no 16 cm clear spot anywhere.
CLOSE_PIN_DZ_M = 0.12
# The held box's height known (configs/packages.yaml height_mm): the place comes in this far over
# it and lowers to this far under it (a ruler reading, and the feel lets go on contact anyway),
# instead of over the tallest package. Table B, +15 cm in the arm's frame: a 12 cm box's hover
# was out of reach; the operator set box 10 (~5.5 cm) down there with the magnet at +20 cm,
# held at the pick's own tilt (guided demo, 2026-12-07).
KNOWN_HOVER_M = 0.02
KNOWN_BELOW_M = 0.01
# ...and a table too high for the magnet face-down: the side place (place_mode "side"), the
# operator's second guided place on table B (2026-12-07). The box, held by its top, is turned
# over in the air so the magnet faces out from the arm (the side pick's pose: flange along the
# inward radial, cfg.side_pitch_deg), the box sticking out beyond it, and is lowered onto a side
# face. The magnet's centre heights over the table: in from SIDE_PLACE_HOVER_M, felt down to
# SIDE_PLACE_FLOOR_M, solving at least to SIDE_PLACE_CONTACT_M. The guided one let go at 7 cm.
# Not SIDE_HOVER_M: under that name this overwrote the side PICK's 3 cm hover, and the pick came
# in 11 cm along one wrist pose and refused "the approach ... isn't solvable" (2026-12-12).
SIDE_PLACE_HOVER_M, SIDE_PLACE_CONTACT_M, SIDE_PLACE_FLOOR_M = 0.11, 0.07, 0.03
SIDE_TURN_UP_M = 0.05     # the turn-over pose: this far over the hover, clear of the table
SPOT_FRAMES = 3                  # depth frames the survey takes the median of (D435 speckle)
SPOT_LOOK_BELOW_M = 0.08         # no look point given: this far under the table pose's magnet
SPOT_LOOK_AHEAD_M = (0.30, 0.0, -0.10)   # ...and no table pose either: in front, below the arm
# The sweep (PickConfig.surface_sweep_deg): with no look point given, the head looks round the arm at
# these bearings (deg from straight ahead, + left), this far out from the pan axis, ahead first. One
# look at the taught table pose missed a table right in front of the robot, and at the pose's -71 deg
# of head pan misread the table it did see by ~13 cm (2026-12-07); the front looks need the least pan.
# Not to the left: the arm sits on the robot's right side and a look there only finds the basket's rim
# and floor (the head's pan stops at -0.7 deg that way; 2026-12-07's dumps).
SPOT_SWEEP_DEG = (0.0, -30.0, -60.0, -90.0)
SPOT_SWEEP_R_M = 0.25
# Every survey look's depth frame, head angles and look point, for working out offline why a look
# found no spot (the newest SPOT_DUMP_KEEP; a 7-look sweep is ~5 MB). Off when the dir can't be made.
SPOT_DUMP_DIR = REPO / "data" / "surface_looks"
SPOT_DUMP_KEEP = 42


@dataclasses.dataclass
class PickConfig:
    """handeye pick's command-line options (handeye.py main(), the `pick` parser), same defaults."""
    marker_m: float = 0.020
    magnet_on_mm: float = CONTACT_ABOVE_M * 1000
    press_mm: float = PRESS_BELOW_M * 1000
    press_torque: int = PRESS_TORQUE
    base_back_cm: float = 0.0   # handeye --base-back-cm: no wheels in a pick unless asked (2026-11-20)
    lift_tilt_deg: float = LIFT_TILT_DEG
    pull_in_cm: float = PULL_IN_CM
    pull_in_off_flat_deg: float = PULL_IN_OFF_FLAT_DEG
    wrist_torque: int = WRIST_COMPLY_TORQUE
    track_box: bool = False   # not handeye's: the head follows a held box through each arm move (filming)
    pitch_deg: float = PICK_PITCH_DEG
    side_pitch_deg: float | None = None   # None: the mean of the taught side flat poses, else 0
    side_press_mm: float = SIDE_PRESS_MM
    radial_mm: float = 1.0
    top_left_mm: float = 0.0   # not handeye's: a top face's target this far left (seen from the arm)...
    top_up_mm: float = 0.0     # ...and this far higher (a box in the basket, arm_end_v9: 2026-12-12)
    table_align: bool = False          # table_align before an Unload onto the taught table pose
    table_edge_cm: float = 31.0        # ...the table's near edge this far ahead of the arm's base
    table_spot_shift_cm: float = 0.0   # table_free_shift's spots either side; 0: the taught pose only
    # unload onto the table pose: the base back this far before the box is lifted, and forward the
    # same once it is raised, so the lift is clear of the table's edge (asked for 2026-12-16)
    unload_back_cm: float = 0.0
    table_back_cm: float = 0.0   # not handeye's: unload onto the table pose from this far back (base), then in
    # not handeye's: [x_cm, y_cm, roll_deg, radial_mm, left_mm, up_mm] rows, each measured by touch
    # samples about that point at that roll; a top face takes the nearest row's roll and aim
    top_aims: list | None = None
    top_roll_deg: float | None = None   # not handeye's: a top face only at this wrist roll (the offsets' own)
    head: tuple = PICK_HEAD
    # not handeye's (2026-12-14, for speed): start() ramps the head onto `head` at this speed, by
    # distance, and settles SEARCH_SETTLE_S, instead of handeye's fixed 2 s ramp and 0.5 s settle:
    # 2.5 s at the start of every pick, unload and drop, for the ~25 deg from the nav pose.
    # None: handeye's (the tests that hold PickCore to handeye's writes).
    head_ramp_dps: float | None = None
    side_aim_mm: float = 0.0   # not handeye's: a side face's target this far deeper, along its normal
    side_up_mm: float = 0.0    # not handeye's: ...and this far higher, up the face
    place_hover: bool = False  # not handeye's: release at the hover above the place pose, no descent
    side_hold_check: bool = False   # not handeye's: pull back and look before lifting a side face (side_held)
    side_feel_mm: float = 0.0       # not handeye's: press a side face until it touches, up to this far past it
    place_spots_cm: tuple = ((0.0, 0.0),)   # place_hover's spots: (dx, dy) cm from the place pose, in order
    place_look: bool = False   # not handeye's: look in the basket before placing (look_in_basket)
    # not handeye's (2026-11-29, for speed): yes/no reach checks by the quick IK search and paths
    # solved on from their last pose (face_ik), and go_rest at rest_dps. Off, every solve and the
    # trip to rest are handeye's own (the tests that hold PickCore to handeye's writes).
    # not handeye's (2026-11-29): Pick leaves a package in the robot's own basket alone (in_basket)
    skip_basket: bool = True
    fast_ik: bool = True
    rest_dps: float = REST_DPS
    place_release_cm: float | None = None   # place_hover lets go this high over the place pose (None: the hover)
    approach_any_marker: bool = False   # not handeye's: any ArUco marker, not a package's, is driven up to
    # not handeye's: let the wheels square the base up to a side face (cmd_vel, strafing; off
    # unless asked, as base_back_cm), and the arm base's heading on the robot for that move
    # (the hand-eye head model at the nav pose puts it at -0.1 deg, 2026-11-28)
    align_base: bool = False
    arm_yaw_deg: float = 0.0
    align_turn: bool = False            # turn the base too: the face in front of the arm
    align_face_pan_deg: float = 0.0     # where "in front" is: the bearing from the pan axis
    # a side face out of reach front-on (the bumper against the table): lined up again with it at
    # this bearing instead, the robot side-on to the table. None: never. -102 is where the
    # operator posed the arm on a box 33 cm in (2026-12-12)
    align_side_pan_deg: float | None = None
    align_top_pan_deg: float | None = None   # a top face's bearing instead (None: align_face_pan_deg)
    arm_xy_m: tuple = (0.0, 0.0)        # the arm base's origin in base_link (the turn's lever arm)
    # A longer line-up move is refused: drive nearer by hand. 0.90, not 0.60: task_manager stops
    # Nav2 and picks from where it first sees the box within EARLY_PICK_M (1.0 m), and box 10
    # seen 0.99 m off wanted 82 cm and failed the demo's first pick (seh5040, 2026-12-14). Each
    # move is followed by a fresh look (ALIGN_MAX_MOVES), so a long one is corrected on the way.
    align_max_move_m: float = 0.90
    align_max_back_m: float = ALIGN_MAX_BACK_M   # the backward part of one, after its turn
    # The line-up's wheel speeds (drive_xy: the arm at rest, the magnet off, nothing held). The
    # moves close on odometry and slow down for the last few cm (pick_ros.CmdVelBase), so the
    # top speed mostly sets how long the middle takes: a 40 cm line-up is 8 s at handeye's 5 cm/s.
    # The back-offs with a box held keep BASE_SPEED_MPS.
    align_mps: float = BASE_SPEED_MPS
    align_turn_dps: float = BASE_TURN_DPS
    # not handeye's: where Unload sets the package down. "free_spot": a free spot on the table the
    # head camera finds (surface_spot.py), the taught table pose only if it finds no table there;
    # "table_q": the taught pose always
    unload_target: str = "free_spot"
    surface_look_m: tuple | None = None   # where the head looks for the table (arm frame); None: see SPOT_LOOK_*
    # ...or, with none given, look round the arm at these bearings (SPOT_SWEEP_*); empty: the one look
    surface_sweep_deg: tuple = SPOT_SWEEP_DEG
    surface: dict | None = None           # surface_spot.DEFAULTS overrides (radius_m, edge_m, ...)
    close_in: bool = True                 # unload: look for the table, move up to it (close_in)
    place_cls: str = "table"              # the surface class the unload asks the segmenter for
    place_max_pkg_m: float = 0.12         # the tallest package: the hover clears it
    place_min_pkg_m: float = 0.03         # the shortest: the magnet never goes nearer the table
    # which way the held package's top marker ends up (M2): None keeps the roll it was picked
    # with; "away" its top edge pointing away from the arm's base (upright read from the robot,
    # or the aisle it stands in), "toward" the reverse, or a heading in degrees in the arm frame
    place_marker_up: str | float | None = None
    # not handeye's (2026-12-08): the off-axis magnet effector makes the wrist roll choose where
    # the magnet lands, so the plan tries a fixed grid of rolls (not one relative to wherever the
    # wrist was left: the same box gets the same roll) and keeps the best that solves and clears
    # the head mast and the basket. Off, or with the magnet on the roll axis (no tool offset), it
    # plans at the current roll only, as handeye does.
    roll_search: bool = True
    roll_step_deg: float = 30.0
    roll_full_max: int = 3          # full plans (high/hover/contact/path) for the best this many
    roll_home_deg: float = 0.0      # where the magnet leads hang slack: a small pull back to it
    roll_w_out: float = 1.0         # magnet swung out from the base, the wrist inboard of it
    roll_w_margin: float = 3.0      # per radian of joint-limit margin under 20 deg
    roll_w_home: float = 0.15       # per radian from roll_home_deg
    mast_clear_m: float = 0.06      # the effector stays this far from the head mast's axis
    # the basket as a box about its floor point (basket_centre), arm-frame axes: half its size
    # along x and y, and its rim's height over the floor. A GUESS from the place spots (+-15.5 cm
    # apart in y), not measured: set them from the real basket.
    basket_half_m: tuple = (0.09, 0.20)
    basket_rim_m: float = 0.10


@dataclasses.dataclass
class PickPoses:
    """What cmd_pick loads from the calibration directory: the touch samples (IK seeds), the
    taught flat poses (side pitch), the rest and place poses, and the joint limits."""
    samples: list
    flat_poses: list
    rest_q: np.ndarray | None
    place_q: np.ndarray | None
    lo: np.ndarray
    hi: np.ndarray
    head_lim: dict
    table_q: np.ndarray | None = None   # Unload's table pose (pick_table_pose.json); not handeye's
    place_time: str | None = None       # when the place pose was taught ("YYYY-MM-DD HH:MM:SS")
    table_time: str | None = None       # ...and the table pose


# The off-axis magnet effector went on 2026-12-08. A pose taught before then held the old magnet
# on the roll axis, MAGNET_FACE_M down it: that is where its magnet point WAS, whatever the new
# tool model makes of the same joint angles (66 mm away).
EFFECTOR_SINCE = "2026-12-08"


def arm_limits(cal):
    """handeye.arm_limits, from the calibration JSON instead of a bus: the calibrated range in
    radians, 2 deg inside the stops."""
    lo, hi = [], []
    for j in ARM:
        c = cal[j]
        mid = (c["range_min"] + c["range_max"]) / 2
        lo.append(np.radians((c["range_min"] - mid) * 360 / MAX_RES + 2))
        hi.append(np.radians((c["range_max"] - mid) * 360 / MAX_RES - 2))
    return np.array(lo), np.array(hi)


def head_limits(cal):
    """head.limits, from the calibration JSON: degrees round the mid, 2 deg inside the stops."""
    out = {}
    for m in HEAD:
        c = cal[m]
        mid = (c["range_min"] + c["range_max"]) / 2
        out[m] = ((c["range_min"] - mid) * 360 / MAX_RES + 2, (c["range_max"] - mid) * 360 / MAX_RES - 2)
    return out


def load_robot(calib_dir=CALIBRATION_DIR, arm_id="sortbots_arm", head_id="sortbots_head"):
    """(kin, headcam, poses) from a lerobot-style calibration tree (default: the repo's copy,
    configs/calibration/robots/{so_follower,sortbots_head}). The joint offsets are passed to
    SO101Kin explicitly, so HF_LEROBOT_CALIBRATION doesn't have to point here."""
    root = Path(calib_dir) / "robots"
    arm_dir, head_dir = root / "so_follower", root / "sortbots_head"
    # the off-axis effector's offset from the same tree, like the joint offsets (2026-12-08)
    kin = SO101Kin(offsets=so101_kin.load_offsets(arm_dir / f"{arm_id}_kin_offsets.json"),
                   tool=so101_kin.load_tool(arm_dir / "sortbots_tool.json"))
    if not np.any(kin.off):  # cmd_pick refuses the same way
        raise RuntimeError("no arm joint offsets saved: run `handeye solve` first")
    hc = head_cam.HeadCam.load(head_dir / f"{head_id}_camera.json")
    lo, hi = arm_limits(json.loads((arm_dir / f"{arm_id}.json").read_text()))
    # the end effector's own stop narrows the wrist roll (so101_kin.load_roll_range)
    rr = so101_kin.load_roll_range(arm_dir / "sortbots_tool.json")
    if rr is not None:
        lo[4], hi[4] = max(lo[4], math.radians(rr[0])), min(hi[4], math.radians(rr[1]))
    head_lim = head_limits(json.loads((head_dir / f"{head_id}.json").read_text()))

    def jload(name, default):
        p = head_dir / name
        return json.loads(p.read_text()) if p.is_file() else default
    rest, place = jload("pick_rest_pose.json", None), jload("pick_place_pose.json", None)
    table = jload("pick_table_pose.json", None)
    poses = PickPoses(samples=jload("handeye_samples.json", []), flat_poses=jload("pick_flat_poses.json", []),
                      rest_q=None if rest is None else np.radians(rest["arm_deg"]),
                      place_q=None if place is None else np.radians(place["arm_deg"]),
                      lo=lo, hi=hi, head_lim=head_lim,
                      table_q=None if table is None else np.radians(table["arm_deg"]),
                      place_time=None if place is None else place.get("time"),
                      table_time=None if table is None else table.get("time"))
    return kin, hc, poses


# ---- the marker: handeye.Camera.markers / face_normal on plain arrays --------------------------
class MarkerDetector:
    """ArUco DICT_4X4_50 markers in a colour frame, measured with the aligned depth: handeye's
    Camera.markers and Camera.face_normal, given arrays instead of a pyrealsense2 pipeline."""

    def __init__(self, marker_m=0.020):
        import cv2
        self.cv2, self.marker_m = cv2, marker_m
        self.want = None  # marker ids that get the depth plane fit + target; None = all
        a = cv2.aruco
        table = a.getPredefinedDictionary(a.DICT_4X4_50)
        # both OpenCV aruco APIs, as nodes/package_vision.py: ArucoDetector from 4.7 on
        new_api = hasattr(a, "ArucoDetector")
        params = a.DetectorParameters() if new_api else a.DetectorParameters_create()
        # handeye's setting, kept: 2 cm markers are ~30-60 px across, subpixel corners matter for
        # PnP. (package_vision found it a no-op in OpenCV >= 4.7 and refines by cornerSubPix
        # itself; that would change the numbers handeye was tuned with, so not here.)
        params.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
        if new_api:
            det = a.ArucoDetector(table, params)
            self._detect = det.detectMarkers
        else:
            self._detect = lambda img: a.detectMarkers(img, table, parameters=params)

    def markers(self, color, depth, K, dist=None):
        """handeye Camera.markers: {id: {"px", "depth_pt", "pnp_pt", "size_px", "normal",
        "target_pt", ("centre", "R")}}, colour optical frame, metres; and the raw corners, ids."""
        cv2 = self.cv2
        K = np.asarray(K, float)
        dist = np.zeros(5) if dist is None else np.asarray(dist, float)
        fx, fy, ppx, ppy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        corners, ids, _ = self._detect(color)
        out = {}
        if ids is None:
            return out, corners, ids
        h = self.marker_m / 2
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        for c, i in zip(corners, ids.ravel()):
            q = c.reshape(4, 2)
            u, v = q.mean(0)
            # depth: median over the marker's inner half (handeye: the edge pixels mix in
            # whatever is behind)
            r = max(2, int(np.linalg.norm(q[0] - q[2]) / 6))
            win = depth[int(v) - r:int(v) + r + 1, int(u) - r:int(u) + r + 1]
            win = win[(win > 0.1) & (win < 3.0)]
            dpt = None
            if win.size > 0.3 * (2 * r + 1) ** 2:
                # rs2_deproject_pixel_to_point with the D435 colour stream's all-zero distortion
                # (handeye.face_normal relies on the same): plain pinhole
                z = float(np.median(win))
                dpt = [(float(u) - ppx) / fx * z, (float(v) - ppy) / fy * z, z]
            ok, rvec, tvec = cv2.solvePnP(obj, q.astype(np.float32), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            size_px = float(np.linalg.norm(q[0] - q[2]) / 1.414)
            m = {"px": [float(u), float(v)], "depth_pt": dpt,
                 "pnp_pt": [float(t) for t in tvec.ravel()] if ok else None, "size_px": size_px,
                 "normal": None, "target_pt": None}
            centre = dpt if dpt is not None else m["pnp_pt"]
            if ok and centre is not None and (self.want is None or int(i) in self.want):
                R = cv2.Rodrigues(rvec)[0]
                # the face's plane halfway to the target, not round the marker (handeye: the
                # marker sits near a corner of its face; a box round it takes in the table)
                tim = head_cam.target_in_marker(self.marker_m, head_cam.target_offset(i))
                mid = np.asarray(centre) + R @ (tim / 2)
                um, vm = fx * mid[0] / mid[2] + ppx, fy * mid[1] / mid[2] + ppy
                n = self.face_normal(depth, um, vm, size_px, K)
                # Not handeye's: the same plane fitted round the marker; if the two disagree by
                # over FACE_AGREE_DEG, one window is on bad depth, and one RANSAC plane over the
                # whole stretch from the marker to the target is taken instead. Box 4 a metre off
                # (an 8 px marker) put its halfway window on the steel disc, whose depth is noise:
                # the face read 115 deg from the camera, the marker's own window 55 (2026-11-28).
                # (The marker's PnP tilt can't referee: at 11 px it can be 70+ deg out.)
                n_m = self.face_normal(depth, u, v, size_px, K) if n is not None else None
                if n is not None and n_m is not None and \
                        math.degrees(math.acos(min(1.0, abs(float(n @ n_m))))) > FACE_AGREE_DEG:
                    r_px = max(1.2 * size_px, fx * FACE_MIN_R_M / max(0.1, float(mid[2])))
                    ut, vt = (2 * um - u, 2 * vm - v)   # the target's pixel: mid is halfway to it
                    n = self.face_normal_ransac(depth, min(u, ut) - r_px, max(u, ut) + r_px,
                                                min(v, vt) - r_px, max(v, vt) + r_px, K)
                if n is not None:
                    R = head_cam.align_z_facing(R, n, centre)
                m["normal"] = [float(x) for x in R[:, 2]]
                m["centre"], m["R"] = [float(x) for x in centre], R.tolist()
                m["target_pt"] = [float(x) for x in np.asarray(centre) + R @ tim]
            out[int(i)] = m
        return out, corners, ids

    @staticmethod
    def face_normal_ransac(depth, u0, u1, v0, v1, K, inlier_m=0.004, iters=80):
        """Unit normal of the dominant plane in the pixel box [u0, u1] x [v0, v1] (not handeye's):
        RANSAC on 3 points, then head_cam.plane_fit on the inliers. Seeded, so a frame always
        gives the same answer. None if too few points."""
        fx, fy, ppx, ppy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        h, w = depth.shape
        u0, u1, v0, v1 = max(0, int(u0)), min(w, int(u1) + 1), max(0, int(v0)), min(h, int(v1) + 1)
        if v1 - v0 < 4 or u1 - u0 < 4:
            return None
        step = max(1, int(math.sqrt((u1 - u0) * (v1 - v0) / 900)))
        z = depth[v0:v1:step, u0:u1:step]
        vv, uu = np.mgrid[v0:v1:step, u0:u1:step]
        ok = (z > 0.1) & (z < 3.0)
        if ok.sum() < 50:
            return None
        z, uu, vv = z[ok], uu[ok], vv[ok]
        pts = np.stack([(uu - ppx) / fx * z, (vv - ppy) / fy * z, z], 1)
        rng = np.random.default_rng(0)
        best = None
        for _ in range(iters):
            a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            inl = np.abs((pts - a) @ n) < inlier_m
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < 30:
            return None
        return head_cam.plane_fit(pts[best], inlier_m)[1]

    @staticmethod
    def face_normal(depth, u, v, size_px, K):
        """handeye Camera.face_normal: unit normal of the surface round pixel (u, v), from depth,
        a box 2.4 marker-widths wide; None if too few points or the box is off the image."""
        fx, fy, ppx, ppy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        r = int(1.2 * size_px)
        h, w = depth.shape
        v0, v1, u0, u1 = max(0, int(v) - r), min(h, int(v) + r), max(0, int(u) - r), min(w, int(u) + r)
        if v1 - v0 < 4 or u1 - u0 < 4:
            return None
        z = depth[v0:v1:2, u0:u1:2]
        vv, uu = np.mgrid[v0:v1:2, u0:u1:2]
        ok = (z > 0.1) & (z < 3.0)
        if ok.sum() < 50:
            return None
        z, uu, vv = z[ok], uu[ok], vv[ok]
        pts = np.stack([(uu - ppx) / fx * z, (vv - ppy) / fy * z, z], 1)
        return head_cam.plane_fit(pts)[1]


def consolidate(ents, marker_m, from_top_edge=head_cam.TARGET_FROM_TOP_EDGE_M):
    """handeye.consolidate: one target from several frames of one marker, the median centre and
    median face orientation first, THEN the target out along the face. -> (target, normal,
    centre spread mm, normal spread deg), camera frame; None if no frame had an orientation.
    from_top_edge: the package's layout (head_cam.target_offset of its marker)."""
    ents = [m for m in ents if m.get("R") is not None]
    if not ents:
        return None
    C = np.array([m["centre"] for m in ents])
    Rs = np.array([m["R"] for m in ents])
    c = np.median(C, 0)
    n = np.median(Rs[:, :, 2], 0)
    n /= np.linalg.norm(n)
    x = np.median(Rs[:, :, 0], 0)
    x -= n * (x @ n)
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(n, x), n], 1)
    spread_c = float(np.median(np.linalg.norm(C - c, axis=1)) * 1000)
    spread_n = float(np.degrees(np.median(np.arccos(np.clip(Rs[:, :, 2] @ n, -1, 1)))))
    return c + R @ head_cam.target_in_marker(marker_m, from_top_edge), n, spread_c, spread_n


def aim_corrected(p, radial_m):
    """handeye cmd_pick.aim_corrected: shift a target along the horizontal line from the
    shoulder_pan axis through it, negative = toward the base."""
    d = np.array([p[0] - head_cam.PAN_AXIS_X_M, p[1]])
    n = np.linalg.norm(d)
    if n < 1e-6 or radial_m == 0.0:
        return p
    return p + np.array([*(d / n * radial_m), 0.0])


def face_elev(n):
    """Degrees a face's normal points above level."""
    return math.degrees(math.asin(max(-1.0, min(1.0, float(n[2])))))


def side_yaw(p, n):
    """Signed degrees from a side face's level normal round to the direction back to the
    shoulder_pan axis, seen from above: + = the box has to turn counter-clockwise to face it."""
    want = -head_cam.arm_radial(p)
    nh = n[:2] / max(1e-6, np.linalg.norm(n[:2]))
    return math.degrees(math.atan2(float(nh[0] * want[1] - nh[1] * want[0]), float(nh @ want)))


def classify_face(p, n):
    """handeye cmd_pick.classify_face: (("top", up) or ("side", the normal turned into the arm's
    plane), None) or (None, why) for a slanted face or a side face not facing the arm."""
    elev = face_elev(n)
    if elev >= 90.0 - FACE_TOP_DEG:
        return ("top", np.array([0.0, 0.0, 1.0])), None
    if abs(elev) > FACE_SIDE_DEG:
        return None, f"the marked face is slanted ({elev:.0f} deg up): only a top or a side face can be picked"
    rad = head_cam.arm_radial(p)
    signed = side_yaw(p, n)
    yaw = abs(signed)
    if yaw > SIDE_MAX_YAW_DEG:
        way = "counter-clockwise" if signed > 0 else "clockwise"
        return None, (f"the marked side faces {yaw:.0f} deg away from the arm (max {SIDE_MAX_YAW_DEG:.0f}): turn "
                      f"the box {yaw:.0f} deg {way} (seen from above) so that side faces the arm's base")
    ax = np.array([-rad[0] * math.cos(math.radians(elev)), -rad[1] * math.cos(math.radians(elev)),
                   math.sin(math.radians(elev))])
    if yaw > 4.0:
        log.info("side face %.0f deg off the arm's plane: approaching square to the arm instead", yaw)
    return ("side", ax), None


class _MagnetLink:
    """handeye.MagnetLink over the Magnet interface: the magnet as the board reports it, not as
    last commanded. Reconnecting and draining the board's own lines are the node's job now
    (status() answers None while it can't say)."""

    def __init__(self, magnet, say, clock):
        self.magnet, self.say, self.clock = magnet, say, clock
        self.on = False
        self.t0 = self.armed_at = self.polled = 0.0

    def _call(self, fn):
        try:
            return fn()
        except Exception as e:  # a driver that raises is a board that can't say
            self.say(f"magnet: {e}", 1e9)
            return None

    def poll(self):
        if not self.magnet:
            return None
        s = self._call(self.magnet.status)
        if s is None:
            return None
        self.polled = self.clock.monotonic()
        actual = s == "ON"
        if self.on and not actual:
            self.say("magnet board reports OFF (it reset or timed out)", 1e9)
        self.on = actual
        return actual

    def set(self, on, settle_s=0.15):
        if not self.magnet:
            return None
        self._call(lambda: self.magnet.on(MAGNET_ON_S) if on else self.magnet.off())
        if not on:
            self.on = False  # else the poll below calls a commanded release "reports OFF (it reset)"
        else:
            self.armed_at = self.t0 = self.clock.monotonic()
        self.clock.sleep(settle_s)  # a reset from the coil's inrush shows up within this
        actual = self.poll()
        if actual is not None and actual != on:
            self.say(f"magnet did NOT turn {'on' if on else 'off'}: the board reports {'on' if actual else 'off'}", 1e9)
        elif actual is not None:
            self.say(f"magnet {'ON' if on else 'OFF'} (confirmed by the board)")
        return actual

    def rearm_if_due(self):
        if self.magnet and self.on and self.clock.monotonic() - self.armed_at > MAGNET_REARM_S:
            self._call(self.magnet.rearm)
            self.armed_at = self.clock.monotonic()


class PickCore:
    """handeye cmd_pick's pick-and-place steps as methods; `st` keeps cmd_pick's state keys."""

    MOVING_FLAGS = ("MOVING", "DESCENDING", "PRESSING", "LIFTING", "SEARCHING")

    def __init__(self, io, cam, magnet, base, kin, headcam, poses, cfg=None, *, abort=None, report=None,
                 clock=time, detector=None, seg=None):
        # configs/packages.yaml, re-read (if it changed) once per pick: arm_driver builds a
        # PickCore per pick, so a box added from the operator view needs no restart
        head_cam.refresh_packages()
        self.io, self.cam, self.base, self.kin, self.hc = io, cam, base, kin, headcam
        self.seg = seg   # not handeye's: SurfaceSeg, seg.mask(cls) -> (HxW bool or None, why)
        self.cfg = cfg or PickConfig()
        self.poses = poses
        self.abort = abort or threading.Event()
        self.report = report or (lambda phase, note, **extra: None)
        self.clock = clock
        self.lo, self.hi, self.head_lim = poses.lo, poses.hi, poses.head_lim
        self._detector = detector
        self.marker_id = 10
        # not handeye's: several packages to look for at once (auto_pick/unload with no id); the
        # search finds any of them and picks one (find_marker), st["visible"] what it saw
        self.find_ids = None
        self.find_seen = True   # find_marker: False when its search saw nothing (it still returns True)
        # cmd_pick 1456-1460: the touches are IK seeds; side faces get their own fold of the arm
        self.seeds = [np.radians(s["arm_deg"]) for s in poses.samples]
        self.side_seeds = [np.radians([0, l_, e_, w_, 0]) for l_ in (-40, 0, 30, 60) for e_ in (-60, 0, 40, 80)
                           for w_ in (-60, -20, 20)]
        if self.cfg.side_pitch_deg is None:  # cmd_pick 1576-1579
            side_taught = [r["model_pitch_deg"] for r in poses.flat_poses
                           if r.get("face") == "side" and abs(r["model_pitch_deg"]) < 20.0]
            self.cfg = dataclasses.replace(self.cfg, side_pitch_deg=float(np.mean(side_taught)) if side_taught else 0.0)
        self.mag = _MagnetLink(magnet, self.say, clock)
        self.st = {"arm_held": False, "locked": None, "plan": None, "state": "lock", "flag": "FREE",
                   "face": "top", "axis": np.array([0.0, 0.0, 1.0]), "high_m": HIGH_M, "hover_m": HOVER_M,
                   "pitch_top": None, "pitch_app": None, "rest_q": poses.rest_q, "place_q": poses.place_q,
                   "lift_tilt_rad": 0.0, "table_q": poses.table_q, "boxes": {}}
        self.head_goal = None
        self.unloading = False   # unload(): no pull-in, the table pose, no base move
        self.unload_spot = None   # unload(): the place spot the cargo says the box is in
        self.backs_out = False    # the caller drives the base back after (do_place: no return)
        self._reported = None
        self._ik_memo = {}
        # the taught rest pose with a wrist roll that keeps the off-axis plate clear (LONG_EE_*)
        self.st["rest_q"] = self.safe_rest(poses.rest_q)

    # ---- reporting (cmd_pick say / publish) -------------------------------------------------
    def _boxes(self):
        """The packages this run knows of, in order, for the page: [{"id", "state"}], state one of
        seen / next / picking / placed / picked / failed."""
        return [{"id": int(i), "state": s_} for i, s_ in self.st["boxes"].items()]

    def box(self, marker_id, state):
        """Set a package's state for the page, and report it now."""
        self.st["boxes"][int(marker_id)] = state
        self.report(self.st["flag"], "", state=self.st["state"], magnet=self._mag_str(), boxes=self._boxes(),
                    marker=self.marker_id)

    def say(self, text, secs=8.0):
        self.report(self.st["flag"], text, state=self.st["state"], secs=secs, magnet=self._mag_str(),
                    boxes=self._boxes(), marker=self.marker_id)
        self._reported = (self.st["flag"], self.st["state"])

    def publish(self):
        """cmd_pick.publish, minus the page: a report when the flag or state changed."""
        key = (self.st["flag"], self.st["state"])
        if key != self._reported:
            self._reported = key
            self.report(key[0], "", state=key[1], magnet=self._mag_str(), boxes=self._boxes(), marker=self.marker_id)

    def _mag_str(self):
        return None if not self.mag.magnet else ("ON" if self.mag.on else "OFF")

    @property
    def detector(self):
        if self._detector is None:
            self._detector = MarkerDetector(self.cfg.marker_m)
        return self._detector

    # ---- the arm -----------------------------------------------------------------------------
    def arm_q(self):
        pos = self.io.read()
        return np.radians([pos[j] for j in ARM])

    def head_now(self):
        pos = self.io.read()
        return {m: pos[m] for m in HEAD}

    def hold(self, on=True):
        """cmd_pick.hold(True). Freeing the arm is the node's business, not the pick's."""
        if on:
            self.io.hold(ARM)
        self.st["arm_held"] = on
        if self.st["flag"] in ("FREE", "HELD", "ABORTED"):
            self.st["flag"] = "HELD" if on else "FREE"

    def _aborted(self):
        """cmd_pick move loops on any key: hold where it is (goal = present, torque on)."""
        self.io.hold(ARM)
        self.st["flag"] = "ABORTED"
        self.say("ABORTED: holding where it is", 1e9)
        return False

    def _strain_watch(self):
        """A move's strain stop (STRAIN_LAG_DEG): called each tick with the goal just written
        (joint -> deg), -> (joint, degrees behind) once a joint is held back, else None. Off while
        the torque is lowered (torque_limit)."""
        w = {"n": 0, "base": None, "hits": 0}

        def check(goal):
            w["n"] += 1
            if w["n"] % STRAIN_EVERY or getattr(self, "_soft", False):
                return None
            pos = self.io.read()
            lag = {j: abs(float(goal[j]) - float(pos[j])) for j in ARM}
            if w["base"] is None:
                w["base"] = lag
                return None
            over = [(j, lag[j] - w["base"][j]) for j in ARM if lag[j] - w["base"][j] > STRAIN_LAG_DEG]
            w["hits"] = w["hits"] + 1 if over else 0
            return max(over, key=lambda t: t[1]) if w["hits"] >= 2 else None
        return check

    def _strained(self, hit):
        """The strain stop's end of a move: held where it is, said, False."""
        self.freeze()
        self.st["flag"] = "ABORTED"
        self.say(f"STOPPED: the {hit[0].replace('_', ' ')} joint is {hit[1]:.0f} deg behind where it was sent: "
                 "it's against something. Holding where it is", 1e9)
        return False

    def _track(self, goal_deg, tick):
        """track_box: the head a step onto the magnet at goal_deg (joint -> deg), while holding."""
        if not self.cfg.track_box or self.st.get("state") != "holding" or tick % TRACK_EVERY != TRACK_PHASE:
            return
        hc, hg = self.hc, self.head_goal or self.head_now()
        p = self.kin.tool_point(np.radians([goal_deg[j] for j in ARM]), self.hc.magnet_m)

        def miss(pan, tilt):
            T = hc.matrix(pan, tilt)
            d = p - T[:3, 3]
            return 1.0 - float(T[:3, 2] @ d) / float(np.linalg.norm(d))
        (plo, phi), (tlo, thi) = self.head_lim["head_pan"], self.head_lim["head_tilt"]
        best = (miss(hg["head_pan"], hg["head_tilt"]), hg["head_pan"], hg["head_tilt"])
        for step, span in TRACK_GRIDS:
            c_p, c_t = best[1], best[2]
            for pan in np.arange(max(plo, c_p - span), min(phi, c_p + span) + 1e-9, step):
                for tilt in np.arange(max(tlo, c_t - span), min(thi, c_t + span) + 1e-9, step):
                    e = miss(pan, tilt)
                    if e < best[0]:
                        best = (e, float(pan), float(tilt))
        goal = {"head_pan": hg["head_pan"] + float(np.clip(best[1] - hg["head_pan"], -TRACK_STEP_DEG, TRACK_STEP_DEG)),
                "head_tilt": hg["head_tilt"] + float(np.clip(best[2] - hg["head_tilt"], -TRACK_STEP_DEG, TRACK_STEP_DEG))}
        self.io.write(goal)
        self.head_goal = goal

    def move_to(self, q_goal, label, dps=PICK_DPS):
        """cmd_pick.move_to: joint-interpolated, smoothstep, 50 Hz; abort holds. True if arrived.
        Not handeye's: a joint held back stops it (_strain_watch), False."""
        strain = self._strain_watch()
        start = dict(zip(ARM, np.degrees(self.arm_q())))
        goal = dict(zip(ARM, np.degrees(q_goal)))
        dur = max(0.5, max(abs(goal[j] - start[j]) for j in ARM) / dps)
        self.st["flag"] = label
        t0, tick = self.clock.monotonic(), 0
        while True:
            s_ = min(1.0, (self.clock.monotonic() - t0) / dur)
            s_ = s_ * s_ * (3 - 2 * s_)
            cmd = {j: start[j] + (goal[j] - start[j]) * s_ for j in ARM}
            self.io.write(cmd)
            tick += 1
            self._track(cmd, tick)
            if self.abort.is_set():
                return self._aborted()
            hit = strain(cmd)
            if hit:
                return self._strained(hit)
            self.mag.rearm_if_due()
            self.publish()
            if s_ >= 1.0:
                self.clock.sleep(0.4)
                return True
            self.clock.sleep(0.02)

    def move_path(self, zq, label, mps, stop_when=None):
        """cmd_pick.move_path: one continuous move through straight()'s (key, q) poses, timed by
        the magnet's travel at `mps`, eased at the two ends; abort holds. True if arrived.
        stop_when (not handeye's): called each tick with the goal just written (degrees); True
        holds the arm where it is and ends the move early, still True."""
        if not zq:
            return True
        q0 = self.arm_q()
        qr = [q0] + [q for _, q in zq]
        pts = np.array([self.kin.tool_point(q, self.hc.magnet_m) for q in qr])
        qs = np.degrees(np.array(qr))
        cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        dur = max(0.5, cum[-1] / mps)
        self.st["flag"] = label
        strain = self._strain_watch() if stop_when is None else (lambda g: None)
        t0, tick = self.clock.monotonic(), 0
        while True:
            s_ = min(1.0, (self.clock.monotonic() - t0) / dur)
            d = s_ * s_ * (3 - 2 * s_) * cum[-1]
            i = min(len(cum) - 2, int(np.searchsorted(cum, d, side="right")) - 1)
            f = 0.0 if cum[i + 1] <= cum[i] else (d - cum[i]) / (cum[i + 1] - cum[i])
            goal = qs[i] + (qs[i + 1] - qs[i]) * f
            self.io.write(dict(zip(ARM, goal)))
            tick += 1
            self._track(dict(zip(ARM, goal)), tick)
            if self.abort.is_set():
                return self._aborted()
            if stop_when is not None and stop_when(goal):
                self.freeze()
                return True
            hit = strain(dict(zip(ARM, goal)))
            if hit:
                return self._strained(hit)
            self.mag.rearm_if_due()
            self.publish()
            if s_ >= 1.0:
                self.clock.sleep(0.2)
                return True
            self.clock.sleep(0.02)

    def torque_limit(self, val):
        """cmd_pick.torque_limit"""
        self._soft = val < FULL_TORQUE   # the strain stop is off while it's lowered
        for j in PRESS_JOINTS:
            self.io.set_torque_limit(j, val)

    def freeze(self):
        """cmd_pick.freeze: goal = where the arm IS before torque comes back (after a press the
        goal sits under the package)."""
        pos = self.io.read()
        self.io.write({j: pos[j] for j in ARM})

    def magnet_set(self, on):
        """cmd_pick.magnet_set: on needs the arm held."""
        if on and not self.st["arm_held"]:
            self.say("hold the arm before turning the magnet on")
            return False
        return self.mag.set(on)

    # ---- the planner (cmd_pick closures) ----------------------------------------------------
    def _ik(self, kin, target, seeds, lo, hi, magnet_m, roll, **kw):
        """head_cam.ik_down, through head_cam.ik_down_batch (the same answer, all seeds solved at
        once) and a memo of exact repeats: do_plan asks for the same high/hover/contact poses its
        reach search already solved (2026-11-16: 3 of 28 solves). The key is every input's exact
        bytes, so a hit is the very call it stands for; joint arrays go out as copies."""
        arr = lambda v: None if v is None else np.asarray(v, float).tobytes()  # noqa: E731
        kw = {"pos_tol_m": 0.002, "tilt_tol_deg": 2.0, "pitch_deg": 0.0, "axis": None, "chunk": None, **kw}  # ik_down's defaults
        key = (id(kin), arr(target), tuple(arr(s) for s in seeds), arr(lo), arr(hi), float(magnet_m), float(roll),
               float(kw["pos_tol_m"]), float(kw["tilt_tol_deg"]), float(kw["pitch_deg"]), arr(kw["axis"]), kw["chunk"])
        if key not in self._ik_memo:
            if len(self._ik_memo) > 512:
                self._ik_memo.clear()
            self._ik_memo[key] = head_cam.ik_down_batch(kin, target, seeds, lo, hi, magnet_m, roll, **kw)
        r = self._ik_memo[key]
        return None if r is None else (r[0].copy(), r[1], r[2])

    def down_ik(self, target, seeds_, roll):
        return self._ik(self.kin, target, seeds_, self.lo, self.hi, self.hc.magnet_m, roll,
                        pitch_deg=self.cfg.pitch_deg)

    def model_pitch(self, q):
        """cmd_pick.model_pitch"""
        F, tool = self.kin.flange(q), self.kin.tool_point(q, self.hc.magnet_m)
        return head_cam.face_pitch(F[:3, 2], head_cam.arm_radial(tool), self.st["axis"])

    def face_ik(self, target, seeds_, roll, pitch=None, tol=None, quick=False):
        """cmd_pick.face_ik. quick (not handeye's): only whether it solves, nearest seeds first
        (head_cam.ik_down_batch chunk): for the line-up's reach checks, never for a move."""
        st, cfg = self.st, self.cfg
        quick = quick and cfg.fast_ik
        if st["face"] == "top" and pitch is None and tol is None:
            if st.get("pitch_top") is not None and st["pitch_top"] != cfg.pitch_deg:
                return self._ik(self.kin, target, seeds_, self.lo, self.hi, self.hc.magnet_m, roll,
                                pitch_deg=st["pitch_top"], chunk=IK_QUICK_CHUNK if quick else None)
            if quick:
                return self._ik(self.kin, target, seeds_, self.lo, self.hi, self.hc.magnet_m, roll,
                                pitch_deg=cfg.pitch_deg, chunk=IK_QUICK_CHUNK)
            return self.down_ik(target, seeds_, roll)
        side = st["face"] == "side"
        if side and len(seeds_) == 1 and not quick and cfg.fast_ik:
            # A path solved a centimetre at a time from the last step's pose (do_plan's steps,
            # lift_path, pull_in_path): that pose alone first. With side_seeds' 48 added to every
            # step, each solved 49 starts, most of do_plan's 3 s on the Jetson (2026-11-29), and
            # could hop to another branch mid-path. The full set only where that one fails.
            r = self._ik(self.kin, target, list(seeds_), self.lo, self.hi, self.hc.magnet_m, roll,
                         tilt_tol_deg=tol or 2.0, pitch_deg=cfg.side_pitch_deg if pitch is None else pitch,
                         axis=st["axis"])
            if r is not None:
                return r
        return self._ik(self.kin, target, list(seeds_) + (self.side_seeds if side else []), self.lo,
                        self.hi, self.hc.magnet_m, roll, tilt_tol_deg=tol or 2.0,
                        pitch_deg=(cfg.side_pitch_deg if side else cfg.pitch_deg) if pitch is None else pitch,
                        axis=st["axis"] if side else None, chunk=IK_QUICK_CHUNK if quick else None)

    def along(self, d):
        """cmd_pick.along"""
        return self.st["locked"] + self.st["axis"] * d

    def straight(self, z_from, z_to, step, pitch=None):
        """cmd_pick.straight"""
        qs, seed = [], [self.arm_q()]
        n = max(1, int(round(abs(z_to - z_from) / step)))
        for i in range(1, n + 1):
            z = z_from + (z_to - z_from) * i / n
            r = self.face_ik(self.along(z), seed, float(seed[0][4]), pitch=pitch,
                             tol=3.0 if pitch is not None else None)
            if r is None:
                return None
            qs.append((z, r[0]))
            seed = [r[0]]
        return qs

    def straight_blend(self, z_from, z_to, step):
        """cmd_pick.straight_blend"""
        st = self.st
        p_app, p_top, h0 = st["pitch_app"], st["pitch_top"], max(st["hover_m"], 1e-6)
        sgn = 1.0 if p_app >= p_top else -1.0
        qs, seed = [], [self.arm_q()]
        n = max(1, int(round(abs(z_to - z_from) / step)))
        for i in range(1, n + 1):
            z = z_from + (z_to - z_from) * i / n
            want = p_top + (p_app - p_top) * min(1.0, max(0.0, z / h0))
            r = None
            for extra in range(0, 11):
                r = self.face_ik(self.along(z), seed, float(seed[0][4]), pitch=want + sgn * extra, tol=2.0)
                if r is not None:
                    break
            if r is None:
                return None
            qs.append((z, r[0]))
            seed = [r[0]]
        return qs

    def lift_path(self, p0, height, pitch):
        """cmd_pick.lift_path"""
        qs, seed = [], [self.arm_q()]
        n = max(1, int(round(height / 0.01)))
        for i in range(1, n + 1):
            h = height * i / n
            r = self.face_ik(p0 + np.array([0.0, 0.0, h]), seed, float(seed[0][4]), pitch=pitch, tol=3.0)
            if r is None:
                return None
            qs.append((h, r[0]))
            seed = [r[0]]
        return qs

    def pull_in_path(self, p0, dist_m, pitch):
        """cmd_pick.pull_in_path"""
        r_hat = np.append(head_cam.arm_radial(p0), 0.0)
        qs, seed = [], [self.arm_q()]
        n = max(1, int(round(dist_m / 0.01)))
        for i in range(1, n + 1):
            d = dist_m * i / n
            # the pitch may drift a few degrees as the arm comes in (the hand-driven pull went
            # -24 -> -26): held exactly, only 4 of 7 cm solved
            for p_ in (pitch, pitch - 3.0, pitch + 3.0, pitch - 6.0):
                r = self.face_ik(p0 - r_hat * d, seed, float(seed[0][4]), pitch=p_, tol=3.0)
                if r is not None:
                    pitch = p_
                    break
            if r is None:
                break
            qs.append((d, r[0]))
            seed = [r[0]]
        return qs if qs and qs[-1][0] >= 0.02 - 1e-9 else None

    # ---- the steps --------------------------------------------------------------------------
    def entries(self, marker_id, n=10, timeout=4.0, give_up_s=1.5):
        """handeye CamWorker.entries over Camera.latest(): `marker_id`'s entries with a target
        from the next n NEW frames; none at all after give_up_s ends it early. marker_id may be
        a tuple of ids (not handeye's): then every listed marker in each frame, each entry with
        its "id", n counting frames."""
        ids = (marker_id,) if isinstance(marker_id, (int, np.integer)) else tuple(marker_id)
        anyid = ANY_MARKER in ids
        self.detector.want = None if anyid else set(ids)
        fr = self.cam.latest()
        out, last, t0 = [], (None if fr is None else fr["stamp"]), self.clock.monotonic()
        frames = 0
        while (len(out) if len(ids) == 1 else frames) < n and self.clock.monotonic() - t0 < timeout:
            if not out and self.clock.monotonic() - t0 > give_up_s:
                break
            fr = self.cam.latest()
            if fr is not None and fr["stamp"] != last:
                last = fr["stamp"]
                try:
                    ms = self.detector.markers(fr["color"], fr["depth"], fr["K"], fr.get("dist"))[0]
                except Exception:  # a frame that fails to process counts as not seen (handeye)
                    ms = {}
                hit = [dict(ms[i], id=i, head_deg=fr.get("head_deg")) for i in (ms if anyid else ids)
                       if ms.get(i) and ms[i].get("target_pt") is not None]
                out += hit
                frames += bool(hit)
            self.clock.sleep(0.01)
        return out

    def do_lock(self):
        """handeye cmd_pick.do_lock: marker's target from LOCK_FRAMES frames. True if locked."""
        st, cfg = self.st, self.cfg
        if self.find_ids and not st.get("visible"):
            # several packages and none chosen yet (find_marker saw none, e.g. the arm hid the
            # body): which one is seen from here
            seen = [e for e in self.entries(self.find_ids, n=3, timeout=1.5, give_up_s=1.0)
                    if self.unloading or not self.in_basket(e)]
            if seen:
                hp = self.head_now()
                self.choose(seen, self.hc.matrix(hp["head_pan"], hp["head_tilt"]))
        # Pick never locks a box already in the basket (in_basket): that one is Unload's
        ents = [e for e in self.entries(self.marker_id, n=LOCK_FRAMES, timeout=6.0)
                if self.unloading or not self.in_basket(e)]
        pts = np.array([m["target_pt"] for m in ents]).reshape(-1, 3)
        cons = (consolidate(ents, cfg.marker_m, head_cam.target_offset(self.marker_id))
                if len(ents) >= LOCK_MIN_FRAMES else None)
        med = np.median(pts, 0) if len(pts) else None
        dist = np.linalg.norm(pts - med, axis=1) if len(pts) else np.zeros(0)
        spread = float(np.median(dist) * 1000) if len(pts) else 0.0
        good = pts[dist <= max(0.004, 2.5 * spread / 1000)] if len(pts) else pts
        if cons is not None:  # judged by the marker's own steadiness, not the lever-arm wobble
            spread = cons[2]
        if len(pts) >= LOCK_MIN_FRAMES and spread <= LOCK_MAX_SPREAD_MM:
            # the head's angle read now, after the frames, as handeye (it holds still while looking)
            hp = self.head_now()
            T = self.hc.matrix(hp["head_pan"], hp["head_tilt"])
            if cons is not None:
                raw = (T @ np.append(cons[0], 1.0))[:3]
                n = T[:3, :3] @ cons[1]
                log.info("lock: centre spread %.1f mm, face normal spread %.1f deg", cons[2], cons[3])
            else:
                raw = (T @ np.append(np.median(good, 0), 1.0))[:3]
                nrm = [m["normal"] for m in ents if m.get("normal") is not None]
                n = T[:3, :3] @ np.median(nrm, 0) if nrm else np.array([0.0, 0.0, 1.0])
            n /= np.linalg.norm(n)
            # not handeye's: the marker's own up (toward its top edge), arm frame, for the place's
            # wrist roll (place_marker_up); its in-plane turn is what a small marker gets right
            ys = [np.asarray(m["R"])[:, 1] for m in ents if m.get("R") is not None]
            st["marker_up"] = T[:3, :3] @ np.median(ys, 0) if ys else None
            to_cam = T[:3, 3] - raw
            view = math.degrees(math.acos(max(-1.0, min(1.0, float(n @ to_cam / np.linalg.norm(to_cam))))))
            if view > FACE_VIEW_MAX_DEG:
                log.info("lock refused: face normal %.0f deg from the camera (max %.0f): a misread", view,
                         FACE_VIEW_MAX_DEG)
                self.say(f"the marker's face reads as turned {view:.0f} deg away from the camera, which can't be "
                         "right: not moving on it. Check the marker isn't bent or half hidden, then PICK again", 20.0)
                st["lock_why"] = "face"
                return False
            st["seen_p"], st["seen_n"] = raw, n   # what align_base squares up to, refused or not
            face, why = classify_face(raw, n)
            if face is None:
                self.say(why, 20.0)
                st["lock_why"] = "face"
                return False
            st["face"], st["axis"] = face
            top = st["face"] == "top"
            st["high_m"], st["hover_m"] = (HIGH_M, HOVER_M) if top else (SIDE_HIGH_M, SIDE_HOVER_M)
            if top:
                st["top_roll"] = None
                aims = cfg.top_aims or []
                if aims:
                    row = min(aims, key=lambda a: math.hypot(raw[0] - a[0] / 100.0, raw[1] - a[1] / 100.0))
                    st["top_roll"] = math.radians(row[2])
                    rad = head_cam.arm_radial(raw)
                    st["locked"] = aim_corrected(raw, row[3] / 1000.0) + np.array(
                        [-rad[1] * row[4] / 1000.0, rad[0] * row[4] / 1000.0, row[5] / 1000.0])
                    log.info("top aim: the row at (%.0f, %.0f) cm, roll %+.0f, %+.0f out %+.0f left %+.0f up mm",
                             *row)
                else:
                    st["locked"] = aim_corrected(raw, cfg.radial_mm / 1000.0)
                if not aims and (cfg.top_left_mm or cfg.top_up_mm):
                    rad = head_cam.arm_radial(raw)
                    st["locked"] = st["locked"] + np.array([-rad[1] * cfg.top_left_mm / 1000.0,
                                                            rad[0] * cfg.top_left_mm / 1000.0, cfg.top_up_mm / 1000.0])
            else:
                # "up the face": world up with the normal's part taken out (a side face is within
                # FACE_SIDE_DEG of vertical, so this is never near zero)
                up = np.array([0.0, 0.0, 1.0]) - st["axis"] * st["axis"][2]
                st["locked"] = (raw - st["axis"] * (cfg.side_aim_mm / 1000.0)
                                + up / np.linalg.norm(up) * (cfg.side_up_mm / 1000.0))
            st["state"], st["plan"] = "lock", None
            if st["flag"] in ("PLANNED", "ABORTED", "HOVERING", "LOOKING"):
                st["flag"] = "HELD" if st["arm_held"] else "FREE"
            self.say(f"LOCKED {st['face']} face, target {np.round(st['locked'] * 100, 1)} cm ({len(good)}/{len(pts)} "
                     f"frames, spread {spread:.1f} mm" + (f"; aim {cfg.radial_mm:+.0f} mm radial" if top else "")
                     + (f"; aim {cfg.side_aim_mm:+.0f} mm into the face, {cfg.side_up_mm:+.0f} mm up it"
                        if not top and (cfg.side_aim_mm or cfg.side_up_mm) else "")
                     + "). Plan next")
            return True
        log.info("lock refused: %d frames, median spread %.1f mm", len(pts), spread)
        st["lock_why"] = "unseen" if len(pts) < LOCK_MIN_FRAMES else f"jitter {spread:.0f} mm"
        if len(pts) < LOCK_MIN_FRAMES:
            self.say(f"marker {self.marker_id} seen in only {len(pts)}/{LOCK_FRAMES} frames: move the arm clear "
                     "of it", 20.0)
        else:
            self.say(f"marker {self.marker_id} seen {len(pts)}/{LOCK_FRAMES} but its target jumps around (median "
                     f"{spread:.1f} mm): glare or part of it hidden? Try Lock again, or move the camera a little",
                     20.0)
        return False

    def _plan_at(self, roll, q_now, quiet=None):
        """handeye cmd_pick.do_plan at one wrist roll: magnet-flat poses high, at the hover and at
        contact, and the approach between. True if all solvable inside the joint limits. `quiet`:
        a list the messages go to instead of the status line (the roll search's candidates)."""
        st, cfg = self.st, self.cfg
        say = self.say if quiet is None else (lambda m, *a, **k: quiet.append(m))
        locked = st["locked"]
        st["pitch_app"] = None
        seeds = self.seeds
        if st["face"] == "top":
            def at(pitch, d_):
                return self.face_ik(self.along(d_), seeds + [q_now], roll, pitch=pitch, tol=2.0, quick=True) is not None
            st["pitch_top"] = next((cfg.pitch_deg + d for d in (0,) + PITCH_FALLBACK_DEG
                                    if at(cfg.pitch_deg + d, 0.0)), cfg.pitch_deg)
            if st["pitch_top"] != cfg.pitch_deg:
                log.info("taught pitch %+.1f out of reach here: contact at %+.1f", cfg.pitch_deg, st["pitch_top"])
            for d in (0,) + PITCH_FALLBACK_DEG:
                pa = st["pitch_top"] + d
                hv = next((h for h in TOP_HOVER_CANDS_M if at(pa, h)), None)
                if hv is not None:
                    st["pitch_app"], st["hover_m"] = pa, hv
                    break
            if st["pitch_app"] is None:
                say("top face NOT reachable from above with the magnet near flat: move the package", 20.0)
                return False
            if st["pitch_app"] != st["pitch_top"]:
                log.info("approach at %+.1f, turning to %+.1f on the way down", st["pitch_app"], st["pitch_top"])
            st["high_m"] = next((h for h in TOP_HIGH_CANDS_M if h > st["hover_m"] and at(st["pitch_app"], h)),
                                st["hover_m"])
        hi_m, hv_m = st["high_m"], st["hover_m"]
        pa = st["pitch_app"]
        # Not handeye's: a side face is come at from as far back along its normal as solves (the
        # arm stays tucked near the robot on the joint move there), then pushed straight out to
        # the hover. From 6 cm the joint move swung the forearm out low past the box and up into
        # place, knocking packages over (2026-11-28).
        cands = tuple(c for c in SIDE_STAGE_CANDS_M if c > hv_m) if st["face"] == "side" else (hi_m,)
        for hi_m in cands:
            # each stand-off is a yes/no, the quick search's (face_ik quick); only "high" is moved
            # to, so the full search solves it once, for the stand-off taken
            sols = {n: self.face_ik(self.along(dz), seeds + [q_now], roll, pitch=pa if n != "contact" else None,
                                    tol=2.0 if pa is not None and n != "contact" else None, quick=True)
                    for n, dz in (("high", hi_m), ("hover", hv_m), ("contact", 0.0))}
            bad = [n for n, v_ in sols.items() if v_ is None]
            if bad and bad != ["high"]:
                break    # the hover or the contact: no stand-off helps
            if not bad:
                sols["high"] = self.face_ik(self.along(hi_m), seeds + [q_now], roll, pitch=pa,
                                            tol=2.0 if pa is not None else None)
                bad = [] if sols["high"] is not None else ["high"]
            if bad:
                continue
            steps, seed = [], [sols["high"][0]]
            for dz in np.arange(hi_m - 0.01, hv_m - 1e-6, -0.01):
                r = self.face_ik(self.along(dz), seed, roll, pitch=pa, tol=2.0 if pa is not None else None)
                if r is None:
                    break
                steps.append((float(dz), r[0]))
                seed = [r[0]]
            if len(steps) >= round((hi_m - hv_m) / 0.01):
                break
            bad = ["path"]
        if bad and bad != ["path"]:
            say(f"{st['face']} face NOT reachable with the magnet flat: {', '.join(bad)}. "
                     + ("Move the package closer to the arm" if st["face"] == "top" else
                        "A side face needs to be ~20-30 cm from the base and facing it"), 20.0)
            return False
        if bad:
            say("approach path not solvable with the magnet flat: move the package", 20.0)
            return False
        st["high_m"] = hi_m
        st["plan"], st["state"], st["flag"] = {"high": sols["high"][0], "steps": steps}, "planned", "PLANNED"
        span = max(abs(np.degrees(sols["high"][0] - q_now)))
        tilt = (f", magnet at {st['pitch_top']:+.0f} deg" if st["face"] == "top" and st["pitch_top"] != cfg.pitch_deg
                else "")
        say(f"PLAN ok ({st['face']} face{tilt}): {span:.0f} deg joint move to {hi_m * 100:.0f} cm out, then in "
                 f"to {hv_m * 100:.0f} cm. GO when ready", 1e9)
        return True

    def do_plan(self):
        """The pick's plan. With the off-axis effector, over a grid of wrist rolls (roll_search):
        a quick contact solve at each, the effector kept clear of the head mast and the basket,
        then full plans for the best few by roll_cost; the cheapest that solves is kept. With
        one candidate (search off, or the magnet on the roll axis) it is handeye's do_plan at
        the current roll."""
        st, cfg = self.st, self.cfg
        q_now = self.arm_q()
        rolls = self.roll_candidates(float(q_now[4]))
        if len(rolls) == 1:
            return self._plan_at(rolls[0], q_now)
        t0 = time.monotonic()
        last = _LAST_ROLL.get(st.get("face"))
        if last is not None and any(abs(last - r) < math.radians(1.0) for r in rolls):
            msgs = []
            if self._plan_at(last, q_now, quiet=msgs):
                qs = [st["plan"]["high"]] + [q for _, q in st["plan"]["steps"]]
                if all(self.clear_of_body(q) for q in qs):
                    if st.get("face") == "side":
                        st["side_roll"] = last
                    log.info("roll search: the last pick's roll %+.0f deg plans, %.1f s", math.degrees(last),
                             time.monotonic() - t0)
                    msg = msgs[-1] if msgs else "PLAN ok"
                    self.say(msg.replace("PLAN ok (", f"PLAN ok (roll {math.degrees(last):+.0f} deg, ", 1), 1e9)
                    return True
        pre = []
        for r in rolls:
            qc = self.contact_quick(r, q_now)
            if qc is not None and self.clear_of_body(qc):
                pre.append((self.roll_cost(r, q_now, [qc]), r))
        pre.sort()
        keys = ("pitch_top", "pitch_app", "hover_m", "high_m", "plan", "state", "flag")
        best = None
        for _, r in pre[:max(1, cfg.roll_full_max)]:
            msgs = []
            if not self._plan_at(r, q_now, quiet=msgs):
                continue
            qs = [st["plan"]["high"]] + [q for _, q in st["plan"]["steps"]]
            if not all(self.clear_of_body(q) for q in qs):
                continue
            c = self.roll_cost(r, q_now, qs)
            if best is None or c < best[0]:
                best = (c, r, {k: st.get(k) for k in keys}, msgs)
        log.info("roll search: %d rolls, %d reach contact clear, best %s, %.1f s", len(rolls), len(pre),
                 "none" if best is None else f"{math.degrees(best[1]):+.0f} deg", time.monotonic() - t0)
        if best is None:
            # nothing clear solves: the current roll's own plan, as before the search, and its own
            # reason if it fails. A plan that clips the keep-outs still goes, with a warning: the
            # basket box is a guess, and refusing would fail picks that worked before it.
            msgs = []
            ok = self._plan_at(float(q_now[4]), q_now, quiet=msgs)
            if ok:
                qs = [st["plan"]["high"]] + [q for _, q in st["plan"]["steps"]]
                warn = "" if all(self.clear_of_body(q) for q in qs) else (
                    " WARNING: no roll keeps the magnet plate clear of the basket / head mast; this one may clip it")
                if warn:
                    log.warning("roll search:%s", warn)
                self.say((msgs[-1] if msgs else "PLAN ok") + warn, 1e9)
            elif msgs:
                self.say(msgs[-1], 20.0)
            return ok
        st.update(best[2])
        _LAST_ROLL[st.get("face")] = best[1]
        if st.get("face") == "side":
            st["side_roll"] = best[1]   # side_reach's roll for this face
        msg = best[3][-1] if best[3] else "PLAN ok"
        self.say(msg.replace("PLAN ok (", f"PLAN ok (roll {math.degrees(best[1]):+.0f} deg, ", 1), 1e9)
        return True

    def long_ee(self):
        """True with the off-axis effector (a tool offset in the kinematics)."""
        return getattr(self.kin, "tool_r", 0.0) > 1e-3

    def link_origins(self, q):
        """Base_link origins of the arm's joints at q (pan, lift, elbow, wrist_flex, wrist_roll),
        the products SO101Kin.flange makes on the way."""
        kin = self.kin
        qq = np.asarray(q, float) + kin.off
        T, out = np.eye(4), []
        for i, (To, rev) in enumerate(kin.joints[:len(ARM)]):
            T = T @ To
            out.append(T[:3, 3].copy())
            if rev:
                c, s_ = math.cos(qq[i]), math.sin(qq[i])
                R = np.eye(4)
                R[:2, :2] = [[c, -s_], [s_, c]]
                T = T @ R
        return np.array(out)

    def self_clearance(self, q):
        """The plate's middle and end and the magnet face, nearest the upper arm and forearm
        (shoulder_lift -> elbow -> wrist_flex as segments), metres."""
        L = self.link_origins(q)
        pts = self.effector_points(q)[2:]
        best = 1e9
        for a, b in ((L[1], L[2]), (L[2], L[3])):
            ab = b - a
            t = np.clip(((pts - a) @ ab) / max(float(ab @ ab), 1e-12), 0.0, 1.0)
            best = min(best, float(np.min(np.linalg.norm(pts - (a + t[:, None] * ab), axis=1))))
        return best

    def safe_rest(self, rest_q):
        """rest_q with the wrist roll that keeps the off-axis plate out of the basket and the head
        mast and furthest from the arm's own folded links (at least SELF_CLEAR_REST_M); ties to
        the taught roll. The taught rest pose unchanged without a tool offset or a clear roll."""
        if rest_q is None or not self.long_ee():
            return rest_q
        best = None
        step = math.radians(15.0)
        for k in range(int(math.ceil(self.lo[4] / step)), int(math.floor(self.hi[4] / step)) + 1):
            q = np.array(rest_q, float)
            q[4] = k * step
            if not self.clear_of_body(q):
                continue
            d = self.self_clearance(q)
            if d < SELF_CLEAR_REST_M:
                continue
            score = d - 0.005 * abs(q[4] - float(rest_q[4]))
            if best is None or score > best[0]:
                best = (score, q, d)
        if best is None:
            log.warning("rest: no wrist roll keeps the effector clear at the taught rest pose: re-teach it")
            return rest_q
        log.info("rest: wrist roll %+.0f deg (taught %+.0f), plate %.0f mm from the arm", math.degrees(best[1][4]),
                 math.degrees(float(rest_q[4])), best[2] * 1000)
        return best[1]

    def move_to_rest(self, dps, label="MOVING", toward=None):
        """A move to st["rest_q"]. With the off-axis effector: the wrist turned in place to the
        rest roll first, then the fold, both checked a step at a time against the basket, the
        head mast and the arm's own links (none of it moves if any step clips), at no more than
        LONG_EE_*_DPS. Without it, handeye's one joint move."""
        rest = self.st["rest_q"]
        if not self.long_ee():
            return self.move_to(rest, label, dps=dps)
        q = self.arm_q()
        # A place ends with the plate down in the basket, inside its keep-out by design: every Rest
        # from there was refused at its first step (2026-12-12). Straight up out of it first.
        b = self.basket_centre()
        if b is not None and not self.clear_of_body(q):
            low = float(self.effector_points(q)[:, 2].min())
            need = float(self.kin.tool_point(q, self.hc.magnet_m)[2]) + (b[2] + self.cfg.basket_rim_m + 0.02 - low)
            if low < b[2] + self.cfg.basket_rim_m + 0.02 and self.raise_to(need, quiet=True):
                q = self.arm_q()
        rest0 = rest
        rest, name = self.rest_from(q, rest0, float(q[4]) if toward is None else toward)
        # ...and where no roll turns clear from here, the same higher up (a place leaves the
        # wrist at -174, and the turn to +30 passed the plate 5 mm from the arm, 2026-12-12)
        z0 = float(self.kin.tool_point(q, self.hc.magnet_m)[2])
        for up in (0.04, 0.08, 0.12) if name else ():
            self.raise_to(z0 + up, quiet=True)
            q = self.arm_q()
            rest, name = self.rest_from(q, rest0, float(q[4]) if toward is None else toward)
            if not name:
                break
        # ...and failing that, back up to where the carry turned the wrist (turn_up_high), the way
        # it came: there the plate clears the arm by 9 cm all the way round (2026-12-12)
        qh = self.st.get("carry_high_q")
        if name and qh is not None:
            back = np.array([*qh[:4], q[4]])
            if self.move_to(back, label, dps=min(dps, LONG_EE_REST_DPS)):
                q = self.arm_q()
                rest, name = self.rest_from(q, rest0, float(q[4]) if toward is None else toward)
        if name:
            self.say(f"NOT moving to rest: {name} would put the magnet plate into the basket, the head "
                     "mast or the arm itself. Drive the arm up and out by hand, then Rest", 20.0)
            return False
        q_roll = np.array([*q[:4], rest[4]])
        if abs(float(q[4] - rest[4])) > math.radians(2.0):
            if not self.move_to(q_roll, label, dps=LONG_EE_ROLL_DPS):
                return False
        return self.move_to(rest, label, dps=min(dps, LONG_EE_REST_DPS))

    def turn_up_high(self, roll, dps, tilt=True, up_m=CARRY_TURN_UP_M):
        """The carry's wrist turn to `roll` (the place pose's), with the off-axis effector: the box
        raised up to CARRY_TURN_UP_M first and the turn made up there, out from the body, checked
        a step at a time like move_to_rest's. Via rest, the wrist went -87 (the side pick) up to
        +30 and back past -87 to the place's -174 (the plastic stop leaves only that way round),
        and the box on the magnet swung into the body and was knocked off (2026-12-12). False
        (holding) if it would clip."""
        q = self.arm_q()
        if abs(float(q[4]) - roll) <= math.radians(2.0):
            return True
        def clips(q_):
            return any(not self.clear_of_body(x) or self.self_clearance(x) < SELF_CLEAR_PATH_M
                       for x in (np.array([*q_[:4], v]) for v in np.linspace(q_[4], roll, 13)))
        # The wrist tilted up first, whichever way lifts the box off the table, and the turn made
        # there; raised only if that clips. The 10 cm raise before every turn wasn't needed
        # (asked for 2026-12-12).
        mm = self.hc.magnet_m
        z0 = float(self.kin.tool_point(q, mm)[2])
        tilts = []
        for d in (CARRY_TILT_DEG, -CARRY_TILT_DEG):
            x = q.copy()
            x[3] = float(np.clip(x[3] + math.radians(d), self.lo[3], self.hi[3]))
            tilts.append((float(self.kin.tool_point(x, mm)[2]), x))
        z_t, q_t = max(tilts, key=lambda t: t[0])
        if tilt and z_t > z0 + 0.005 and not clips(q_t):
            if not self.move_to(q_t, "MOVING", dps=min(dps, LONG_EE_ROLL_DPS)):
                return False
        else:
            if up_m > 0.0:
                self.raise_to(z0 + up_m, quiet=True)
        q = self.arm_q()
        if clips(q):
            self.say("NOT carrying: turning the wrist to the place's angle here would put the magnet plate into "
                     "the robot. Holding the package: drive it over the basket by hand, then Release", 1e9)
            return False
        self.st["carry_high_q"] = q.copy()
        log.info("carry: wrist turned %+.0f -> %+.0f deg %.0f cm up", math.degrees(float(q[4])), math.degrees(roll),
                 float(self.kin.tool_point(q, self.hc.magnet_m)[2]) * 100)
        return self.move_to(np.array([*q[:4], roll]), "MOVING", dps=min(dps, LONG_EE_ROLL_DPS))

    def rest_from(self, q, rest, prefer):
        """The rest pose to fold to from q: of the wrist rolls clear at rest (safe_rest's tests),
        the nearest to `prefer` whose turn in place and fold both stay clear. -> (pose, None), or
        (the taught one, what clips). The roll can't go round: the plastic stop (roll_range_deg)
        leaves one way between any two. A fixed rest roll (+30 for arm_end_v9) made every carry
        turn -87 (the side pick) up to +30 and back past -87 to the place (-174), and the box on
        the side-held magnet swung into the body and was knocked off; from the place pose, the
        turn to +30 passed the plate 5 mm from the arm and Rest was refused (2026-12-12)."""
        step = math.radians(15.0)
        rolls = [k * step for k in range(int(math.ceil(self.lo[4] / step)), int(math.floor(self.hi[4] / step)) + 1)]
        rolls.append(float(rest[4]))
        why = None
        for r in sorted(rolls, key=lambda r: (abs(r - prefer), r != float(rest[4]))):
            x = np.array(rest, float)
            x[4] = r
            if not self.clear_of_body(x) or self.self_clearance(x) < SELF_CLEAR_REST_M:
                continue
            q_roll = np.array([*q[:4], r])
            sweep = [np.array([*q[:4], v]) for v in np.linspace(q[4], r, 13)]
            fold = [q_roll + (x - q_roll) * f for f in np.linspace(0.0, 1.0, 21)]
            bad = next((n for n, steps in (("turning the wrist", sweep), ("folding to rest", fold))
                        if any(not self.clear_of_body(y) or self.self_clearance(y) < SELF_CLEAR_PATH_M for y in steps)),
                       None)
            if bad is None:
                if abs(r - float(rest[4])) > 1e-6:
                    log.info("rest: wrist roll %+.0f deg from here (%+.0f the fixed one)", math.degrees(r),
                             math.degrees(float(rest[4])))
                return x, None
            why = why or bad
        return rest, why or "turning the wrist"

    def pose_stale(self, q):
        """A taught place or table pose (joint angles) from before the off-axis effector: driven
        to now, it puts the plate where nobody taught it. False without a tool offset."""
        if not self.long_ee() or q is None:
            return False
        name = "table_time" if q is self.st.get("table_q") else "place_time"
        return (getattr(self.poses, name, None) or "") < EFFECTOR_SINCE

    def roll_candidates(self, roll_now):
        """The wrist rolls do_plan tries: roll_now alone unless the search is on and the magnet
        sits off the roll axis; else every roll_step_deg multiple inside the joint limits."""
        if not self.cfg.roll_search or getattr(self.kin, "tool_r", 0.0) < 1e-3:
            return [roll_now]
        # top_roll_deg: the one roll the top_* offsets were measured at. Basket touches at -175
        # agreed within 2-4 mm; at -3 to -39 they spread 10-17 mm, and a correction from one of
        # those missed a box picked at +63 (2026-12-12)
        if self.st.get("face") == "top" and self.st.get("top_roll") is not None:
            if self.lo[4] <= self.st["top_roll"] <= self.hi[4]:
                return [self.st["top_roll"]]
        if self.st.get("face") == "top" and self.cfg.top_roll_deg is not None:
            r = math.radians(self.cfg.top_roll_deg)
            if self.lo[4] <= r <= self.hi[4]:
                return [r]
        # On the plate's own directions, not the joint's: "plate straight down" (and every step
        # from it) is always tried. arm_end_v9 sits 84 deg round from v8 on the horn; on a
        # joint-angle grid its plate-down roll (-87) fell between -90 and -60, and a side face at
        # the edge of reach (30 cm out, 24 cm up) that only plate-down reaches solved at no roll
        # (2026-12-12).
        step = math.radians(self.cfg.roll_step_deg)
        phase = self.plate_roll(-180.0) % step
        lo, hi = float(self.lo[4]), float(self.hi[4])
        return [k * step + phase for k in range(int(math.ceil((lo - phase) / step)), int(math.floor((hi - phase) / step)) + 1)]

    def plate_roll(self, dir_deg):
        """The wrist roll (radians, wrapped to +-pi) that points the off-axis plate `dir_deg` round
        the roll axis in the flange frame (-180: straight down at the rest of the arm's zero)."""
        r = math.radians(dir_deg) - float(getattr(self.kin, "tool_a", 0.0))
        return (r + math.pi) % (2 * math.pi) - math.pi

    def contact_quick(self, roll, q_now):
        """Joint angles with the magnet flat on the locked face at this roll, the quick search;
        None if it doesn't solve."""
        st, cfg = self.st, self.cfg
        if st["face"] == "top":
            r = self.face_ik(self.along(0.0), self.seeds + [q_now], roll, pitch=cfg.pitch_deg, tol=2.0, quick=True)
        else:
            r = self.face_ik(self.along(0.0), self.seeds + [q_now], roll, quick=True)
            # ...and the shortest press past it (do_approach's last fallback): box 6 at the edge of
            # reach planned on contact alone, hovered, and the press was refused there; the base
            # never moved in (2026-12-12)
            if r is not None and self.face_ik(self.along(-self.min_press_m()), self.seeds + [r[0]], roll,
                                              quick=True) is None:
                r = None
        return None if r is None else r[0]

    def min_press_m(self):
        """The shortest press do_approach settles for past a side face: a third of the press."""
        cfg = self.cfg
        return max(cfg.side_press_mm, cfg.side_feel_mm) / 3 / 1000.0

    def effector_points(self, q):
        """Base_link points along the effector at q: the horn, the plate's root, its middle, its
        end over the magnet, and the magnet face (so101_kin's tool offset, Updated_Arm_end)."""
        kin, mm = self.kin, self.hc.magnet_m
        F = kin.flange(q)
        r, a = getattr(kin, "tool_r", 0.0), getattr(kin, "tool_a", 0.0)
        d = np.array([r * math.cos(a), r * math.sin(a)])
        plate = mm - 0.011                       # the plate's outer face: the magnet stands 11 mm proud
        loc = np.array([[0, 0, 0, 1], [0, 0, -plate, 1], [d[0] / 2, d[1] / 2, -plate, 1],
                        [d[0], d[1], -plate, 1], [d[0], d[1], -mm, 1]], float)
        return (F @ loc.T).T[:, :3]

    def clear_of_body(self, q):
        """The effector at q stays out of the head mast (a vertical column on the head's pan axis,
        the camera model's pivot) and, unless unloading, the basket (basket_half_m about
        basket_centre, up to basket_rim_m over it)."""
        pts = self.effector_points(q)
        mast = self.hc.p[0:3]
        if np.any((np.hypot(pts[:, 0] - mast[0], pts[:, 1] - mast[1]) < self.cfg.mast_clear_m)
                  & (pts[:, 2] < mast[2] + 0.03)):
            return False
        b = self.basket_centre()
        if b is not None and not self.unloading:
            hx, hy = self.cfg.basket_half_m
            if np.any((np.abs(pts[:, 0] - b[0]) < hx) & (np.abs(pts[:, 1] - b[1]) < hy)
                      & (pts[:, 2] < b[2] + self.cfg.basket_rim_m)):
                return False
        return True

    def basket_centre(self):
        """The basket's floor point for the keep-out: the place pose's magnet point, as the magnet
        it was taught with had it (EFFECTOR_SINCE). None without a place pose."""
        q_pl = self.poses.place_q
        if q_pl is None:
            return None
        if (getattr(self.poses, "place_time", None) or "") < EFFECTOR_SINCE:
            return (self.kin.flange(q_pl) @ np.array([0.0, 0.0, -head_cam.MAGNET_FACE_M, 1.0]))[:3]
        return self.kin.tool_point(q_pl, self.hc.magnet_m)

    def roll_cost(self, roll, q_now, qs):
        """Lower is better: the magnet swung out from the base with the wrist inboard of it (at
        the last pose, the closest to contact), joint-limit margin over every pose, a pull toward
        roll_home_deg, and a tiebreak toward the current roll."""
        cfg, kin, mm = self.cfg, self.kin, self.hc.magnet_m
        q = qs[-1]
        F = kin.flange(q)
        axis_pt, mag = (F @ np.array([0.0, 0.0, -mm, 1.0]))[:3], kin.tool_point(q, mm)
        h = (mag - axis_pt)[:2]
        hn = float(np.linalg.norm(h))
        rad = head_cam.arm_radial(mag)
        tr = max(getattr(kin, "tool_r", 0.0), 1e-6)
        outward = float(h @ rad[:2]) / max(hn, 1e-9) * min(1.0, hn / tr) if hn > 1e-6 else 0.0
        margin = min(float(min(np.min(np.asarray(x)[:4] - self.lo[:4]), np.min(self.hi[:4] - np.asarray(x)[:4])))
                     for x in qs)
        return (cfg.roll_w_out * (1.0 - outward) + cfg.roll_w_margin * max(0.0, math.radians(20) - margin)
                + cfg.roll_w_home * abs(roll - math.radians(cfg.roll_home_deg)) + 0.02 * abs(roll - float(q_now[4])))

    def do_go(self):
        """handeye cmd_pick.do_go: joint move to the high pose, straight in to the hover."""
        st = self.st
        if not st["arm_held"]:
            self.hold(True)
        ok = self.move_to(st["plan"]["high"], "MOVING")
        if ok:
            ok = self.move_path(st["plan"]["steps"], "DESCENDING", DESCEND_MPS)
        if ok:
            st["state"], st["flag"] = "at_hover", "HOVERING"
            err = (self.kin.tool_point(self.arm_q(), self.hc.magnet_m) - self.along(st["hover_m"])) * 1000
            self.say(f"HOVERING {st['hover_m'] * 100:.0f} cm off the {st['face']} face (arm model: "
                     f"{np.linalg.norm(err):.0f} mm off its goal)", 1e9)
        else:
            st["state"] = "lock"
        return ok

    def raise_clear(self):
        """handeye cmd_pick.raise_clear"""
        return self.raise_to(self.st["locked"][2] + CLEAR_M + 0.01)

    def raise_to(self, need, quiet=False):
        """handeye cmd_pick.raise_to: the hand straight up (its tilt kept) to height `need`."""
        kin, mm, lo, hi = self.kin, self.hc.magnet_m, self.lo, self.hi
        q = self.arm_q()
        tool = kin.tool_point(q, mm)
        if tool[2] >= need:
            return True
        F = kin.flange(q)
        if F[2, 2] > math.cos(math.radians(25)):
            # magnet roughly down: SO101Kin.ik folds there, so the flange-axis solver (handeye)
            pitch = head_cam.face_pitch(F[:3, 2], head_cam.arm_radial(tool))
            path, seed = [], [q]
            n = max(1, int(math.ceil((need - tool[2]) / 0.01)))
            for i in range(1, n + 1):
                z = tool[2] + (need - tool[2]) * i / n
                r = self._ik(kin, [tool[0], tool[1], z], seed, lo, hi, mm, float(q[4]),
                             tilt_tol_deg=3.0, pitch_deg=pitch)
                if r is None:
                    break
                path.append((z, r[0]))
                seed = [r[0]]
            if path:
                if not self.move_path(path, "MOVING", LIFT_MPS):
                    return False
                if path[-1][0] >= need - 1e-6:
                    return True
                q = self.arm_q()
                if kin.flange(q)[2, 2] > math.cos(math.radians(25)):
                    if not quiet:
                        self.say("could only raise the arm part way straight up: drive it up by hand, then PICK "
                                 "again", 20.0)
                    return False
        # Not handeye's: the centimetre steps are solved first and run as ONE move. One move_to
        # each (0.5 s at least, then a 0.4 s settle) crawled up a centimetre a second, stopping
        # and starting, every Rest from a parked arm (2026-12-11).
        path, qq = [], q
        for _ in range(40):
            z = kin.tool_point(qq, mm)[2]
            if z >= need:
                break
            goal = kin.pose(qq) + np.array([0.0, 0.0, min(0.01, need - z + 0.002), 0.0])
            q_new, ok = kin.ik(goal, qq, lo, hi)
            if not ok:
                q_new, ok = kin.ik(goal, qq, lo, hi, pitch_w=0.001)
            if not ok:
                break
            path.append((float(z), q_new))
            qq = q_new
        if path and not self.move_path(path, "MOVING", LIFT_MPS):
            return False
        if kin.tool_point(self.arm_q(), mm)[2] >= need - 0.002:
            return True
        if not quiet:
            self.say("could not raise the arm straight up from here: drive it up by hand, then PICK again", 20.0)
        return False

    def go_rest(self):
        """handeye cmd_pick.go_rest: refused with the magnet on; lifts straight up first if well
        below the rest height, then a joint move to rest."""
        st, kin, mm = self.st, self.kin, self.hc.magnet_m
        rest_q = st["rest_q"]
        if rest_q is None:
            self.say("no rest pose saved: put the arm there, then Save as rest pose", 20.0)
            return False
        if self.mag.on:
            self.say("magnet is ON: release before going to rest", 20.0)
            return False
        if not st["arm_held"]:
            self.hold(True)
        q = self.arm_q()
        # With the off-axis effector the WRIST (the horn) is what has to be up at rest height:
        # the magnet's own height swings 13 cm with the roll, and move_to_rest turns the wrist
        # before it folds. Compared magnet to magnet, the plate hanging down read ~10 cm "too
        # low" from almost anywhere and every Rest started with a lift (2026-12-11).
        h = (lambda x: kin.flange(x)[2, 3]) if self.long_ee() else (lambda x: float(kin.tool_point(x, mm)[2]))
        short = h(rest_q) - h(q)
        if short > 0.02 and np.max(np.abs(q - rest_q)) > math.radians(5):
            # raising straight up keeps the tilt, so the magnet rises as far as the wrist must
            if not self.raise_to(float(kin.tool_point(q, mm)[2]) + short, quiet=True) and st["flag"] == "ABORTED":
                return False
        if not self.move_to_rest(self.cfg.rest_dps):
            return False
        st["state"], st["plan"], st["flag"] = "lock", None, "HELD"
        self.say("at rest. PICK when the package is in place", 20.0)
        return True

    def descend_and_pick(self):
        """handeye cmd_pick.descend_and_pick: down to CONTACT_ABOVE_M, a gentle press at reduced
        torque; the board must confirm ON before the arm goes lower and again after the press, or
        it doesn't lift. Then freeze, full torque, break away and lift. An abort never switches
        the magnet off."""
        st, cfg, kin, mm = self.st, self.cfg, self.kin, self.hc.magnet_m
        h_on = cfg.magnet_on_mm / 1000.0
        press_mm = cfg.side_press_mm if st["face"] == "side" else cfg.press_mm
        blend = st["face"] == "top" and st.get("pitch_app") is not None and st["pitch_app"] != st["pitch_top"]
        if blend:
            down = self.straight_blend(st["hover_m"], CONTACT_ABOVE_M, 0.005)
        else:
            down = self.straight(st["hover_m"], CONTACT_ABOVE_M, 0.01)
        # Not handeye's: the press as deep as the arm goes, down to a third of it. Far out (box 4
        # beside the arm, 2026-11-28) the touch solved but 15 mm past the face ran shoulder_lift into
        # its limit at ~10 mm, and the whole approach was refused; the press is soft, so less seats too.
        # Not handeye's: side_feel_mm presses a side face until it touches, up to that far past
        # where the camera puts it, instead of a fixed depth. With ~1-2 cm of camera error left
        # along the push, a fixed 8 mm press reached its goal without ever meeting the box, and the
        # hold check found nothing held (2026-11-28).
        feel = st["face"] == "side" and cfg.side_feel_mm > press_mm
        if feel:
            press_mm = cfg.side_feel_mm
        press = None
        for frac in (1.0, 2 / 3, 1 / 2, 1 / 3):
            pz = -press_mm * frac / 1000.0
            press = (self.straight_blend(CONTACT_ABOVE_M, pz, 0.004) if blend
                     else self.straight(CONTACT_ABOVE_M, pz, 0.004))
            if press is not None:
                if frac < 1.0:
                    log.info("press: %.0f mm past the face (%.0f doesn't solve here)", press_mm * frac, press_mm)
                break
        if down is None or press is None:
            self.say(f"the approach to the {st['face']} face isn't solvable from here", 1e9)
            return
        on = False
        down_a = [(z, q) for z, q in down if z > h_on + 1e-9]
        down_b = [(z, q) for z, q in down if z <= h_on + 1e-9]
        press_a = [(z, q) for z, q in press if z > h_on + 1e-9]
        press_b = [(z, q) for z, q in press if z <= h_on + 1e-9]

        def switch_on():
            # handeye: the ESP32 resets now and then as the coil switches on: one more ON then
            for attempt in (1, 2):
                if self.magnet_set(True) is True:
                    return True
                if attempt == 1:
                    self.say("the magnet did not confirm ON (board reset?): trying once more", 1e9)
                    self.clock.sleep(0.3)
            self.say("the magnet did NOT confirm ON: stopped here. Check the board, then Back up", 1e9)
            st["flag"] = "ABORTED"
            return False

        if not self.move_path(down_a, "DESCENDING", DESCEND_MPS):
            return
        if down_b:
            if not switch_on():
                return
            on = True
            if not self.move_path(down_b, "DESCENDING", DESCEND_MPS):
                return
        self.torque_limit(cfg.press_torque)
        # compliant wrist through the press (handeye: the edge's contact force turns it flat)
        self.io.set_torque_limit("wrist_flex", cfg.wrist_torque)
        try:
            if not self.move_path(press_a, "PRESSING", PRESS_MPS):
                return
            if press_b and not on:
                if not switch_on():
                    return
                on = True
            touch = None
            if feel:
                lag = {"at": None, "n": 0}

                def touched(goal_deg):
                    # the magnet held back from its goal along the push: it met the face
                    lag["n"] += 1
                    if lag["n"] % 5:
                        return False
                    d = float((kin.tool_point(self.arm_q(), mm) - kin.tool_point(np.radians(goal_deg), mm))
                              @ st["axis"])
                    if lag["at"] is None:
                        lag["at"] = d
                    return d - lag["at"] > SIDE_FEEL_LAG_M
                touch = touched
            if not self.move_path(press_b, "PRESSING", PRESS_MPS, stop_when=touch):
                return
            if feel:
                d = float((kin.tool_point(self.arm_q(), mm) - st["locked"]) @ st["axis"])
                log.info("press: %s %.1f cm %s the camera's face", "touched" if lag["n"] and lag["at"] is not None
                         and d > -press_mm / 1000.0 + 0.003 else "went to", abs(d) * 100,
                         "past" if d < 0 else "short of")
            st["flag"] = "PRESSING"
            if not on and not switch_on():
                return
            self.clock.sleep(GRIP_WAIT_S)
            if self.mag.poll() is not True:
                self.say("magnet went OFF during the press: switching it on again", 1e9)
                if self.magnet_set(True) is True:
                    self.clock.sleep(GRIP_WAIT_S)
            if self.mag.poll() is not True:
                self.say("the magnet is not ON after the press (board): not lifting. Check the board, then Back up",
                         1e9)
                st["flag"] = "ABORTED"
                return
        finally:
            self.freeze()
            self.torque_limit(FULL_TORQUE)
        q_seat = self.arm_q()
        p_seat = kin.tool_point(q_seat, mm)
        z_now = float((p_seat - st["locked"]) @ st["axis"])
        # the marker's up in the flange's frame: from here on it turns with the hand
        up = st.get("marker_up")
        st["held_up_f"] = kin.flange(q_seat)[:3, :3].T @ up if up is not None and st["face"] == "top" else None
        settled = self.model_pitch(q_seat)
        planned = cfg.side_pitch_deg if st["face"] == "side" else (st["pitch_top"] or cfg.pitch_deg)
        log.info("seated (%s face): magnet pitch %+.1f deg in the model (planned %+.1f), reach %.1f cm, height "
                 "%.1f cm", st["face"], settled, planned, np.linalg.norm(p_seat[:2]) * 100, p_seat[2] * 100)
        if st["face"] == "side" and cfg.side_hold_check and not self.unloading:
            held = self.side_held(z_now, settled)
            if held is False:
                return
            if held is None and st["flag"] == "ABORTED":
                return
            q_seat = self.arm_q()
            p_seat = kin.tool_point(q_seat, mm)
            z_now = float((p_seat - st["locked"]) @ st["axis"])
        pull = None
        # never while unloading: pulling toward the robot from the body drags the box into the mast
        if (st["face"] == "top" and cfg.pull_in_cm and not self.unloading and
                abs((st["pitch_top"] or cfg.pitch_deg) - cfg.pitch_deg) >= cfg.pull_in_off_flat_deg):
            pull = self.pull_in_path(p_seat, cfg.pull_in_cm / 100.0, settled)
        if pull:
            log.info("landed %+.0f deg off flat: pulling the package in %.0f cm before the lift",
                     (st["pitch_top"] or cfg.pitch_deg) - cfg.pitch_deg, pull[-1][0] * 100)
            if not self.move_path(pull, "LIFTING", PULL_MPS):
                self.say("ABORTED during the pull-in: holding, magnet still ON", 1e9)
                st["state"] = "holding"
                return
            q_seat = self.arm_q()
            p_seat = kin.tool_point(q_seat, mm)
            settled = self.model_pitch(q_seat)
        st["lift_tilt_rad"] = 0.0
        if st["face"] == "top" and cfg.lift_tilt_deg and not pull:
            pre = self.straight(z_now, z_now + LIFT_PRE_M, 0.005, pitch=settled)
            if pre and not self.move_path(pre, "LIFTING", PRESS_MPS * 2):
                self.say("ABORTED during the lift: holding, magnet still ON", 1e9)
                st["state"] = "holding"
                return
            # "wrist up" in joint terms, probed at the zero pose as the pad and page buttons do
            ref = np.zeros(5)
            probe = ref.copy()
            probe[3] += 1e-3
            up_sign = 1.0 if kin.pose(probe)[3] > kin.pose(ref)[3] else -1.0
            q_t = self.arm_q()
            w0 = q_t[3]
            q_t[3] = float(np.clip(q_t[3] + up_sign * math.radians(cfg.lift_tilt_deg), self.lo[3], self.hi[3]))
            if not self.move_to(q_t, "LIFTING", dps=20.0):
                self.say("ABORTED during the lift: holding, magnet still ON", 1e9)
                st["state"] = "holding"
                return
            # what the joint limit let it turn, so do_place undoes exactly this much
            st["lift_tilt_rad"] = float(q_t[3] - w0)
            q_seat = self.arm_q()
            z_now = float((kin.tool_point(q_seat, mm) - st["locked"]) @ st["axis"])
            settled = self.model_pitch(q_seat)
        if st["face"] == "top" and pull:
            up = None
            for top_h in (HIGH_M,) + TOP_HIGH_CANDS_M[1:] + (0.04, 0.03):
                for p_ in (settled, settled - 6.0, settled - 12.0, settled - 18.0):
                    up = self.lift_path(p_seat, top_h - z_now, p_)
                    if up:
                        break
                if up:
                    break
        elif st["face"] == "top":
            up = None
            for top_h in (HIGH_M,) + TOP_HIGH_CANDS_M[1:] + (0.04, 0.03):
                for p_ in (settled, None, (st["pitch_top"] or cfg.pitch_deg) - 6.0):
                    up = self.straight(z_now, top_h, 0.01, pitch=p_)
                    if up:
                        break
                if up:
                    break
        else:
            up = (self.lift_path(p_seat, SIDE_LIFT_M, settled)
                  or self.lift_path(p_seat, SIDE_LIFT_M, cfg.side_pitch_deg))
        if up is None:
            self.say("magnet ON and holding, but the lift isn't solvable straight up: drive it up by hand", 1e9)
            st["state"], st["flag"] = "holding", "HOLDING"
            return
        if not self.move_path(up, "LIFTING", LIFT_MPS):
            self.say("ABORTED during the lift: holding, magnet still ON", 1e9)
            st["state"] = "holding"
            return
        st["state"], st["flag"] = "holding", "HOLDING"
        self.say("HOLDING: magnet on, lifted", 1e9)

    # ---- squaring the base up to a side face (not handeye's) ---------------------------------
    def lock_and_plan(self):
        """_lock_and_plan, its looks after each line-up move held to the box it locked first: they
        took any box, and after an 88 deg turn toward box 10 it saw box 6 and lined up to that
        instead, 57 cm off (2026-12-12)."""
        ids = self.find_ids
        try:
            return self._lock_and_plan()
        finally:
            self.find_ids = ids

    def _lock_and_plan(self):
        """lock_with_step_aside, then do_plan. With align_base, a side face the arm can't take
        from here (turned away, too near or too far, or more than ALIGN_OK_YAW_DEG off square)
        has the base moved under it and is looked at again, up to ALIGN_MAX_MOVES times."""
        st, cfg = self.st, self.cfg
        before = None   # where the box was before the last move
        moves, allowed, recoveries = 0, ALIGN_MAX_MOVES, 0
        st["side_roll"] = None   # a new box: no roll known yet for side_reach
        st["sideways"] = False   # front-on first (go_sideways)
        while True:
            st["seen_p"] = st["seen_n"] = None
            planned = self.lock_with_step_aside() and self.do_plan()
            p, n = st["seen_p"], st["seen_n"]
            if p is not None:
                self.find_ids = None   # this box (marker_id) from here on
            if not cfg.align_base or p is None or self.abort.is_set():
                return planned
            # The base moved but the box didn't, relative to it: it is up against something (three
            # corrections into a chair beside the box, 2026-11-28). Stop moving; pick if it can.
            if before is not None and float(np.linalg.norm(p[:2] - before[:2])) < ALIGN_BLOCKED_M:
                log.info("align: the box moved %.1f cm after the last line-up: the base looks blocked",
                         float(np.linalg.norm(p[:2] - before[:2])) * 100)
                if planned:
                    return True
                # Back straight off and line up again (asked for 2026-11-28: a base wedged against
                # the table came free that way): ALIGN_RECOVERIES times, ALIGN_MAX_MOVES more each.
                if recoveries < self.recoveries_front() and getattr(self.base, "move_xy", None) is not None:
                    recoveries += 1
                    allowed = moves + ALIGN_MAX_MOVES
                    self.say(f"the base looks blocked: backing up {ALIGN_RECOVER_BACK_M * 100:.0f} cm and lining up "
                             "again", 1e9)
                    if not self.drive_xy(-ALIGN_RECOVER_BACK_M, 0.0) or not self.find_marker():
                        return False
                    before = None
                    continue
                if face_elev(n) < 90.0 - FACE_TOP_DEG and self.go_sideways():
                    if not self.drive_xy(-ALIGN_RECOVER_BACK_M, 0.0) or not self.find_marker():
                        return False
                    before, allowed = None, moves + ALIGN_MAX_MOVES
                    continue
                self.say("the base didn't move the box any nearer (blocked?) and it isn't pickable from here: "
                         "move the robot or the box", 20.0)
                return planned
            if face_elev(n) >= 90.0 - FACE_TOP_DEG:
                # a top face out of reach (box 4 on a chair seat 71 cm out, 2026-11-28): the base
                # brings it in front of the arm, within reach. In reach with the magnet within
                # ALIGN_TOP_PITCH_DEG of flat: picked from here. Reachable only steeper (a short
                # wheel move): moved again, since that descent often didn't solve.
                flat = planned and abs((st["pitch_top"] or cfg.pitch_deg) - cfg.pitch_deg) <= ALIGN_TOP_PITCH_DEG
                if flat:
                    return True
                if moves >= allowed:
                    if not planned:
                        self.say(f"the top face still isn't reachable after {moves} base moves: drive "
                                 "nearer by hand", 20.0)
                    return planned
                move = self.align_move_top(p)
                if move is None or not self.drive_xy(*move) or not self.find_marker():
                    return False
                before, moves = p, moves + 1
                continue
            if abs(face_elev(n)) > FACE_SIDE_DEG:
                return planned
            # A plan is picked from here, square or not (the plan approaches square to the arm):
            # moving on to square it under ALIGN_OK_YAW_DEG drove the base into the table, ~30 s a
            # move, and the third look then read 13 deg off and gave up (2026-12-12)
            if planned:
                return True
            if moves >= allowed:
                # back straight off and line up again first (the base against the table edge
                # kept the box out of reach, 2026-12-12), ALIGN_RECOVERIES times
                if recoveries < self.recoveries_front() and getattr(self.base, "move_xy", None) is not None:
                    recoveries += 1
                    allowed = moves + ALIGN_MAX_MOVES
                    self.say(f"still not pickable after {moves} base moves: backing up "
                             f"{ALIGN_RECOVER_BACK_M * 100:.0f} cm and lining up again", 1e9)
                    if not self.drive_xy(-ALIGN_RECOVER_BACK_M, 0.0) or not self.find_marker():
                        return False
                    before = None
                    continue
                if self.go_sideways():
                    if not self.drive_xy(-ALIGN_RECOVER_BACK_M, 0.0) or not self.find_marker():
                        return False
                    before, allowed = None, moves + ALIGN_MAX_MOVES
                    continue
                self.say(f"the side face still isn't pickable after {moves} base moves: line the "
                         "robot up by hand", 20.0)
                return planned
            move = self.align_move(p, n)
            if move is None and not planned and self.go_sideways():
                # out of reach from any distance front-on, or too long a move: side-on instead
                if not self.drive_xy(-ALIGN_RECOVER_BACK_M, 0.0) or not self.find_marker():
                    return False
                before, allowed = None, moves + ALIGN_MAX_MOVES
                continue
            if move is None:
                return planned   # said why; a plan within SIDE_MAX_YAW_DEG still goes ahead
            if not self.drive_xy(*move) or not self.find_marker():
                return False
            before, moves = p, moves + 1

    def align_pan(self):
        """The side face's bearing the line-up aims for: align_face_pan_deg, or align_side_pan_deg
        once go_sideways switched to it."""
        return self.cfg.align_side_pan_deg if self.st.get("sideways") else self.cfg.align_face_pan_deg

    def recoveries_front(self):
        """Straight back-offs before go_sideways: one front-on (a wedged base came free that way,
        box 10, 2026-12-12), then side-on; ALIGN_RECOVERIES with no side-on to try."""
        if self.cfg.align_side_pan_deg is None or self.st.get("sideways"):
            return ALIGN_RECOVERIES
        return 1

    def go_sideways(self):
        """Out of reach front-on: back straight off (room to turn by the table) and aim the line-up
        at align_side_pan_deg. False when off, done already, or with no base: the caller gives up."""
        st, cfg = self.st, self.cfg
        if cfg.align_side_pan_deg is None or st.get("sideways") or getattr(self.base, "move_xy", None) is None:
            return False
        st["sideways"] = True
        self.say(f"not reachable front-on: backing up {ALIGN_RECOVER_BACK_M * 100:.0f} cm and lining up side-on "
                 f"(the box at {cfg.align_side_pan_deg:+.0f} deg of the arm)", 1e9)
        return True

    def face_bearing_off(self, p):
        """Degrees from align_face_pan_deg round to the face centre's bearing from the pan axis."""
        b = math.degrees(math.atan2(p[1], p[0] - head_cam.PAN_AXIS_X_M)) - self.align_pan()
        return (b + 180.0) % 360.0 - 180.0

    def side_reach(self, p, n, frac=0.5, toward=None):
        """The distance from the shoulder_pan axis to put a side face at (height p[2], normal n
        once squared up) for a flat pick: `frac` of the way up the longest run of ALIGN_RADII_M
        where the high, hover and contact poses all solve (the middle by default). None if none
        does. The face is tried along its own normal from the pan axis (a strafe leaves it on
        that line), or along `toward` (a unit bearing, arm frame) where a turn will put it."""
        st = self.st
        e = math.radians(face_elev(n))
        nh = n[:2] / max(1e-6, np.linalg.norm(n[:2])) if toward is None else -np.asarray(toward, float)
        axis = np.array([nh[0] * math.cos(e), nh[1] * math.cos(e), math.sin(e)])
        # Every roll do_plan would try, not just the wrist's now: with the off-axis effector the
        # roll sets the magnet's height on a side face (66 mm under the wrist at roll 0, over it
        # at 180), and a face 26 cm up read "out of reach from any distance" from the rest
        # roll (2026-12-11). The current roll first: one roll solves it most times.
        # Quarter turns only (and the roll it's at): all 11 of do_plan's took 75 s on the Jetson
        # before the base moved (2026-12-11); a side face's reach is about the magnet's height,
        # which the quarter turns span.
        now = float(self.arm_q()[4])
        # the plate's quarter turns (plate_roll), as roll_candidates lines its grid up
        rolls = [now] + [r for r in (self.plate_roll(d) for d in (-180.0, -90.0, 0.0, 90.0))
                         if self.lo[4] <= r <= self.hi[4] and abs(r - now) > math.radians(20)]
        # the roll the plan search just found for this face, alone: 5 rolls at each of 11 radii
        # took 13 s on the Jetson per line-up, nearly all at radii no roll reaches (2026-12-12)
        known = st.get("side_roll") if st.get("side_roll") is not None else _LAST_ROLL.get("side")
        # the known roll alone first (see _LAST_ROLL); every roll only if it reaches nowhere
        tries = ([[known]] if known is not None else []) + [rolls]
        keep = {k: st[k] for k in ("face", "axis", "locked")}
        try:
          for rolls in tries:
            runs, run = [], []
            for r in ALIGN_RADII_M:
                st["face"], st["axis"] = "side", axis
                # at the height the plan aims (side_up_mm up the face from what the camera saw):
                # at the edge of reach those 12 mm put a line-up at 30 cm that the plan then
                # couldn't reach, the magnet flush on a face 25 cm up (2026-12-12)
                st["locked"] = np.array([head_cam.PAN_AXIS_X_M - nh[0] * r, -nh[1] * r,
                                         float(p[2]) + self.cfg.side_up_mm / 1000.0])
                if any(all(self.face_ik(self.along(d), self.seeds, roll, tol=2.0, quick=True) is not None
                           for d in (-self.min_press_m(), 0.0, SIDE_HOVER_M, SIDE_HIGH_M))   # press first: it fails most
                       for roll in rolls):
                    run.append(r)
                elif run:
                    runs.append(run)
                    run = []
            runs.append(run)
            best = max(runs, key=len)
            if best:
                return best[int(round((len(best) - 1) * frac))]
        finally:
            st.update(keep)
        return None

    def align_move(self, p, n):
        """The base move (forward, left, metres in base_link) that puts the shoulder_pan axis on
        the face's normal at side_reach, or None with the reason said (a move under
        ALIGN_MIN_STEP_M is None quietly: already there)."""
        cfg = self.cfg
        pan = self.align_pan()
        u = np.array([math.cos(math.radians(pan)), math.sin(math.radians(pan))])
        r = (self.side_reach(p, n, ALIGN_TURN_REACH, toward=u) if cfg.align_turn else self.side_reach(p, n))
        if r is None:
            self.say(f"the side face {p[2] * 100:.0f} cm up is out of the arm's flat reach from any distance: "
                     "raise or lower the box", 20.0)
            return None
        nh = n[:2] / max(1e-6, np.linalg.norm(n[:2]))
        yaw = math.radians(cfg.arm_yaw_deg)

        def rot(a, v):
            return np.array([math.cos(a) * v[0] - math.sin(a) * v[1], math.sin(a) * v[0] + math.cos(a) * v[1]])
        turn = 0.0
        if cfg.align_turn:
            # base_link now: the face and its normal; then the base pose (T, turn) that puts the
            # face r out at align_face_pan_deg, normal back at the pan axis: f = T + R(turn) f_new
            o = np.asarray(cfg.arm_xy_m, float)
            f = o + rot(yaw, p[:2])
            f_new = o + rot(yaw, np.array([head_cam.PAN_AXIS_X_M, 0.0]) + r * u)
            turn = math.atan2(*rot(yaw, nh)[::-1]) - math.atan2(-u[1], -u[0])
            turn = (turn + math.pi) % (2 * math.pi) - math.pi
            if abs(math.degrees(turn)) < ALIGN_MIN_TURN_DEG:
                turn = 0.0
            # the turn comes first, about base_link's origin: the strafe after it is in the turned frame
            mv = rot(-turn, f - rot(turn, f_new))
        else:
            mv = rot(yaw, p[:2] + nh * r - np.array([head_cam.PAN_AXIS_X_M, 0.0]))
        d = float(np.linalg.norm(mv))
        log.info("align: face %.1f cm from the pan axis at %+.0f deg of pan, %+.0f deg off square; wanted %.0f cm "
                 "out: turn %+.0f deg, then base %+.1f cm forward, %+.1f cm left",
                 np.linalg.norm(p[:2] - [head_cam.PAN_AXIS_X_M, 0.0]) * 100,
                 math.degrees(math.atan2(p[1], p[0] - head_cam.PAN_AXIS_X_M)), side_yaw(p, n), r * 100,
                 math.degrees(turn), mv[0] * 100, mv[1] * 100)
        return self._limit_move(turn, mv)

    def _limit_move(self, turn, mv):
        """(dx, dy, turn deg) for drive_xy, or None with the reason said: a turn over
        ALIGN_MAX_TURN_DEG, a move over align_max_move_m, backing up over ALIGN_MAX_BACK_M, no
        base; None quietly when already there."""
        cfg = self.cfg
        d = float(np.linalg.norm(mv))
        if abs(math.degrees(turn)) > ALIGN_MAX_TURN_DEG:
            self.say(f"facing that box needs the base turned {math.degrees(turn):+.0f} deg (max "
                     f"{ALIGN_MAX_TURN_DEG:.0f}): turn the robot toward it and PICK again", 20.0)
            return None
        if d > cfg.align_max_move_m:
            self.say(f"lining up to that box needs the base moved {d * 100:.0f} cm (max "
                     f"{cfg.align_max_move_m * 100:.0f}): drive the robot nearer, square to the face, and PICK "
                     "again", 20.0)
            return None
        if mv[0] < -cfg.align_max_back_m:
            self.say(f"lining up would back the base up {-mv[0] * 100:.0f} cm (max {cfg.align_max_back_m * 100:.0f}), "
                     "where the camera can't see: drive the robot back from the box by hand and PICK again", 20.0)
            return None
        if turn == 0.0 and d < ALIGN_MIN_STEP_M:
            return None
        if getattr(self.base, "move_xy", None) is None or (turn and getattr(self.base, "turn", None) is None):
            self.say("no base to line up with: turn the box to face the arm's base", 20.0)
            return None
        return float(mv[0]), float(mv[1]), math.degrees(turn)

    def top_reach(self, z, u, frac=0.5):
        """The distance from the shoulder_pan axis, along bearing u (unit, arm frame), to put a
        top face at height z for a pick from above: `frac` of the way up the longest run of
        ALIGN_RADII_M where the contact, a point halfway up and the lowest hover all solve with the
        magnet within ALIGN_TOP_PITCH_DEG of the taught pitch. None if none does. (Any of
        do_plan's fallbacks let in spots 22 deg off flat whose straight descent didn't solve.)"""
        st, cfg = self.st, self.cfg
        roll = float(self.arm_q()[4])
        keep = {k: st[k] for k in ("face", "axis", "locked")}
        pitches = [cfg.pitch_deg + d for d in (0,) + PITCH_FALLBACK_DEG if abs(d) <= ALIGN_TOP_PITCH_DEG]
        runs, run = [], []
        try:
            st["face"], st["axis"] = "top", np.array([0.0, 0.0, 1.0])
            for r in ALIGN_RADII_M:
                st["locked"] = np.array([head_cam.PAN_AXIS_X_M + u[0] * r, u[1] * r, float(z)])
                if any(all(self.face_ik(self.along(h), self.seeds, roll, pitch=pa, tol=2.0, quick=True) is not None
                           for h in (0.0, TOP_HOVER_CANDS_M[-1] / 2, TOP_HOVER_CANDS_M[-1])) for pa in pitches):
                    run.append(r)
                elif run:
                    runs.append(run)
                    run = []
        finally:
            st.update(keep)
        runs.append(run)
        best = max(runs, key=len)
        return best[int(round((len(best) - 1) * frac))] if best else None

    def align_move_top(self, p, guess=False):
        """align_move for a top face: turn (align_turn) so it ends up at align_top_pan_deg (or
        align_face_pan_deg), and drive so it is top_reach out; or straight along its bearing
        without the turn. guess: p's height is only LOCATOR_TOP_UP_M over a side marker, so
        a top out of flat reach still drives up to LOCATOR_GUESS_R_M out to read the real top."""
        cfg = self.cfg
        yaw = math.radians(cfg.arm_yaw_deg)

        def rot(a, v):
            return np.array([math.cos(a) * v[0] - math.sin(a) * v[1], math.sin(a) * v[0] + math.cos(a) * v[1]])
        bearing = math.atan2(p[1], p[0] - head_cam.PAN_AXIS_X_M)
        pan = cfg.align_face_pan_deg if cfg.align_top_pan_deg is None else cfg.align_top_pan_deg
        goal = math.radians(pan) if cfg.align_turn else bearing
        u = np.array([math.cos(goal), math.sin(goal)])
        r = self.top_reach(p[2], u)
        if r is None and guess:
            # The height is a guess from a side marker (box 10 on the seh3040 table, 2026-12-07:
            # "26 cm up is out of reach" and the pick quit without moving or looking again).
            # Drive up and let the top marker, once it reads, say where the top really is.
            log.info("align (top face): a top %.0f cm up (a guess over a side marker) is out of flat reach; "
                     "driving up to %.0f cm out to read the real top", p[2] * 100, LOCATOR_GUESS_R_M * 100)
            r = LOCATOR_GUESS_R_M
        if r is None:
            self.say(f"the top face {p[2] * 100:.0f} cm up is out of the arm's reach from any distance: raise or "
                     "lower the box", 20.0)
            return None
        turn = (bearing - goal + math.pi) % (2 * math.pi) - math.pi
        if abs(math.degrees(turn)) < ALIGN_MIN_TURN_DEG:
            turn = 0.0
        o = np.asarray(cfg.arm_xy_m, float)
        f = o + rot(yaw, p[:2])
        f_new = o + rot(yaw, np.array([head_cam.PAN_AXIS_X_M, 0.0]) + r * u)
        mv = rot(-turn, f - rot(turn, f_new))
        log.info("align (top face): %.1f cm from the pan axis at %+.0f deg of pan, %.0f cm up; wanted %.0f cm out: "
                 "turn %+.0f deg, then base %+.1f cm forward, %+.1f cm left",
                 np.linalg.norm(p[:2] - [head_cam.PAN_AXIS_X_M, 0.0]) * 100, math.degrees(bearing), p[2] * 100,
                 r * 100, math.degrees(turn), mv[0] * 100, mv[1] * 100)
        return self._limit_move(turn, mv)

    def drive_xy(self, dx, dy, turn_deg=0.0):
        """Turn the base turn_deg (+ counter-clockwise) in place, then strafe it (dx forward, dy
        left, metres), with the arm at rest. True if it ran the whole way."""
        st = self.st
        if st["rest_q"] is None or self.mag.on:
            self.say("lining up needs the arm at rest with the magnet off", 20.0)
            return False
        if np.max(np.abs(self.arm_q() - st["rest_q"])) > math.radians(3) and not self.go_rest():
            return False
        st["flag"] = "MOVING"
        turned = (f"turning {abs(turn_deg):.0f} deg {'left' if turn_deg > 0 else 'right'}, then "
                  if turn_deg else "")
        self.say(f"LINING UP: {turned}base {dx * 100:+.0f} cm forward, {dy * 100:+.0f} cm left, then looking again",
                 1e9)
        if turn_deg and not self.base.turn(turn_deg, self.cfg.align_turn_dps):
            st["flag"] = "ABORTED"
            self.say("ABORTED: base stopped", 1e9)
            return False
        if not self.base.move_xy(dx, dy, self.cfg.align_mps):
            st["flag"] = "ABORTED"
            self.say("ABORTED: base stopped", 1e9)
            return False
        st["flag"] = "HELD"
        return True

    def side_held(self, z_now, pitch):
        """Not handeye's (side_hold_check): look, pull SIDE_HOLD_CHECK_M straight back off the face,
        look again. The box came too: True. It stayed put: False, after backing off to the
        stand-off and switching the magnet off. Can't tell (marker hidden): None, and the pick
        lifts as before. A standing box the magnet hadn't grabbed was lifted against and tipped
        over (2026-11-28). Before and after, not against the lock: the press can push the box."""
        st, kin, mm = self.st, self.kin, self.hc.magnet_m

        def box_at():
            ents = self.entries(self.marker_id, n=5, timeout=2.0, give_up_s=1.5)
            if not ents:
                return None
            hp = self.head_now()
            T = self.hc.matrix(hp["head_pan"], hp["head_tilt"])
            return (T @ np.append(np.median([m["target_pt"] for m in ents], 0), 1.0))[:3]
        p_before = box_at()
        if p_before is None:
            log.info("hold check: marker hidden, can't tell: lifting")
            return None
        back = self.straight(z_now, z_now + SIDE_HOLD_CHECK_M, 0.005, pitch=pitch)
        if back is None or not self.move_path(back, "LIFTING", PRESS_MPS * 2):
            log.info("hold check: couldn't pull back (%s)", "aborted" if st["flag"] == "ABORTED" else "no path")
            return None
        p_now = box_at()
        if p_now is None:
            log.info("hold check: marker hidden after the pull, can't tell: lifting")
            return None
        came = float((p_now - p_before) @ st["axis"])
        log.info("hold check: pulled back %.1f cm, the box came %.1f cm", SIDE_HOLD_CHECK_M * 100, came * 100)
        if came >= SIDE_HOLD_CAME * SIDE_HOLD_CHECK_M:
            return True
        out = self.straight(z_now + SIDE_HOLD_CHECK_M, max(st["high_m"], z_now + SIDE_HOLD_CHECK_M), 0.01, pitch=pitch)
        if out:
            self.move_path(out, "MOVING", DESCEND_MPS)
        self.magnet_set(False)
        st["state"], st["flag"] = "lock", "ABORTED"
        self.say("the magnet didn't hold the box (it stayed put when the arm pulled back): backed off without "
                 "lifting. Check the disc lines up with the magnet, then PICK again", 1e9)
        return False

    def drive_base(self, dist_m):
        """handeye cmd_pick.drive_base: True if the base ran the whole way."""
        self.st["flag"] = "MOVING"
        self.publish()
        ok = bool(self.base.move(dist_m, BASE_SPEED_MPS))
        if not ok:
            self.st["flag"] = "ABORTED"
            self.say("ABORTED: base stopped", 1e9)
        return ok

    def drive_timed(self, dist_m):
        """Straight by dist_m on the clock, not the odometry: for a back-off and its return, which
        must cancel. The head is on the basket and the raised box in its view, and both ride along:
        odometry seeing half the motion would drive one of the two twice as far, into the table."""
        self.st["flag"] = "MOVING"
        self.publish()
        ok = bool(self.base._drive(math.copysign(BASE_SPEED_MPS, dist_m), 0.0, 0.0, abs(dist_m) / BASE_SPEED_MPS))
        log.info("base: %+.0f cm on the clock, %s", dist_m * 100, "done" if ok else "stopped")
        if not ok:
            self.st["flag"] = "ABORTED"
            self.say("ABORTED: base stopped", 1e9)
        return ok

    def do_place(self, q_pl=None, base_back=True):
        """handeye cmd_pick.do_place: back the base off, via rest to a few cm above the place pose
        (its tilt kept), straight down, magnet off, rest, base back. True if released there.
        q_pl / base_back: unload() puts it on the table pose, the base where it is."""
        st, cfg, kin, mm = self.st, self.cfg, self.kin, self.hc.magnet_m
        q_pl = st["place_q"] if q_pl is None else q_pl
        if self.pose_stale(q_pl):
            which = "table" if q_pl is st.get("table_q") else "place"
            self.say(f"NOT placing: the {which} pose was taught with the old magnet, and the new one would land "
                     f"~7 cm from it. Holding the package: drive it over the spot, then Save {which}", 1e9)
            return False
        tool = kin.tool_point(q_pl, mm)
        axis = kin.flange(q_pl)[:3, 2]
        lo_f, hi_f = self.lo - math.radians(2.5), self.hi + math.radians(2.5)
        path = None
        for h in (0.06, 0.04, 0.02):
            pts, seed, ok = [], [q_pl], True
            for hh in np.arange(0.0, h + 1e-9, 0.01)[::-1]:
                r = self._ik(kin, tool + [0, 0, hh], seed, lo_f, hi_f, mm, float(q_pl[4]),
                             tilt_tol_deg=3.0, axis=axis)
                if r is None:
                    ok = False
                    break
                pts.append((hh, r[0]))
                seed = [r[0]]
            if ok:
                path = pts
                break
        backed = False
        table_back = 0.0
        if base_back and self.base is not None and cfg.base_back_cm:
            log.info("place: base backing off %.0f cm before the carry", cfg.base_back_cm)
            if not self.drive_base(-cfg.base_back_cm / 100.0):
                return False
            backed = True
        # The lift's wrist tilt, turned back the same amount once clear of the table and before
        # the swing to rest (2026-11-20: asked for on the real robot).
        if st["lift_tilt_rad"]:
            q_u = self.arm_q()
            q_u[3] = float(np.clip(q_u[3] - st["lift_tilt_rad"], self.lo[3], self.hi[3]))
            if not self.move_to(q_u, "MOVING", dps=20.0):
                return False
            st["lift_tilt_rad"] = 0.0
        carry_dps = PICK_DPS
        if st["face"] == "side":
            carry_dps = SIDE_CARRY_DPS
            q_h = self.arm_q()
            back = self.pull_in_path(kin.tool_point(q_h, mm), SIDE_RETRACT_M, self.model_pitch(q_h))
            if back is None:
                log.info("place: the side-held box can't come straight back here: slow swing to rest instead")
            elif not self.move_path(back, "MOVING", LIFT_MPS / 2):
                return False
        # Unloading onto the table pose (table_back_cm): the base back first, then the arm up and the
        # wrist turned out there, then in. Turned first, by the basket, the turn knocked the box
        # off the magnet (2026-12-12, the operator's order).
        if self.unloading and self.base is not None and cfg.table_back_cm:
            table_back = cfg.table_back_cm / 100.0
            log.info("unload: base back %.0f cm while the arm goes up, wrist turned, then in to the table pose",
                     table_back * 100)
            # both at once (asked for 2026-12-12): the base on its own thread, the arm here
            import threading
            res = {}
            th = threading.Thread(target=lambda: res.update(ok=bool(self.base.move(-table_back, BASE_SPEED_MPS))),
                                  daemon=True)
            th.start()
            if self.long_ee():
                self.raise_to(float(self.kin.tool_point(self.arm_q(), mm)[2]) + CARRY_TURN_UP_M, quiet=True)
            th.join()
            if not res.get("ok"):
                st["flag"] = "ABORTED"
                self.say("ABORTED: base stopped", 1e9)
                return False
        # ...and over the table the wrist rolled to hold the box as high as it goes (the plate is
        # 66 mm off the roll axis), turned to the pose's own roll only once there (asked for
        # 2026-12-12): table_hi is that roll at the pose over the table, or None
        roll_to = float(q_pl[4])
        table_hi = None
        if UNLOAD_HIGH_ROLL and self.unloading and path and self.long_ee():
            best = None
            for r in np.radians(np.arange(math.degrees(self.lo[4]), math.degrees(self.hi[4]) + 1e-6, 5.0)):
                x = np.array([*path[0][1][:4], r])
                if not self.clear_of_body(x) or self.self_clearance(x) < SELF_CLEAR_PATH_M:
                    continue
                z = float(self.effector_points(x)[:, 2].min())
                if best is None or z > best[0]:
                    best = (z, r)
            if best is not None and abs(best[1] - roll_to) > math.radians(5.0):
                table_hi = best[1]
                roll_to = table_hi
                log.info("unload: wrist at %+.0f deg on the way in (plate %.0f cm up), %+.0f at the table",
                         math.degrees(table_hi), best[0] * 100, math.degrees(float(q_pl[4])))
        if self.long_ee():
            # Not via rest: up, the wrist turned to the place's roll out there, then straight over.
            # An Unload only tilts up here, its roll kept: the arm reaches out over the table first
            # and turns there, away from the body (asked for 2026-12-12; turned by the basket, the
            # box went round close to the robot)
            if self.unloading:
                roll_to = float(self.arm_q()[4])
            if self.unloading:
                pass   # unload_carry (or the replay) lifts, tilts and turns
            elif not self.turn_up_high(roll_to, carry_dps, tilt=True,   # tilted up first, then turned (the operator, 2026-12-12)
                                    
                                     up_m=0.0 if table_back else CARRY_TURN_UP_M):
                return False
        elif st["rest_q"] is not None and not self.move_to_rest(carry_dps):
            return False
        if not path:
            # the angle can't be kept: the highest pose straight above with it free, then a short
            # joint move down; none at all: refuse, never a blind joint swing onto the spot (handeye)
            def res(x, hh):
                qq = np.array([*x, q_pl[4]])
                pen = np.concatenate([np.maximum(0, lo_f[:4] - x), np.maximum(0, x - hi_f[:4])]) * 5
                return np.concatenate([kin.tool_point(qq, mm) - (tool + [0, 0, hh]), 0.01 * (x - q_pl[:4]), pen])
            for h in (0.06, 0.04, 0.03, 0.02, 0.015):
                x, _ = head_cam._lm(lambda x_, hh=h: res(x_, hh), q_pl[:4].copy(), iters=200)
                q_pre = np.array([*x, q_pl[4]])
                if (np.all(q_pre >= lo_f) and np.all(q_pre <= hi_f) and
                        np.linalg.norm(kin.tool_point(q_pre, mm) - tool - [0, 0, h]) < 0.003):
                    path = [(h, q_pre)]
                    break
        if not path:
            self.say("can't approach the place pose from above (it is at the arm's joint limits): drive the "
                     "package there and Release by hand, or teach a place away from the limits", 1e9)
            return False
        if path[0][0] < 0.04:
            log.info("place: only %.1f cm of room above the place pose (joint limits)", path[0][0] * 100)
        # place_hover: let go up there (the descent pressed the box onto the place spot, 2026-11-28),
        # felt for from higher up so a box already there is landed on; an unload still sets it
        # down on the table
        placed_spot = None
        if cfg.place_hover and not self.unloading:
            h_rel = path[0][0]
            if cfg.place_release_cm is not None:   # lower than the hover: path solved all the way down
                h_rel = min(h_rel, max(0.0, cfg.place_release_cm / 100.0))
            # Not handeye's: place_spots_cm, tried in order. Each is felt for from above; one where
            # the box sits on something above the floor is taken: up, and the next. The last one
            # is stacked on (left/right halves of the basket, 2026-11-28).
            spots = [np.array([dx / 100.0, dy / 100.0, 0.0]) for dx, dy in (cfg.place_spots_cm or [(0.0, 0.0)])]
            seen = st.get("spots_seen_taken")
            # what the camera saw in the basket first, then what this process filled; the touch
            # below has the last word either way
            order = sorted(range(len(spots)), key=lambda i: ((i in seen) if seen is not None else False,
                                                             seen is None and i in _FILLED_SPOTS))
            if order != list(range(len(spots))):
                log.info("place: spot(s) %s filled earlier: trying %s first",
                         ", ".join(str(i + 1) for i in sorted(_FILLED_SPOTS)), order[0] + 1)
            # A spot the head saw taken is never placed on: it was only tried last, and with the
            # free one out of reach box 10 was stacked on box 6 (2026-12-12)
            if seen:
                order = [i for i in order if i not in seen]
                if not order:
                    self.say("NOT placing: the basket look sees every half taken. Holding the package: drive it "
                             "somewhere free by hand and Release", 1e9)
                    return False
            tried = 0
            for n_, k in enumerate(order):
                off = spots[k]
                last = n_ == len(order) - 1
                # the place pose's tilt turned with the pan to this spot: a 5-joint arm can't hold
                # the same direction in space at another bearing
                b = (math.atan2(tool[1] + off[1], tool[0] + off[0] - head_cam.PAN_AXIS_X_M)
                     - math.atan2(tool[1], tool[0] - head_cam.PAN_AXIS_X_M))
                ax = np.array([math.cos(b) * axis[0] - math.sin(b) * axis[1],
                               math.sin(b) * axis[0] + math.cos(b) * axis[1], axis[2]])
                above = self._above_path(tool + off, path[0][1], h_rel, q_pl, ax, lo_f, hi_f)
                if above is None:
                    log.info("place: spot %d (%+.0f, %+.0f cm) doesn't solve from above: skipped", k + 1,
                             off[0] * 100, off[1] * 100)
                    if not last or tried:
                        continue
                    if seen:
                        self.say(f"NOT placing: the basket look sees spot(s) {', '.join(str(i + 1) for i in sorted(seen))} "
                                 f"taken, and spot {k + 1} can't be come at over the rim from here. Holding the "
                                 "package: drive it over the free half by hand and Release", 1e9)
                        return False
                    log.info("place: no room to come in above the place pose: releasing at %.0f cm, blind",
                             h_rel * 100)
                    if not self.move_to(path[0][1], "MOVING", dps=carry_dps):
                        return False
                    break
                tried += 1
                if not self.move_to(above[0][1], "MOVING", dps=carry_dps):
                    return False
                # a half the depth saw empty: fast down to a few cm over the release, felt the rest
                dk = st.get("spots_depth") or []
                dep = dk[k] if k < len(dk) else None
                empty = (dep is not None and dep[0] is not None and dep[0] < PLACE_DEPTH_EMPTY_FRAC
                         and dep[1] < min(-PLACE_DEPTH_BELOW_M, PLACE_DEPTH_TOP_M))
                down = above[1:]
                fast = [pt for pt in down if pt[0] >= h_rel + PLACE_FAST_ABOVE_M] if empty else []
                self.torque_limit(cfg.press_torque)
                try:
                    if fast:
                        # Not felt: the servos lag further behind as they speed up, and the felt
                        # descent at this speed read that as landing 10-12 cm up and let the box go
                        # there over an empty basket (2026-11-29). The depth said empty down to
                        # here, the torque is the press's, and the slow feel below has the last cm.
                        if not self.move_path(fast, "DESCENDING", DESCEND_MPS):
                            return False
                    if not self.move_path(down[len(fast):], "DESCENDING", PLACE_FEEL_MPS, stop_when=self._contact_watch()):
                        return False
                finally:
                    self.torque_limit(FULL_TORQUE)
                z = float(kin.tool_point(self.arm_q(), mm)[2] - tool[2])
                taken = z > h_rel + PLACE_CONTACT_M
                if taken and not last:
                    _FILLED_SPOTS.add(k)
                    log.info("place: spot %d taken (sat on something %.1f cm up): trying spot %d", k + 1, z * 100,
                             order[n_ + 1] + 1)
                    if not self.move_to(above[0][1], "MOVING", dps=carry_dps):
                        return False
                    continue
                log.info("place: releasing %.1f cm above the place pose at spot %d (%s)", z * 100, k + 1,
                         "on top of a box: every spot taken" if taken else "nothing under it")
                _FILLED_SPOTS.add(k)
                placed_spot = k
                break
        elif self.unloading:
            # Onto the taught table pose: felt, at the press torque, stopping at contact, as the basket
            # and the free spot are. Driven blind at full torque to the pose it pressed the box into
            # the table (2026-12-07): the pose was taught at the table, the box under the magnet adds
            # its height, and a stiff joint drives on through it.
            # table_back_cm: the box brought up over the pose's height with the base backed off,
            # then driven in to it; up and out the same way after. Swung straight to the pose the
            # box caught the table's edge on the way (2026-12-12).
            motion = self.unload_motion()
            if motion is not None:
                if not self.replay_unload(motion):
                    return False
            elif not self.unload_carry(q_pl, path, tool, axis, lo_f, hi_f):
                return False
            if table_back and not self.drive_base(table_back):
                return False
            if np.max(np.abs(self.arm_q() - path[0][1])) > math.radians(2.0) and \
                    not self.move_to(path[0][1], "MOVING", dps=LONG_EE_ROLL_DPS):
                return False
            self.torque_limit(cfg.press_torque)
            try:
                if not self.move_path(path[1:] + [(0.0, q_pl)], "DESCENDING", PLACE_FEEL_MPS,
                                      stop_when=self._contact_watch()):
                    return False
            finally:
                self.torque_limit(FULL_TORQUE)
            log.info("place: releasing %.1f cm above the table pose",
                     float(kin.tool_point(self.arm_q(), mm)[2] - tool[2]) * 100)
        elif not self.move_to(path[0][1], "MOVING", dps=carry_dps) or \
                not self.move_path(path[1:] + [(0.0, q_pl)], "DESCENDING", DESCEND_MPS):
            return False
        if self.magnet_set(False) is not False:
            self.say("placed, but the magnet did not confirm OFF: check it", 1e9)
            st["flag"] = "ABORTED"
            return False
        self.clock.sleep(0.3)
        st["state"], st["flag"] = "lock", "HELD"
        if not self.unloading:   # in the basket now (an unload's box leaves it in unload())
            cargo_add(self.marker_id, placed_spot)
        self.say("placed: back to rest", 8.0)
        if table_back:
            # up off it, the base where it is: the robot stays by the table (asked for 2026-12-12)
            self.move_to(path[0][1], "MOVING", dps=PICK_DPS)
        self.go_rest()
        if self.unloading and getattr(self, "_table_spot", None) is not None:
            self._table_used = getattr(self, "_table_used", []) + [self._table_spot]
            self._table_spot = None
        if self.unloading and getattr(self, "_head_pre", None) is not None:
            self.move_head(*self._head_pre)
            self._head_pre = None
        if not self.unloading and placed_spot is not None and self.cam is not None:
            # The head looks into the basket and confirms the box is there (asked for 2026-12-12)
            seen = self.look_in_basket(q_pl, confirm=True)
            if seen is None:
                self.say(f"placed in spot {placed_spot + 1}; the head couldn't look to confirm it", 8.0)
            elif placed_spot in seen:
                self.say(f"placed: confirmed in spot {placed_spot + 1} of the basket", 8.0)
            else:
                self.say(f"placed, but the basket look doesn't see a box in spot {placed_spot + 1}: check it", 1e9)
        if self.backs_out and not self.unloading and self.head_goal:
            # Up off the basket before the caller drives: the basket moves with the robot, so the
            # odometry saw a 17 cm strafe as 2 and a 20 cm back-off as 0, and both ran on to their
            # time cap (2026-12-16).
            self.move_head(0.0, BACK_OUT_TILT_DEG)
            self.clock.sleep(0.8)   # the odometry resumes 0.6 s after the head stops (arm_driver VO_SETTLE_S)
        # Not when the caller backs out after (arm_driver's back_out, a package task): forward 5 cm
        # at 5 cm/s only to drive the same 5 cm back straight after was ~2 s of every task's pick
        # (2026-12-14). The back-out counts the back-off in (MoveLog), so it ends where it would.
        if backed and not self.backs_out:
            self.drive_base(cfg.base_back_cm / 100.0)
            st["flag"] = "HELD"
        return True

    def unload_motion(self):
        """UNLOAD_MOTION_FILE's recorded unload ({"lift_rel_deg": [...], "carry_deg": [...]}), or
        None (no file, unreadable: the up/out carry)."""
        import json as _json
        f = pathlib.Path(__file__).resolve().parents[1] / UNLOAD_MOTION_FILE
        try:
            m = _json.loads(f.read_text())
            return m if m.get("carry_deg") else None
        except (OSError, ValueError):
            return None

    def replay_unload(self, m):
        """The recorded unload from where the pick ended: its lift as offsets from here, then its
        carry as recorded, each one continuous move. True if it got to the end."""
        q0 = np.degrees(self.arm_q())
        rel = [np.clip(np.radians(q0 + np.asarray(d, float)), self.lo, self.hi) for d in m.get("lift_rel_deg", [])]
        ab = [np.radians(np.asarray(q, float)) for q in m["carry_deg"]]
        log.info("unload: the recorded motion, %d lift and %d carry frames", len(rel), len(ab))
        if rel and not self.move_path([(0.0, q) for q in rel], "LIFTING", UNLOAD_REPLAY_MPS):
            return False
        return self.move_path([(0.0, q) for q in ab], "MOVING", UNLOAD_REPLAY_MPS)

    def _line(self, q0, p1, a1, roll, tols):
        """Straight-line poses from q0's magnet to p1, 1 cm apart, the plate's axis swung from
        q0's to a1 (None: kept), the roll fixed, each at the first tilt tolerance that solves,
        seeded from the last. -> (poses, the share of the line solved)."""
        kin, mm = self.kin, self.hc.magnet_m
        lo_f, hi_f = self.lo - math.radians(2.5), self.hi + math.radians(2.5)
        p0, a0 = kin.tool_point(q0, mm), kin.flange(q0)[:3, 2]
        n = max(2, int(np.linalg.norm(p1 - p0) * 100))
        out, seed = [], [q0]
        for k in range(1, n + 1):
            f = k / n
            ax = kin.flange(seed[0])[:3, 2] if a1 is None else (
                a0 if math.acos(float(np.clip(a0 @ a1, -1, 1))) < 1e-6 else
                (math.sin((1 - f) * math.acos(float(np.clip(a0 @ a1, -1, 1)))) * a0 +
                 math.sin(f * math.acos(float(np.clip(a0 @ a1, -1, 1)))) * a1) /
                math.sin(math.acos(float(np.clip(a0 @ a1, -1, 1)))))
            r = None
            for tol in tols:
                r = self._ik(kin, p0 + (p1 - p0) * f, seed + list(self.seeds), lo_f, hi_f, mm, roll,
                             tilt_tol_deg=tol, axis=ax)
                if r is not None:
                    break
            if r is None:
                return out, (k - 1) / n
            out.append(r[0])
            seed = [r[0]]
        return out, 1.0

    def unload_carry(self, q_pl, path, tool, axis, lo_f, hi_f):
        """The unload's carry from the basket to over the table pose (UNLOAD_UP_M ...): up, tilted,
        raised, turned, straight across, at path[0] (the hover over the pose). True if there."""
        kin, mm = self.kin, self.hc.magnet_m
        roll, z_c = float(q_pl[4]), float(kin.tool_point(path[0][1], mm)[2])
        # the head on the basket again after the place: track_box leaves it on the table, and the
        # next box of an Unload all was looked for there, unseen (2026-12-12)
        self._head_pre = (self.head_goal["head_pan"], self.head_goal["head_tilt"]) if self.head_goal else None
        q = self.arm_q()
        up, _ = self._line(q, kin.tool_point(q, mm) + [0, 0, UNLOAD_UP_M], None, float(q[4]), (4.0, 15.0))
        if up and not self.move_path([(0.0, x) for x in up], "LIFTING", LIFT_MPS):
            return False
        q, best = self.arm_q(), None
        for sg in (1.0, -1.0):
            x = q.copy()
            x[3] += sg * math.radians(UNLOAD_TILT_DEG)
            if self.lo[3] <= x[3] <= self.hi[3] and (best is None or kin.tool_point(x, mm)[2] > best[0]):
                best = (float(kin.tool_point(x, mm)[2]), x)
        if best is not None and not self.move_to(best[1], "LIFTING", dps=20.0):
            return False
        h = np.radians([*UNLOAD_HIGH_DEG, 0.0])
        h[4] = self.arm_q()[4]
        if not self.move_to(h, "LIFTING", dps=PICK_DPS):
            return False
        hr = h.copy()
        hr[4] = roll
        if abs(float(h[4] - roll)) > math.radians(2.0) and not self.move_to(hr, "MOVING", dps=LONG_EE_ROLL_DPS):
            return False
        if getattr(self, "_unload_backed", 0.0):
            back, self._unload_backed = self._unload_backed, 0.0
            if not self.drive_timed(back):
                return False
        across, f = self._line(self.arm_q(), np.array([tool[0], tool[1], z_c]), axis, roll, (4.0, 8.0, 15.0))
        log.info("unload: up %.0f cm, wrist tilted %.0f deg, raised to %.0f cm, turned to %+.0f deg, across %.0f%% "
                 "of the way at %.0f cm", UNLOAD_UP_M * 100, UNLOAD_TILT_DEG,
                 kin.tool_point(hr, mm)[2] * 100, math.degrees(roll), f * 100, z_c * 100)
        if f < UNLOAD_ACROSS_MIN:
            self.say(f"NOT placing: no straight way across to the table from up here ({f:.0%} solved): holding "
                     "the box where it is", 1e9)
            return False
        if across and not self.move_path([(0.0, x) for x in across], "MOVING", DESCEND_MPS):
            return False
        return self.move_to(path[0][1], "MOVING", dps=20.0)

    def out_over(self, q_over):
        """Unload's reach out over the table: q_over's arm with the wrist roll it has now, so the
        turn to q_over's roll is made out there, away from the body. Where that hangs the effector
        lower than q_over does (the plate is 66 mm off the roll axis), the roll nearest it that
        doesn't, toward q_over's: never lower over the table than the planned hover."""
        now, goal = float(self.arm_q()[4]), float(q_over[4])
        floor = float(self.effector_points(q_over)[:, 2].min()) - 0.005
        n = max(1, int(abs(goal - now) / math.radians(5.0)))
        for k in range(n + 1):
            r = now + (goal - now) * k / n
            x = np.array([*q_over[:4], r])
            if float(self.effector_points(x)[:, 2].min()) >= floor and self.clear_of_body(x):
                log.info("unload: out over the table with the wrist at %+.0f deg, turned to %+.0f there",
                         math.degrees(r), math.degrees(goal))
                return x
        return np.asarray(q_over, float)

    def table_points(self, aim):
        """The head on `aim` (arm frame), one depth frame -> (its points in the arm frame, the
        table's height: the commonest 1 cm from 15 cm under the table pose's magnet to 5 cm over),
        or None (no camera, no depth, under 100 points there). The head goes back."""
        st, kin, mm = self.st, self.kin, self.hc.magnet_m
        tz = float(kin.tool_point(st["table_q"], mm)[2])
        back = (self.head_goal["head_pan"], self.head_goal["head_tilt"])
        if self.cam is None or not self.move_head(*self.aim_head_at(np.asarray(aim, float))):
            return None
        try:
            self.clock.sleep(0.5)   # the frames from mid-turn carry the old head angle
            fr = self.cam.latest()
        finally:
            self.move_head(*back)
        if fr is None or fr.get("depth") is None or fr.get("head_deg") is None:
            return None
        d, K = np.asarray(fr["depth"], float), np.asarray(fr["K"], float)
        vs, us = np.mgrid[0:d.shape[0]:4, 0:d.shape[1]:4]
        z = d[vs, us]
        ok = (z > 0.1) & (z < 2.0)
        u, v, z = us[ok], vs[ok], z[ok]
        T = self.hc.matrix(*fr["head_deg"])
        P = (T[:3, :3] @ np.vstack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])).T + T[:3, 3]
        band = P[(P[:, 2] > tz - 0.15) & (P[:, 2] < tz + 0.05) & (P[:, 0] > 0.10)]
        if len(band) < 100:
            log.info("table: %d points at table height in view", len(band))
            return None
        cnt, edges = np.histogram(band[:, 2], bins=np.arange(tz - 0.15, tz + 0.05 + 1e-9, 0.01))
        k = int(np.argmax(cnt))
        return P, float(np.median(band[(band[:, 2] >= edges[k] - 0.01) & (band[:, 2] < edges[k + 1] + 0.01), 2]))

    def table_align(self):
        """Square up to the table and bring its near edge table_edge_cm ahead of the arm's base,
        as when the table pose was taught (asked for 2026-12-12: unloads went wrong with the robot
        off the table). The arm at rest, magnet off. -> False only when the base stopped (aborted);
        an edge it can't see leaves the robot where it is, said."""
        cfg, st = self.cfg, self.st
        want = cfg.table_edge_cm / 100.0
        for k in range(TABLE_ALIGN_TRIES):
            got = self.table_points([want + 0.08, 0.0, float(self.kin.tool_point(st["table_q"], self.hc.magnet_m)[2]) - 0.05])
            if got is None:
                self.say("table align: can't see the table: unloading from here", 8.0)
                return True
            P, level = got
            on = P[(np.abs(P[:, 2] - level) < TABLE_LEVEL_M) & (np.abs(P[:, 1]) < TABLE_EDGE_HALF_M) & (P[:, 0] > 0.10)]
            ys, xs = [], []
            for y0 in np.arange(-TABLE_EDGE_HALF_M, TABLE_EDGE_HALF_M, TABLE_EDGE_BIN_M):
                b = on[(on[:, 1] >= y0) & (on[:, 1] < y0 + TABLE_EDGE_BIN_M), 0]
                if len(b) >= 5:
                    ys.append(y0 + TABLE_EDGE_BIN_M / 2)
                    xs.append(float(np.percentile(b, 3)))
            if len(ys) < 6:
                self.say(f"table align: the table's edge isn't in view ({len(ys)} strips): unloading from here", 8.0)
                return True
            ys, xs = np.array(ys), np.array(xs)
            fit = np.polyfit(ys, xs, 1)
            for _ in range(2):   # drop strips off the line (a box, a leg): refit
                keep = np.abs(np.polyval(fit, ys) - xs) < 0.02
                if keep.sum() >= 6:
                    fit = np.polyfit(ys[keep], xs[keep], 1)
            slope, x0 = float(fit[0]), float(fit[1])
            turn = math.degrees(math.atan(slope))   # the edge receding to the left: turn left
            dx = x0 * math.cos(math.atan(slope)) - want
            log.info("table align: table %.1f cm up, edge %.1f cm ahead at %+.1f deg (%d strips); want %.0f cm: "
                     "turn %+.1f deg, %+.1f cm forward", level * 100, x0 * 100, turn, len(ys), want * 100, turn, dx * 100)
            if abs(dx) <= TABLE_ALIGN_TOL_M and abs(turn) <= TABLE_ALIGN_TOL_DEG:
                self.say(f"table align: lined up, edge {x0 * 100:.0f} cm ahead, square", 8.0)
                return True
            if abs(dx) > TABLE_ALIGN_MAX_M:
                self.say(f"table align: the table's edge reads {x0 * 100:.0f} cm ahead, too far to trust: "
                         "unloading from here", 8.0)
                return True
            if not self.drive_xy(dx, 0.0, turn if abs(turn) > TABLE_ALIGN_TOL_DEG else 0.0):
                return False
        return True

    def table_free_shift(self):
        """Before an Unload onto the taught table pose: the head on where its box would land, depth
        read at "here" and table_spot_shift_cm left and right of it. -> the first free one's
        sideways shift (m, + left: the base strafes that far), None when none is, 0.0 when it
        can't tell (no camera, no depth, too few table points): the taught pose, as before."""
        st, cfg, kin, mm = self.st, self.cfg, self.kin, self.hc.magnet_m
        q = st["table_q"]
        tool = kin.tool_point(q, mm)
        ax = kin.flange(q)[:3, 2]
        fwd = -ax[:2] / max(1e-6, float(np.linalg.norm(ax[:2])))   # the plate faces the box
        centre = tool[:2] + fwd * TABLE_BOX_AHEAD_M
        sh = cfg.table_spot_shift_cm / 100.0
        back = (self.head_goal["head_pan"], self.head_goal["head_tilt"])
        aim = self.aim_head_at(np.array([*centre, tool[2] - 0.05]))
        if self.cam is None or not self.move_head(*aim):
            return 0.0
        try:
            # a frame whose head angle is the aim's: 0.5 s after the head swung over from the basket
            # one still carried the basket's, every spot "unseen" (2026-12-12)
            # A frame's head_deg is the head's LAST READING (RosCamera): read it here, or a frame of
            # the table carried the basket's angle and every spot read "unseen" (2026-12-12)
            self.clock.sleep(0.5)
            self.head_now()
            fr = self.cam.latest()
            t_end = self.clock.monotonic() + 3.0
            while (fr is None or fr.get("head_deg") is None
                   or max(abs(fr["head_deg"][0] - aim[0]), abs(fr["head_deg"][1] - aim[1])) > 3.0) \
                    and self.clock.monotonic() < t_end:
                self.clock.sleep(0.2)
                self.head_now()
                fr = self.cam.latest()
        finally:
            self.move_head(*back)
        # The spots this Unload all has filled (offsets from where it started, cleared after 10 min
        # idle): a blind look takes the next of here / left / right from them instead. The second
        # look of a two-box run saw only 90 points at 6 cm, every spot "unseen", twice (2026-12-12)
        now = self.clock.monotonic()
        if now - getattr(self, "_table_t", -1e9) > 600.0:
            self._table_used, self._table_off = [], 0.0
        self._table_t = now

        def by_memory(why):
            for o in (0.0, sh, -sh):
                if all(abs(o - u) > 0.03 for u in self._table_used):
                    log.info("table spots: %s: by this run's own placements %s the next is %+.0f cm",
                             why, [round(u * 100) for u in self._table_used], o * 100)
                    return o - self._table_off
            return None
        if fr is None or fr.get("depth") is None or fr.get("head_deg") is None:
            return by_memory("no depth frame")
        d, K = np.asarray(fr["depth"], float), np.asarray(fr["K"], float)
        vs, us = np.mgrid[0:d.shape[0]:4, 0:d.shape[1]:4]
        z = d[vs, us]
        ok = (z > 0.1) & (z < 1.5)
        u, v, z = us[ok], vs[ok], z[ok]
        T = self.hc.matrix(*fr["head_deg"])
        P = (T[:3, :3] @ np.vstack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])).T + T[:3, 3]
        win = P[(np.abs(P[:, 0] - centre[0]) < 0.16) & (np.abs(P[:, 1] - centre[1]) < sh + TABLE_RING_M[1] + 0.02)
                & (P[:, 2] > tool[2] - 0.25) & (P[:, 2] < tool[2] + 0.05)]
        log.info("table spots: frame head %s (aimed %.0f/%.0f), %d points, heights %s cm, %d in the window",
                 [round(float(x)) for x in fr["head_deg"]], aim[0], aim[1], len(P),
                 np.round(np.percentile(P[:, 2], [5, 50, 95]) * 100, 1) if len(P) else [], len(win))
        if len(win) == 0 and len(P) >= 1000 and not self._table_used:
            # Plenty seen and none of it table where the box would land: the robot isn't at the
            # table. It went on to place there, over the floor, on "the next is +0 cm" (2026-12-16).
            log.info("table spots: no table where the box would land")
            return None
        if len(win) < 100:
            return by_memory(f"{len(win)} table points in view")
        # the table: the commonest 1 cm of height in that window (its biggest flat surface). The
        # 20th percentile of a deeper window read 9.3 cm with the table ~18 up, the floor or the
        # robot's front in it, and every spot "taken" (2026-12-12)
        # the table under the box tops: a box placed last time is a flat top at about tool[2], and
        # read as the table it let every spot through (table 20.3 cm, the real one 12.4, 2026-12-12)
        cnt, edges = np.histogram(win[:, 2], bins=np.arange(tool[2] - 0.15, tool[2] - 0.04 + 1e-9, 0.01))
        k = int(np.argmax(cnt))
        near = win[(win[:, 2] >= edges[k] - 0.01) & (win[:, 2] < edges[k + 1] + 0.01), 2]
        table = float(np.median(near))
        log.info("table spots: heights (cm, points): %s", ", ".join(
            f"{(edges[i] + 0.005) * 100:.0f}:{c}" for i, c in enumerate(cnt) if c))
        words, free = [], None
        for dy, name in ((0.0, "here"), (sh, "left"), (-sh, "right")):
            dd = np.linalg.norm(win[:, :2] - (centre + [0.0, dy]), axis=1)
            h, ring = win[dd < TABLE_SPOT_R_M, 2], win[(dd > TABLE_RING_M[0]) & (dd < TABLE_RING_M[1]), 2]
            if len(h) < 30 or len(ring) < 30:
                words.append(f"{name} unseen ({len(h)}, {len(ring)} points)")
                continue
            # never under the view's commonest height: the ring dips off the table's edge (7.8 cm
            # against a 12.2 cm table read every spot taken, 2026-12-12)
            ref = max(float(np.percentile(ring, 20)), table)
            up = float(np.mean(h - ref > TABLE_UP_M))
            state = "taken" if up > TABLE_TAKEN_FRAC else "free"
            words.append(f"{name} {state} ({up:.0%} up, table {ref * 100:.1f} cm)")
            if state == "free" and free is None:
                free = dy   # what the camera sees is from where the robot is now
        log.info("table spots: table %.1f cm up; %s", table * 100, ", ".join(words))
        if free is None and all(w.split(" ")[1] == "unseen" for w in words):
            return by_memory("every spot unseen")
        return free

    def look_in_basket(self, q_pl, confirm=False):
        """Not handeye's (place_look): with the package lifted, the arm is out over the pick, clear
        of the basket: turn the head onto the place pose and read every marker there. The
        place_spots_cm indices with a marker within PLACE_TAKEN_R_M of them (at basket height), or
        None if the head couldn't get there. The head goes back where it was. The cargo record's
        spots count as taken as well, except with confirm (after a place: only what is seen)."""
        kin, mm, cfg = self.kin, self.hc.magnet_m, self.cfg
        tool = kin.tool_point(q_pl, mm)
        back = (self.head_goal["head_pan"], self.head_goal["head_tilt"])
        if not self.move_head(*self.aim_head_at(tool)):
            return None
        try:
            ents = self.entries((ANY_MARKER,), n=5, timeout=2.0, give_up_s=1.5)
            hp = self.head_now()
            T = self.hc.matrix(hp["head_pan"], hp["head_tilt"])
            pts = [(T @ np.append(e["centre"], 1.0))[:3] for e in ents if e.get("centre") is not None]
            # latest() is None while no colour/depth pair is close enough in time (a loaded Jetson):
            # one such moment was read as an empty basket (2026-12-16). Waited for instead.
            fr, until = None, self.clock.monotonic() + LOOK_FRAME_WAIT_S
            while self.cam is not None:
                fr = self.cam.latest()
                if fr is not None or self.abort.is_set() or self.clock.monotonic() > until:
                    break
                self.clock.sleep(0.05)
        finally:
            # Back where it was: the next box of a run is locked from there, straight away. Left on
            # the basket to save a second, the next box was "seen in 0/20 frames" from either
            # side and given up on (2026-11-29).
            self.move_head(*back)
        taken = set()
        for k, (dx, dy) in enumerate(cfg.place_spots_cm):
            c = tool + [dx / 100.0, dy / 100.0, 0.0]
            if any(np.linalg.norm(p[:2] - c[:2]) < PLACE_TAKEN_R_M and -0.08 < p[2] - c[2] < 0.25 for p in pts):
                taken.add(k)
        deep = self.basket_depth(fr, tool)
        self.st["spots_depth"] = deep
        for k, (frac, top) in enumerate(deep or ()):
            if (frac is not None and frac > PLACE_DEPTH_FRAC) or (top is not None and top > PLACE_DEPTH_TOP_M):
                taken.add(k)
        # The record has a say too, not only the eyes: seeing nothing is not seeing it empty. With
        # no frame and no marker, box 6 was put on top of box 10, which the record had in spot 1
        # (2026-12-16); the depth reads a lying box as "0% up" as well. The box in hand doesn't count.
        listed = {e["spot"] for e in _CARGO if e["spot"] is not None and e["id"] != self.marker_id}
        if listed - taken:
            log.info("place: spot(s) %s taken by the cargo record, not seen by the look",
                     ", ".join(str(k + 1) for k in sorted(listed - taken)))
        if not confirm:
            taken |= listed
        log.info("place: looked in the basket: %d marker sightings; depth %s; spot(s) %s taken", len(pts),
                 "none" if deep is None else ", ".join(
                     f"spot {k + 1} {'no points' if f is None else f'{f:.0%} up, top {t * 100:+.1f} cm'}"
                     for k, (f, t) in enumerate(deep)),
                 ", ".join(str(k + 1) for k in sorted(taken)) or "none")
        return taken

    def basket_survey(self, wait_frame_s=20.0):
        """The stack's startup look into the basket (arm_driver's "basket_check"): the head only,
        onto the place pose's spots, the arm left where it is. Every marker there names its box
        (a top marker by its id, a side marker by PACKAGE_LOCATORS), each put in the nearest spot
        within BASKET_R_M; depth reads a spot empty when under BASKET_EMPTY_FRAC of its points
        stand up. The cargo record follows (cargo_reconcile). -> (seen {spot: id}, empty spots,
        words for the log), or None without a place pose or a camera frame."""
        st, cfg, kin = self.st, self.cfg, self.kin
        q_pl = st.get("place_q")
        if q_pl is None:
            self.say("basket check: no place pose saved, so no idea where the basket is", 20.0)
            return None
        latest = (lambda: None) if self.cam is None else self.cam.latest
        t0 = self.clock.monotonic()
        while self.cam is not None and latest() is None and self.clock.monotonic() - t0 < wait_frame_s:
            self.clock.sleep(0.2)
        if self.cam is not None and latest() is None:
            self.say("basket check: no camera frame", 20.0)
            return None
        tool = kin.tool_point(q_pl, self.hc.magnet_m)
        if not self.move_head(*self.aim_head_at(tool)):
            return None
        self.clock.sleep(0.5)   # the frames from mid-turn carry the old head angle
        # A frame's head_deg is the head the pick last READ (pick_ros.RosCamera), and move_head
        # only writes: unread, every sighting and depth point was placed as if the head were
        # still at the nav pose, and a box in plain view read "spot 1 unread" (2026-12-07).
        hp = self.head_now()
        hd = (hp["head_pan"], hp["head_tilt"])
        ents = self.entries((ANY_MARKER,), n=8, timeout=3.0, give_up_s=2.0)
        fr = latest()
        if fr is not None:
            fr = dict(fr, head_deg=hd)
        spots = [np.array([dx / 100.0, dy / 100.0]) for dx, dy in (cfg.place_spots_cm or [(0.0, 0.0)])]
        votes = {}
        for e in ents:
            mid = int(e["id"])
            box = mid if mid in head_cam.PACKAGE_TARGETS_M else head_cam.PACKAGE_LOCATORS.get(mid)
            if box is None or e.get("centre") is None:
                continue   # the robot's own markers, or a marker of no package
            p = (self.hc.matrix(*hd) @ np.append(e["centre"], 1.0))[:3]
            log.info("basket: marker %d (box %d) at %s cm from the place pose's magnet", mid, box,
                     np.round((p - tool) * 100, 1).tolist())
            if p[2] > tool[2] + BASKET_UP_M:
                continue
            d = [float(np.linalg.norm(p[:2] - tool[:2] - c)) for c in spots]
            k = int(np.argmin(d))
            if d[k] < BASKET_R_M:
                votes.setdefault(k, {}).setdefault(box, 0)
                votes[k][box] += 1
        seen = {k: max(v, key=v.get) for k, v in votes.items()}
        deep = self.basket_depth(fr, tool)
        empty = {k for k, (frac, _) in enumerate(deep or ()) if frac is not None and frac < BASKET_EMPTY_FRAC}
        empty -= set(seen)
        added, removed = cargo_reconcile(seen, empty)
        words = ("basket: " + ("; ".join(
            f"spot {k + 1} " + (f"box {seen[k]}" if k in seen else "empty" if k in empty else
                                "unread" if deep is None or deep[k][0] is None else
                                f"something ({deep[k][0]:.0%} up, no marker read)")
            for k in range(len(spots))))
            + (f"; added {', '.join(map(str, added))}" if added else "")
            + (f"; forgot {', '.join(map(str, removed))}" if removed else "")
            + f"; carrying {', '.join(str(e['id']) for e in _CARGO) or 'nothing'}")
        log.info("%s (%d marker sightings)", words, len(ents))
        self.say(words, 1e9)
        return seen, empty, words

    def basket_depth(self, fr, tool):
        """look_in_basket's depth half: per place spot, (the share of depth points within
        PLACE_DEPTH_R_M of it that stand above the place pose's magnet less PLACE_DEPTH_BELOW_M,
        their top relative to that magnet height in m), or (None, None) with under 30 points.
        None without a depth frame."""
        if fr is None or fr.get("depth") is None or fr.get("head_deg") is None:
            return None
        d, K = np.asarray(fr["depth"], float), np.asarray(fr["K"], float)
        vs, us = np.mgrid[0:d.shape[0]:4, 0:d.shape[1]:4]
        z = d[vs, us]
        ok = (z > 0.1) & (z < 1.5)
        u, v, z = us[ok], vs[ok], z[ok]
        T = self.hc.matrix(*fr["head_deg"])
        P = (T[:3, :3] @ np.vstack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])).T + T[:3, 3]
        out = []
        for dx, dy in self.cfg.place_spots_cm:
            c = tool[:2] + [dx / 100.0, dy / 100.0]
            h = P[np.linalg.norm(P[:, :2] - c, axis=1) < PLACE_DEPTH_R_M, 2] - tool[2]
            h = h[h < PLACE_DEPTH_ABOVE_M]
            out.append((None, None) if len(h) < 30 else
                       (float(np.mean(h > -PLACE_DEPTH_BELOW_M)), float(np.percentile(h, 90))))
        return out

    def _contact_watch(self):
        """A move_path stop_when for a soft descent: True once the magnet lags its goal by
        PLACE_CONTACT_M more than it did at the start (what it carries sat on something).
        Checked every 5th tick: each is a bus read."""
        kin, mm = self.kin, self.hc.magnet_m
        lag = {"at": None, "n": 0}

        def landed(goal_deg):
            lag["n"] += 1
            if lag["n"] % 5:
                return False
            d = float(kin.tool_point(self.arm_q(), mm)[2] - kin.tool_point(np.radians(goal_deg), mm)[2])
            if lag["at"] is None:
                lag["at"] = d
            return d - lag["at"] > PLACE_CONTACT_M
        return landed

    # ---- the free-spot place (not handeye's) -------------------------------------------------
    def _spot_ik(self, p, seeds, roll):
        """The magnet face on p, pointing down at the pick's taught pitch (the package hangs as
        it was picked), roll fixed; None."""
        if getattr(self, "place_mode", None) == "side":
            # the box sticks out beyond the magnet by its height: the magnet goes half of it
            # nearer the arm, so the box's middle lands on p
            p = np.asarray(p, float)
            r = head_cam.arm_radial(p)
            h = head_cam.PACKAGE_HEIGHTS_M.get(int(self.place_box), 0.0)
            t = p - np.array([r[0], r[1], 0.0]) * h / 2.0
            return self._ik(self.kin, t, list(seeds) + list(self.side_seeds), self.lo, self.hi,
                            self.hc.magnet_m, roll, tilt_tol_deg=3.0, pitch_deg=self.cfg.side_pitch_deg,
                            axis=-np.array([r[0], r[1], 0.0]))
        return self._ik(self.kin, p, seeds, self.lo, self.hi, self.hc.magnet_m, roll, tilt_tol_deg=3.0,
                        pitch_deg=self.cfg.pitch_deg)

    def place_heights(self):
        """(hover, contact, floor) heights over a table plane for the box held now: its own
        height when the registry has one, else the tallest/shortest package bounds."""
        # the box Unload was asked for (place_box), not marker_id: an Unload of "any box" plans
        # the table before it knows which box it will take out
        if getattr(self, "place_mode", None) == "side":
            return SIDE_PLACE_HOVER_M, SIDE_PLACE_CONTACT_M, SIDE_PLACE_FLOOR_M
        box = getattr(self, "place_box", None)
        h = None if box is None else head_cam.PACKAGE_HEIGHTS_M.get(int(box))
        if h is None:
            cfg = self.cfg
            return cfg.place_max_pkg_m + SPOT_HOVER_M, cfg.place_max_pkg_m, cfg.place_min_pkg_m
        return h + KNOWN_HOVER_M, h, max(0.0, h - KNOWN_BELOW_M)

    def spot_path(self, spot, roll=None, seeds=None):
        """The way down onto a table spot: [(height over the plane, q)], from the hover (the
        tallest package's clearance) down 1 cm a step to the shortest package's height, or as far
        as solves. None unless it solves at least down to the tallest package's contact (the
        lowest any package needs it to go is then the shortest's; below what solves it lets go)."""
        roll = float(self.arm_q()[4]) if roll is None else float(roll)
        top, contact, floor = self.place_heights()
        out, seed = [], list(seeds or (self.seeds + [self.arm_q()]))
        for h in np.arange(top, floor - 1e-9, -0.01):
            r = self._spot_ik(np.asarray(spot, float) + [0.0, 0.0, h], seed, roll)
            if r is None:
                break
            out.append((float(h), r[0]))
            seed = [r[0]]
        if not out or out[-1][0] > contact + 1e-6:
            return None
        return out

    def place_band(self, z, bearing, roll):
        """(r_min, r_max) from the pan axis, along `bearing` (rad, arm frame), where a table at
        height z can be placed on (hover and the tallest package's contact solve): the cheap
        filter survey_surface runs on every free cell before spot_path on a few. None if none."""
        u = np.array([math.cos(bearing), math.sin(bearing)])
        top, contact, _ = self.place_heights()
        ok = []
        for r in np.arange(0.10, 0.42, 0.02):
            p = np.array([head_cam.PAN_AXIS_X_M + u[0] * r, u[1] * r, z])
            if all(self._spot_ik(p + [0, 0, h], self.seeds, roll) is not None for h in (top, contact)):
                ok.append(float(r))
        return (min(ok) - 0.01, max(ok) + 0.01) if ok else None

    def look_point(self):
        """Where survey_surface aims the head: surface_look_m, else under the table pose's
        magnet, else ahead of the arm."""
        if self.cfg.surface_look_m is not None:
            return np.asarray(self.cfg.surface_look_m, float)
        if self.st["table_q"] is not None:
            return self.kin.tool_point(self.st["table_q"], self.hc.magnet_m) - [0.0, 0.0, SPOT_LOOK_BELOW_M]
        return np.array([head_cam.PAN_AXIS_X_M + SPOT_LOOK_AHEAD_M[0], *SPOT_LOOK_AHEAD_M[1:]])

    def depth_frame(self, n=SPOT_FRAMES, timeout=3.0):
        """(median depth of n new frames, K, head (pan, tilt) read after them) or None. A pixel
        no frame measured stays 0."""
        if self.cam is None:
            return None
        fr = self.cam.latest()
        last, t0, ds, K = (None if fr is None else fr["stamp"]), self.clock.monotonic(), [], None
        while len(ds) < n and self.clock.monotonic() - t0 < timeout:
            fr = self.cam.latest()
            if fr is not None and fr["stamp"] != last:
                last, K = fr["stamp"], fr["K"]
                ds.append(np.asarray(fr["depth"], np.float32))
            self.clock.sleep(0.02)
        if not ds:
            return None
        d = np.stack(ds).astype(np.float32)
        d[d <= 0] = np.nan
        with np.errstate(all="ignore"):
            med = np.nanmedian(d, 0) if len(ds) > 1 else d[0]
        hp = self.head_now()
        return np.nan_to_num(med, nan=0.0), np.asarray(K, float), (hp["head_pan"], hp["head_tilt"])

    def sweep_points(self):
        """The look points survey_surface tries in turn with none given: SPOT_SWEEP_R_M out from
        the pan axis at each surface_sweep_deg bearing (the taught table pose's bearing added),
        at the table pose's look height, the front first. [] when surface_look_m is set or the
        sweep is off: the one look_point."""
        if self.cfg.surface_look_m is not None or not self.cfg.surface_sweep_deg:
            return []
        base = self.look_point()
        bears = [math.radians(float(b)) for b in self.cfg.surface_sweep_deg]
        if self.st["table_q"] is not None:
            tb = math.atan2(base[1], base[0] - head_cam.PAN_AXIS_X_M)
            if all(abs(tb - b) > math.radians(15) for b in bears):
                bears.append(tb)
        bears.sort(key=abs)
        return [np.array([head_cam.PAN_AXIS_X_M + SPOT_SWEEP_R_M * math.cos(b), SPOT_SWEEP_R_M * math.sin(b),
                          base[2]]) for b in bears]

    def close_in(self, look=None, cls="table"):
        """Look, then close in (asked for 2026-12-07): before the place, the head looks where the
        table should be (look, arm frame; default out to the arm's side), the segmenter's `cls`
        mask picks the table, and the base strafes along the line to the table's nearest point
        until that is CLOSE_EDGE_R_M from the arm's pan axis (the side place's band over the
        table), then looks once more. Nav2 parks by the costmap, which keeps the base ~0.45 m off
        a table, and the waypoint is only where the operator clicked: neither said whether the
        table was in reach. -> "closed" (moved), "ok" (already in reach), "unseen" (no table: the
        caller goes on as before), "aborted"."""
        if self.seg is None or self.base is None:
            return "unseen"
        if look is None:
            b = math.radians(CLOSE_LOOK_BEARING_DEG)
            look = np.array([head_cam.PAN_AXIS_X_M + CLOSE_LOOK_R_M * math.cos(b),
                             CLOSE_LOOK_R_M * math.sin(b), CLOSE_LOOK_Z_M])
        pinned = look is not None      # the caller knows where the table is: its height too
        look = np.asarray(look, float)
        moved = False
        for k in range(CLOSE_TRIES):
            if self.head_goal is None:
                self.head_goal = self.head_now()
            if not self.move_head(*self.aim_head_at(look)):
                return "aborted"
            fr = self.depth_frame()
            if fr is None:
                return "unseen"
            depth, K, head = fr
            T = self.hc.matrix(*head)
            m, why = self.seg.mask(cls)
            sf = None
            if m is None or np.asarray(m).shape != depth.shape or not np.any(m):
                log.info("close-in: no %s from the segmenter (%s)", cls, why if m is None else "empty mask")
            else:
                sf, why = surface_spot.find_surface(depth, K, T, near=look[:2], cfg=self.cfg.surface, mask=m)
                if sf is None or not sf.get("level", True):
                    log.info("close-in: the %s mask holds no level top (%s)", cls, why)
                    sf = None
            if sf is None and pinned:
                flat, why = surface_spot.find_surface(depth, K, T, near=look[:2], cfg=self.cfg.surface)
                if flat is not None and flat.get("level", True) and abs(float(flat["z"]) - float(look[2])) <= CLOSE_PIN_DZ_M:
                    log.info("close-in: the flattest top by the pin instead (%+.0f cm, the pin %+.0f cm)",
                             flat["z"] * 100, look[2] * 100)
                    sf = flat
                else:
                    log.info("close-in: no level top by the pin either (%s)", why if flat is None else
                             f"top {flat['z'] * 100:+.0f} cm, the pin {look[2] * 100:+.0f} cm")
            if sf is None:
                return "closed" if moved else "unseen"
            ii, jj = np.nonzero(sf["surface"])
            if not len(ii):
                return "closed" if moved else "unseen"
            xy = np.array([surface_spot.cell_xyz(sf, i, j)[:2] for i, j in zip(ii, jj)])
            d = xy - [head_cam.PAN_AXIS_X_M, 0.0]
            r = np.hypot(d[:, 0], d[:, 1])
            n = int(np.argmin(r))
            gap = float(r[n]) - CLOSE_EDGE_R_M
            log.info("close-in: the %s's nearest point is %.0f cm from the arm at %+.0f deg (top %+.0f cm)", cls,
                     r[n] * 100, math.degrees(math.atan2(d[n, 1], d[n, 0])), sf["z"] * 100)
            if abs(gap) <= CLOSE_TOL_M:
                return "closed" if moved else "ok"
            step = float(np.clip(gap, -CLOSE_MAX_M, CLOSE_MAX_M))
            u = d[n] / max(1e-9, float(r[n]))
            self.say(f"the {cls}'s edge is {r[n] * 100:.0f} cm from the arm: moving {step * 100:+.0f} cm toward it", 8.0)
            self.st["flag"] = "MOVING"
            self.publish()
            if not self.base.move_xy(float(u[0] * step), float(u[1] * step), CLOSE_MPS):
                self.st["flag"] = "ABORTED"
                return "aborted"
            moved = True
            cx = getattr(self, "_closed_xy", None)
            if cx is not None:
                cx[0] += float(u[0] * step); cx[1] += float(u[1] * step)
            look = look - [u[0] * step, u[1] * step, 0.0]   # the same table, from where the base is now
        return "closed"

    def survey_surface(self, look=None, want=None, cls=None):
        """Look at the table and choose where the package goes: st["spot"] (arm frame, on the
        plane) and st["surface"]. -> "ok", "none" (no table seen there: a caller may fall back to
        the table pose) or "refused" (a table, but level/free/reachable it isn't), the reason said.
        The arm must be out of the view (at rest). With no `look`, sweep_points one after another
        until one gives a spot. want: the point to come nearest (x, y); cls: a surface class
        (configs/dynamic_segment.yaml surface_classes) the segmenter is asked for, whose mask picks
        the plane; none found, the most-agreed plane near `look`, said so."""
        pts = self.sweep_points() if look is None else []
        if not pts:
            return self._survey_at(self.look_point() if look is None else np.asarray(look, float), want, cls)
        whys, got, reach = [], "none", False
        for i, p in enumerate(pts):
            bear = math.degrees(math.atan2(p[1], p[0] - head_cam.PAN_AXIS_X_M))
            r = self._survey_at(p, want, cls, fail=lambda text, secs=20.0, b=bear: whys.append((b, text)))
            if r == "ok":
                return r
            if self.abort.is_set():
                return "refused"
            log.info("surface: look %d/%d at %+.0f deg: %s (%s)", i + 1, len(pts), bear, r, whys[-1][1] if whys else "")
            if r == "refused":
                got = "refused"
                reach = reach or self.st["survey_reach"]
        # the refusals say more than "no table here" does; the same reason once
        seen, why = set(), []
        for b, text in whys:
            if text not in seen and (got == "none" or not text.startswith("no table found")):
                seen.add(text)
                why.append(f"{text} ({b:+.0f} deg)")
        self.say(f"looked {len(pts)} ways round the arm, no spot: " + "; ".join(why[:3]), 20.0)
        self.st["survey_reach"] = reach
        return got

    def _dump_look(self, depth, K, head, T, look):
        """One survey look to SPOT_DUMP_DIR (npz); never fails the survey."""
        if self.cam is None or getattr(self.cam, "dump", True) is False:
            return
        try:
            SPOT_DUMP_DIR.mkdir(parents=True, exist_ok=True)
            name = time.strftime("%Y%m%dT%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}.npz"
            fr = self.cam.latest() or {}
            color = fr.get("color")
            np.savez_compressed(SPOT_DUMP_DIR / name, depth=np.asarray(depth, np.float16), K=K,
                                color=np.asarray(color if color is not None else [], np.uint8),
                                head=np.asarray(head, float), T=T, look=np.asarray(look, float),
                                table_q=np.asarray(self.st["table_q"] if self.st["table_q"] is not None else [], float),
                                surface=json.dumps(self.cfg.surface or {}))
            for old in sorted(SPOT_DUMP_DIR.glob("*.npz"))[:-SPOT_DUMP_KEEP]:
                old.unlink()
        except Exception as e:   # a full disk or a read-only checkout: the place goes on
            log.warning("surface: look not saved (%s)", e)

    def _survey_at(self, look, want=None, cls=None, fail=None):
        """survey_surface's one look, at `look`. fail(text): where a failure's reason goes (say)."""
        fail = fail or self.say
        st = self.st
        st["spot"] = st["surface"] = None
        st["survey_reach"] = False
        st["flag"] = "SEARCHING"
        if self.head_goal is None:
            self.head_goal = self.head_now()
        if not self.move_head(*self.aim_head_at(look)):
            return "refused"
        fr = self.depth_frame()
        st["flag"] = "HELD" if st["arm_held"] else "FREE"
        if fr is None:
            fail("no depth frame from the head camera to look for the table with", 20.0)
            return "none"
        depth, K, head = fr
        T = self.hc.matrix(*head)
        self._dump_look(depth, K, head, T, look)
        m = None
        if cls is not None:
            m, mwhy = (None, "no segmenter") if self.seg is None else self.seg.mask(cls)
            if m is not None and np.asarray(m).shape != depth.shape:
                m, mwhy = None, f"its mask is {np.asarray(m).shape}, the depth {depth.shape}"
            if m is not None and not np.any(m):
                m, mwhy = None, f"no {cls} in view"
        s, why = surface_spot.find_surface(depth, K, T, near=look[:2], cfg=self.cfg.surface, mask=m)
        if m is not None and s is None:
            log.info("surface: no plane in the %s mask (%s): trying the depth alone", cls, why)
            mwhy, m = why, None
            s, why = surface_spot.find_surface(depth, K, T, near=look[:2], cfg=self.cfg.surface)
        if cls is not None and m is None and s is not None:
            self.say(f"the segmenter found no {cls} ({mwhy}): using the flattest surface near the spot instead",
                     8.0)
        if s is None:
            fail(f"no table found where it was looked for: {why}", 20.0)
            return "none"
        if not s.get("level", True):
            fail(f"not placing there: {why}", 20.0)
            return "refused"
        st["surface"] = s
        roll = float(self.arm_q()[4])
        free = s["free"]
        ii, jj = np.nonzero(free)
        if len(ii):
            c = np.mean([surface_spot.cell_xyz(s, i, j) for i, j in zip(ii, jj)], 0)
            brg = math.atan2(c[1], c[0] - head_cam.PAN_AXIS_X_M)
            self.place_mode = None
            band = self.place_band(s["z"], brg, roll)
            # Too high to set the box down face-down (the magnet down tops out ~16 cm up in the
            # arm's frame; table B is +15 cm) and the box's height known: the side place
            if band is None and getattr(self, "place_box", None) in head_cam.PACKAGE_HEIGHTS_M:
                self.place_mode = "side"
                band = self.place_band(s["z"], brg, roll)
                if band is not None:
                    self.say("the table is high: turning the box over to set it down on its side", 8.0)
                else:
                    self.place_mode = None
        else:
            band = None

        def in_band(p):
            r = float(np.hypot(p[0] - head_cam.PAN_AXIS_X_M, p[1]))
            return band is not None and band[0] <= r <= band[1]
        # a spot the magnet reaches all the way down to the shortest package first; only then one
        # where it stops higher (a short box would drop the difference)
        def deep(p):
            path = self.spot_path(p, roll)
            return path is not None and path[-1][0] <= self.place_heights()[2] + 1e-6
        spot, why = surface_spot.choose_spot(s, deep, want=want, in_band=in_band if len(ii) else None)
        if spot is None and len(ii):
            spot, why = surface_spot.choose_spot(s, lambda p: self.spot_path(p, roll) is not None, want=want,
                                                 in_band=in_band)
            if spot is not None:
                # said, not just logged: with the 38.1 mm magnet (2026-11-29) a table 14 cm under the
                # arm's base is reached down to 7 cm, not 3, so a short box falls the difference
                low = self.spot_path(spot, roll)[-1][0]
                self.say(f"the arm reaches down only to {low * 100:.0f} cm over this table: a package shorter "
                         f"than that drops the difference", 8.0)
        if spot is None:
            # out of reach (not cluttered, not sloped): Unload may still use the taught table pose
            st["survey_reach"] = len(ii) > 0
            if band is None and len(ii):
                lo = self.place_band(s["z"] + 0.10, 0.0, roll)
                why = (f"the table is {s['z'] * 100:+.0f} cm in the arm's frame, "
                       + ("too low for the arm to set a package on" if lo is not None else "out of the arm's reach"))
            fail(f"not placing: {why}", 20.0)
            return "refused"
        st["spot"] = spot
        log.info("surface: plane %.1f cm (tilt %.1f deg, %d points), %d free cells; spot %s cm, %.0f cm from the "
                 "pan axis", s["z"] * 100, s["tilt_deg"], s["n_points"], int(free.sum()), np.round(spot * 100, 1),
                 np.hypot(spot[0] - head_cam.PAN_AXIS_X_M, spot[1]) * 100)
        self.say(f"table found {s['z'] * 100:+.0f} cm; free spot at {np.round(spot[:2] * 100, 0)} cm", 8.0)
        return "ok"

    def place_roll(self, spot, roll0):
        """The wrist roll that turns the held marker's up to place_marker_up over `spot`, or
        roll0 (None set, nothing known of the marker, or no solve). Magnet down, the roll turns
        the package about the vertical: two IK solves find the sign, the limits clip it."""
        want = self.cfg.place_marker_up
        up_f = self.st.get("held_up_f")
        if want is None or up_f is None:
            return roll0
        if want in ("away", "toward"):
            r = head_cam.arm_radial(spot)
            goal = math.atan2(r[1], r[0]) + (0.0 if want == "away" else math.pi)
        else:
            goal = math.radians(float(want))
        p = np.asarray(spot, float) + [0.0, 0.0, self.place_heights()[0]]

        def heading(roll):
            r = self._spot_ik(p, self.seeds + [self.arm_q()], roll)
            if r is None:
                return None
            d = self.kin.flange(r[0])[:3, :3] @ up_f
            return math.atan2(d[1], d[0])
        wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi  # noqa: E731
        h0, h1 = heading(roll0), heading(roll0 + 0.1)
        if h0 is None or h1 is None:
            return roll0
        sgn = 1.0 if wrap(h1 - h0) > 0 else -1.0
        roll = roll0 + sgn * wrap(goal - h0)
        for _ in range(2):   # the IK's other joints shift a little with the roll: once more
            roll = float(np.clip(roll, self.lo[4], self.hi[4]))
            h = heading(roll)
            if h is None:
                return roll0
            roll += sgn * wrap(goal - h)
        roll = float(np.clip(roll, self.lo[4], self.hi[4]))
        h = heading(roll)
        if h is None:
            return roll0
        off = math.degrees(wrap(goal - h))
        if abs(off) > 5.0:
            log.info("place: the wrist roll's limit leaves the marker %+.0f deg off %s", off, want)
        return roll

    def do_place_spot(self, spot):
        """do_place onto a table spot (survey_surface's), the base where it is: via rest to the
        hover over it, down with the press joints soft until what it carries sits on something
        (or the shortest package's height), magnet off, rest. True if released there."""
        st, cfg, kin, mm = self.st, self.cfg, self.kin, self.hc.magnet_m
        if st["lift_tilt_rad"]:
            q_u = self.arm_q()
            q_u[3] = float(np.clip(q_u[3] - st["lift_tilt_rad"], self.lo[3], self.hi[3]))
            if not self.move_to(q_u, "MOVING", dps=20.0):
                return False
            st["lift_tilt_rad"] = 0.0
        side = getattr(self, "place_mode", None) == "side"
        carry_dps = SIDE_CARRY_DPS if st["face"] == "side" or side else PICK_DPS
        if self.long_ee() and not side:
            # as do_place's carry: the wrist tilted up and turned to the spot's roll there, not via
            # rest, where the turn swung the box into the body (2026-12-12)
            if not self.turn_up_high(self.place_roll(spot, float(self.arm_q()[4])), carry_dps):
                return False
        elif st["rest_q"] is not None and not self.move_to_rest(carry_dps):
            return False
        roll = float(self.arm_q()[4]) if side else self.place_roll(spot, float(self.arm_q()[4]))
        path = self.spot_path(spot, roll) or self.spot_path(spot)
        if path is None:
            self.say("the free spot doesn't solve from above any more: Release by hand", 1e9)
            return False
        if side:
            # turned over high, then down to the hover: the box swings round in the air, not
            # into the table's edge (the guided one turned it over at the top of its lift)
            up = self._spot_ik(np.asarray(spot, float) + [0.0, 0.0, path[0][0] + SIDE_TURN_UP_M],
                               [path[0][1]], roll)
            self.say("turning the box over to set it down on its side", 8.0)
            if up is not None and not self.move_to(up[0], "MOVING", dps=carry_dps):
                return False
        if not self.move_to(path[0][1], "MOVING", dps=carry_dps):
            return False
        self.torque_limit(cfg.press_torque)
        try:
            if not self.move_path(path[1:], "DESCENDING", PLACE_FEEL_MPS, stop_when=self._contact_watch()):
                return False
        finally:
            self.freeze()
            self.torque_limit(FULL_TORQUE)
        h = float(kin.tool_point(self.arm_q(), mm)[2] - spot[2])
        felt = h > path[-1][0] + PLACE_CONTACT_M
        log.info("place: releasing %.1f cm over the table at %s cm (%s)", h * 100, np.round(spot[:2] * 100, 1),
                 "sat on it" if felt else "no contact felt by the lowest height: let go there")
        if self.magnet_set(False) is not False:
            self.say("placed, but the magnet did not confirm OFF: check it", 1e9)
            st["flag"] = "ABORTED"
            return False
        self.clock.sleep(0.3)
        st["state"], st["flag"] = "lock", "HELD"
        self.say("placed on the table: back to rest", 8.0)
        self.go_rest()
        return True

    def _above_path(self, spot, q_seed, h_rel, q_pl, axis, lo_f, hi_f):
        """do_place's way down onto a spot: (height, q) from the first of PLACE_ABOVE_CANDS_M that
        solves down to h_rel over `spot` with the place pose's tilt, highest first; None."""
        kin, mm = self.kin, self.hc.magnet_m
        for h in PLACE_ABOVE_CANDS_M:
            # the first height from the usual seeds too, not only the pose over the place pose: spot
            # 2 is 21 cm from there, and seeded from it alone never solved though it is in reach
            # (arm_end_v9; box 10 was stacked on box 6 in spot 1 instead, 2026-12-12)
            pts, seed = [], [q_seed] + list(self.seeds)
            for hh in np.arange(h_rel, h + 1e-9, 0.01):
                r = self._ik(kin, spot + [0, 0, hh], seed, lo_f, hi_f, mm, float(q_pl[4]), tilt_tol_deg=3.0, axis=axis)
                if r is None:
                    break
                pts.append((float(hh), r[0]))
                seed = [r[0]]
            else:
                if len(pts) >= 2:
                    return pts[::-1]
        return None

    def lock_with_step_aside(self):
        """handeye cmd_pick.lock_with_step_aside: lock; if not seen, swing shoulder_pan
        LOCK_ASIDE_DEG one way, then the other, and look again from each. handeye drops keys that
        came in while looking (a queued second PICK press); an abort Event isn't a key queue, so
        here an abort pressed while looking stays set and stops the next move."""
        st = self.st
        st["flag"] = "LOOKING"
        self.publish()
        if self.do_lock():
            return True
        if st.get("lock_why") == "face":
            # seen and steady, but the face is slanted or turned away: moving the arm doesn't
            # change that (handeye steps aside anyway, saying the marker is hidden)
            st["flag"] = "HELD"
            return False
        q0 = self.arm_q()
        for d in (LOCK_ASIDE_DEG, -LOCK_ASIDE_DEG):
            q = q0.copy()
            q[0] = float(np.clip(q0[0] + math.radians(d), self.lo[0], self.hi[0]))
            if abs(q[0] - q0[0]) < math.radians(10):
                continue  # against the joint limit: no room to step this way
            self.say(f"marker hidden from here: stepping aside {d:+.0f} deg to look again", 1e9)
            if not self.move_to(q, "MOVING"):
                return False
            st["flag"] = "LOOKING"
            self.publish()
            if self.do_lock():
                return True
        st["flag"] = "HELD"
        if st.get("lock_why", "unseen") == "unseen":
            self.say(f"marker {self.marker_id} not seen from rest or from either side: is it in view, and not "
                     "covered by the arm?", 20.0)
        elif st["lock_why"] != "face":
            self.say(f"marker {self.marker_id} seen, but its position wouldn't hold still ({st['lock_why']}): "
                     "glare, or too far/steep for the camera. Move the camera closer to it, or try again", 20.0)
        return False

    def move_head(self, pan, tilt):
        """handeye cmd_pick.move_head: ramp the head at SEARCH_DPS, clipped; abort stops it (the
        arm isn't touched). True if it got there."""
        lim, hg = self.head_lim, self.head_goal
        goal = {"head_pan": min(lim["head_pan"][1], max(lim["head_pan"][0], pan)),
                "head_tilt": min(lim["head_tilt"][1], max(lim["head_tilt"][0], tilt))}
        start = dict(hg)
        dur = max(0.2, max(abs(goal[m] - start[m]) for m in goal) / SEARCH_DPS)
        t0 = self.clock.monotonic()
        while True:
            s_ = min(1.0, (self.clock.monotonic() - t0) / dur)
            for m in goal:
                hg[m] = start[m] + (goal[m] - start[m]) * s_
            self.io.write(dict(hg))
            if self.abort.is_set():
                self.st["flag"] = "ABORTED"
                self.say("ABORTED: search stopped", 1e9)
                return False
            self.mag.rearm_if_due()
            self.publish()
            if s_ >= 1.0:
                self.clock.sleep(SEARCH_SETTLE_S)
                return True
            self.clock.sleep(0.02)

    def aim_head_at(self, p_base):
        """handeye cmd_pick.aim_head_at: head angles putting p_base on the optical axis, by the
        calibrated model, coarse then fine grid inside the head limits."""
        hc, hg = self.hc, self.head_goal

        def miss(pan, tilt):
            T = hc.matrix(pan, tilt)
            d = p_base - T[:3, 3]
            return 1.0 - float(T[:3, 2] @ d) / float(np.linalg.norm(d))
        (plo, phi), (tlo, thi) = self.head_lim["head_pan"], self.head_lim["head_tilt"]
        best = (miss(hg["head_pan"], hg["head_tilt"]), hg["head_pan"], hg["head_tilt"])
        for step, span in ((2.0, 60.0), (0.25, 3.0)):
            c_p, c_t = best[1], best[2]
            for pan in np.arange(max(plo, c_p - span), min(phi, c_p + span) + 1e-9, step):
                for tilt in np.arange(max(tlo, c_t - span), min(thi, c_t + span) + 1e-9, step):
                    e = miss(pan, tilt)
                    if e < best[0]:
                        best = (e, float(pan), float(tilt))
        return best[1], best[2]

    def find_marker(self, search=True):
        """handeye cmd_pick.find_marker: look; if unseen, sweep the head; then centre the marker.
        search=False: no sweep (the head is already on where the package has to be), True with the
        head left there so the lock's step-aside can look past the arm."""
        st, lim, hg = self.st, self.head_lim, self.head_goal
        p0, t0_ = hg["head_pan"], hg["head_tilt"]
        st["approach"] = None
        self.find_seen = True
        want = self.find_ids or (self.marker_id,)
        locs = tuple(i for i, b in head_cam.PACKAGE_LOCATORS.items() if b in want)
        anym = (ANY_MARKER,) if self.cfg.approach_any_marker and not self.unloading else ()
        look = (want + locs + anym) if (locs or anym or len(want) > 1) else self.marker_id

        def near_hint(e):   # a marker that's no package's, in reach: the robot's own (ANY_MIN_R_M)
            if int(e.get("id", self.marker_id)) in want + locs or e.get("centre") is None:
                return False
            hd = e.get("head_deg") or (self.head_now()["head_pan"], self.head_now()["head_tilt"])
            p = (self.hc.matrix(*hd) @ np.append(e["centre"], 1.0))[:3]
            return float(np.hypot(p[0] - head_cam.PAN_AXIS_X_M, p[1])) < ANY_MIN_R_M

        def glance(**kw):
            return [e for e in self.entries(look, **kw)
                    if not (anym and near_hint(e)) and not (not self.unloading and self.in_basket(e))]
        seen = glance(n=3, timeout=1.5, give_up_s=1.0)
        if not seen and not search:
            st["flag"] = "HELD"
            return True
        if not seen:
            st["flag"] = "SEARCHING"
            self.say(f"{self._what()} not in view: searching with the head", 1e9)
            tried = {(round(p0), round(t0_))}
            grid = sorted(((dp, dt) for dt in FIND_TILT_STEPS for dp in FIND_PAN_STEPS),
                          key=lambda d: math.hypot(d[0] / FIND_FOV_DEG[0], d[1] / FIND_FOV_DEG[1]))
            looks = [_LAST_SEEN_HEAD[i] for i in (self.find_ids or (self.marker_id,)) if i in _LAST_SEEN_HEAD] + \
                [(p0 + dp, t0_ + dt) for dp, dt in grid]
            for pan, tilt in looks:
                pan = min(lim["head_pan"][1], max(lim["head_pan"][0], pan))
                tilt = min(lim["head_tilt"][1], max(lim["head_tilt"][0], tilt))
                key = (round(pan), round(tilt))
                if any(abs(key[0] - k[0]) < 5 and abs(key[1] - k[1]) < 5 for k in tried):
                    continue
                tried.add(key)
                if not self.move_head(pan, tilt):
                    return False
                seen = glance(n=3, timeout=1.2, give_up_s=0.8)
                if seen:
                    break
            if not seen:
                self.say(f"{self._what()} not found by the head search: trying with the arm stepped aside", 1e9)
                self.find_seen = False
                ok = self.move_head(p0, t0_)
                st["flag"] = "HELD" if ok else "ABORTED"
                return ok
        hp = self.head_now()
        T = self.hc.matrix(hp["head_pan"], hp["head_tilt"])
        # a package's own markers that this search isn't for (a box already in the body) are
        # ignored; any other marker is only a hint (approach_any_marker)
        known = set(head_cam.PACKAGE_TARGETS_M) | set(head_cam.PACKAGE_LOCATORS)
        seen = [e for e in seen if int(e.get("id", self.marker_id)) in want + locs
                or int(e.get("id", self.marker_id)) not in known]
        tops = [e for e in seen if int(e.get("id", self.marker_id)) in want]
        if not tops:
            return self.locate(seen, T)
        seen = tops
        if self.find_ids:
            # a few more frames before deciding what's in view: a 2 cm marker 1.5 m off is ~11 px
            # and three frames that all held the other box missed it (2026-11-28)
            more = self.entries(look, n=FIND_SURVEY_FRAMES, timeout=2.0, give_up_s=1.0)
            for e in more:   # a box seen only by its front marker waits its turn too
                b = head_cam.PACKAGE_LOCATORS.get(int(e.get("id", -1)))
                if b is not None and self.st["boxes"].get(b) is None:
                    self.st["boxes"][b] = "next"
                    _LAST_SEEN_HEAD[b] = (hg["head_pan"], hg["head_tilt"])
            seen = self.choose(seen + [e for e in more if int(e.get("id", -1)) in want], T)
        p_base = (T @ np.append(np.median([m["target_pt"] for m in seen], 0), 1.0))[:3]
        pan, tilt = self.aim_head_at(p_base)
        if max(abs(pan - hg["head_pan"]), abs(tilt - hg["head_tilt"])) > 2.0:
            st["flag"] = "SEARCHING"
            if not self.move_head(pan, tilt):
                return False
        st["flag"] = "HELD"
        _LAST_SEEN_HEAD[self.marker_id] = (hg["head_pan"], hg["head_tilt"])
        if not self.find_ids and st["boxes"].get(self.marker_id) != "picking":
            self.box(self.marker_id, "picking")
        size = float(np.median([m.get("size_px", 99.0) for m in seen]))
        if size < FAR_MARKER_PX and self.cfg.align_base and not self.unloading:
            nrm = [m["normal"] for m in seen if m.get("normal") is not None]
            n_base = T[:3, :3] @ np.median(nrm, 0) if nrm else None
            # the face it is on, so a side face is lined up as one (a standing box 16 px off was
            # driven at as a top face and refused as out of reach, 2026-11-29)
            st["approach"] = (self.marker_id, p_base, None if n_base is None else n_base / np.linalg.norm(n_base))
            self.say(f"marker {self.marker_id} is only {size:.0f} px from here, too small to lock: driving up to it",
                     1e9)
            return True
        self.say(f"marker {self.marker_id} in view, head {hg['head_pan']:+.0f}/{hg['head_tilt']:+.0f}", 8.0)
        return True

    def in_basket(self, e):
        """A package marker's sighting that sits in the robot's own basket: under the place pose's
        magnet + BASKET_UP_M, and within BASKET_R_M of the line through the place spots (the
        whole basket between and round them, not a circle per spot). A marker of a box the cargo
        lists counts out to BASKET_CARGO_R_M: with the spots moved out to the basket's ends, box
        10's side marker in the left half fell outside the old 12 cm circle and the pick drove up
        to its own basket (2026-12-07). False without a place pose."""
        q_pl = self.st.get("place_q")
        if not self.cfg.skip_basket or q_pl is None or e.get("centre") is None:
            return False
        hd = e.get("head_deg") or (self.head_now()["head_pan"], self.head_now()["head_tilt"])
        p = (self.hc.matrix(*hd) @ np.append(e["centre"], 1.0))[:3]
        tool = self.kin.tool_point(q_pl, self.hc.magnet_m)
        if p[2] > tool[2] + BASKET_UP_M:
            return False
        mid = int(e["id"]) if e.get("id") is not None else None
        box = mid if mid in head_cam.PACKAGE_TARGETS_M else head_cam.PACKAGE_LOCATORS.get(mid)
        r = BASKET_CARGO_R_M if box is not None and any(c["id"] == box for c in _CARGO) else BASKET_R_M
        spots = [np.array([tool[0] + dx / 100.0, tool[1] + dy / 100.0])
                 for dx, dy in (self.cfg.place_spots_cm or [(0.0, 0.0)])]
        return _dist_to_polyline(p[:2], spots) < r

    def locate(self, seen, T):
        """find_marker saw only front markers: st["approach"] = (box, where its top is, arm
        frame) for the nearest box, marker_id that box, the head on it. True."""
        st = self.st
        by = {}
        for e in seen:
            # a side marker in the robot's own basket is a box it already carries, as for the
            # top markers do_lock reads: never "driven up to" (2026-12-07)
            if e.get("centre") is not None and int(e["id"]) in head_cam.PACKAGE_LOCATORS \
                    and (self.unloading or not self.in_basket(e)):
                by.setdefault(head_cam.PACKAGE_LOCATORS[int(e["id"])], []).append(e)
        if not by:
            return self.locate_any(seen, T)
        where = {b: (T @ np.append(np.median([m["centre"] for m in es], 0), 1.0))[:3] + [0.0, 0.0, LOCATOR_TOP_UP_M]
                 for b, es in by.items()}
        box = min(where, key=lambda b: float(np.hypot(where[b][0] - head_cam.PAN_AXIS_X_M, where[b][1])))
        # A locator facing UP means the box lies on its side, its top marker on a side face
        # (box 10 on the seh3040 table, 2026-12-07: lined up for a top 24 cm out at -75 deg, it
        # then found marker 10 upright at the head's limit, turned 74 deg and lost it). Line up
        # for a side face in front of the arm instead, assuming the marked side faces the robot;
        # the look after the move finds which way it really faces.
        nrm = [m["normal"] for m in by[box] if m.get("normal") is not None]
        n_up = T[:3, :3] @ np.median(nrm, 0) if nrm else None
        if n_up is not None and face_elev(n_up) >= 90.0 - FACE_TOP_DEG:
            c = where[box] - [0.0, 0.0, LOCATOR_TOP_UP_M + LYING_SIDE_DOWN_M]
            back = np.array([head_cam.PAN_AXIS_X_M - c[0], -c[1], 0.0])
            n = back / max(1e-6, float(np.linalg.norm(back)))
            self.marker_id, self.find_ids = box, None
            st["approach"] = (box, c, n)
            st["flag"] = "HELD"
            self.box(box, "picking")
            self.say(f"box {box} lies on its side (its side marker faces up), {np.hypot(*c[:2]) * 100:.0f} cm off: "
                     "lining up in front of the arm to find its top marker on a side", 1e9)
            return True
        self.marker_id, self.find_ids = box, None
        for b in where:
            if b != box and st["boxes"].get(b) is None:
                st["boxes"][b] = "next"
                _LAST_SEEN_HEAD[b] = self.aim_head_at(where[b])
        st["approach"] = (box, where[box])
        st["flag"] = "HELD"
        self.box(box, "picking")
        self.say(f"box {box} seen by its side marker, {np.hypot(*where[box][:2]) * 100:.0f} cm off: its top marker "
                 "doesn't read from here, so driving up to it", 1e9)
        return True

    def locate_any(self, seen, T):
        """locate() for markers that aren't a package's (approach_any_marker): st["approach"] =
        (None, the nearest one's centre), every package still to take wanted after the drive."""
        st = self.st
        by = {}
        for e in seen:
            if e.get("centre") is not None:
                by.setdefault(int(e["id"]), []).append(e)
        if not by:
            return True
        where = {i: (T @ np.append(np.median([m["centre"] for m in es], 0), 1.0))[:3] for i, es in by.items()}
        i = min(where, key=lambda k: float(np.hypot(where[k][0] - head_cam.PAN_AXIS_X_M, where[k][1])))
        st["approach"] = (None, where[i])
        st["flag"] = "HELD"
        self.say(f"marker {i} (not a package's) in view, {np.hypot(*where[i][:2]) * 100:.0f} cm off: driving up to "
                 "look for a package there", 1e9)
        return True

    def approach(self):
        """After find_marker: while it saw a box only by its front marker, line the base up as
        for that box's top face and look again (at most LOCATOR_APPROACHES times). False with the
        reason said if the top marker still doesn't read, or the base can't line up."""
        st = self.st
        if self.unloading:   # the box is in the body: the lock's step-aside, never the wheels
            st["approach"] = None
            return True
        for _ in range(LOCATOR_APPROACHES):
            if not st.get("approach"):
                return True
            box, p = st["approach"][:2]
            n = st["approach"][2] if len(st["approach"]) > 2 else None
            what = f"box {box}" if box is not None else "that marker"
            if not self.cfg.align_base:
                self.say(f"{what} is seen only by a side marker, and the base doesn't line up "
                         "(align_base): drive closer by hand", 20.0)
                return False
            if box is None:   # an unknown marker: whichever package turns up there
                left = tuple(i for i in getattr(self, "_run_ids", tuple(head_cam.PACKAGE_TARGETS_M))
                             if st["boxes"].get(i) not in ("placed", "picked"))
                self.find_ids, self.marker_id = (left if len(left) > 1 else None), left[0]
            side = n is not None and abs(face_elev(n)) <= FACE_SIDE_DEG
            move = self.align_move(p, n) if side else self.align_move_top(p, guess=True)
            if move is None:
                if st["flag"] != "ABORTED":
                    self.say(f"{what}: no package top marker reads from here, a side marker only: check it isn't "
                             "covered or glared, or drive closer", 20.0)
                return False
            if not self.drive_xy(*move) or not self.find_marker():
                return False
        if st.get("approach"):
            box = st["approach"][0]
            self.say(f"{f'box {box}' if box is not None else 'that marker'}: drove up twice and still read no "
                     "package top marker: check it isn't covered or glared", 20.0)
            return False
        return True

    def _what(self):
        ids = self.find_ids or (self.marker_id,)
        return "marker " + " or ".join(str(i) for i in ids)

    def choose(self, seen, T):
        """find_marker with several ids: st["visible"] = {id: target (arm frame)} of every one in
        these entries, and marker_id the one to take: the nearest the pan axis for a pick, the
        highest (the top of a stack) for an unload. Returns that marker's entries."""
        by = {}
        for e in seen:
            by.setdefault(int(e.get("id", self.marker_id)), []).append(e)
        vis = {i: (T @ np.append(np.median([m["target_pt"] for m in es], 0), 1.0))[:3] for i, es in by.items()}
        self.st["visible"] = vis
        if self.unloading:
            self.marker_id = max(vis, key=lambda i: vis[i][2])
        else:
            self.marker_id = min(vis, key=lambda i: float(np.hypot(vis[i][0] - head_cam.PAN_AXIS_X_M, vis[i][1])))
        for i, p in vis.items():   # where to look for the others later (the next pick of a sequence)
            if i != self.marker_id:
                _LAST_SEEN_HEAD[i] = self.aim_head_at(p)
                if self.st["boxes"].get(i) in (None, "seen"):
                    self.st["boxes"][i] = "next" if not self.unloading else "seen"
        self.box(self.marker_id, "picking")
        if len(vis) > 1:
            log.info("seen: %s; taking marker %d first", ", ".join(f"marker {i} at {np.round(p * 100, 1)} cm"
                                                                     for i, p in vis.items()), self.marker_id)
        return by[self.marker_id]

    # ---- the public entry points ------------------------------------------------------------
    def start(self, head=None, ramp_s=2.0):
        """cmd_pick's start-up (1494-1498): the head held and ramped to `head` (default cfg.head;
        handeye hold_head_at, no snap of the mast camera), then the press joints back to full
        torque (a crashed press can leave the RAM limit low). cfg.head_ramp_dps: ramp_s by
        distance instead."""
        pan, tilt = self.cfg.head if head is None else head
        lim = self.head_lim
        goal = {"head_pan": min(lim["head_pan"][1], max(lim["head_pan"][0], pan)),
                "head_tilt": min(lim["head_tilt"][1], max(lim["head_tilt"][0], tilt))}
        self.io.hold(HEAD)
        start = self.head_now()
        settle = 0.5
        if self.cfg.head_ramp_dps:
            # by distance at the head search's own speed, and its settle (head_ramp_dps)
            ramp_s = max(0.2, max(abs(goal[m] - start[m]) for m in goal) / self.cfg.head_ramp_dps)
            settle = SEARCH_SETTLE_S
        n = max(1, int(ramp_s / 0.05))
        for k in range(1, n + 1):
            self.io.write({m: start[m] + (goal[m] - start[m]) * k / n for m in goal})
            self.clock.sleep(0.05)
        self.clock.sleep(settle)
        self.head_goal = self.head_now()
        for j in PRESS_JOINTS:
            self.io.set_torque_limit(j, FULL_TORQUE)

    def auto_pick(self, marker_id=None, place=True):
        """handeye cmd_pick.auto_pick: hold, rest, find the marker, lock (stepping aside), plan,
        raise clear if not from rest, GO, descend and pick, place if a place pose is set. The
        first refusal or abort stops the chain where it is, the reason in a report.
        -> "placed" | "picked" (holding it, no place pose or the place refused) | "failed" | "aborted".
        `abort` is cleared on entry: a stop pressed before this pick doesn't cancel it.
        place=False stops once it holds the package: the operator drives it to a new place spot
        by hand and saves that as the place pose (the operator view's Pick & hold)."""
        st = self.st
        ids = tuple(head_cam.PACKAGE_TARGETS_M) if marker_id is None else (int(marker_id),)
        self.marker_id, self.find_ids, self._run_ids = ids[0], (ids if len(ids) > 1 else None), ids
        self.place_after = place
        self.abort.clear()
        if not self.mag.magnet:
            self.say("no magnet board: plug in the ESP32 and restart", 20.0)
            return "failed"
        # handeye only takes PICK in its "lock" state; there, driving the arm by hand also put it
        # back to "lock". Nothing here tracks that driving, so: refused only while holding.
        if st["state"] == "holding":
            self.say("holding a package (magnet ON): place or release it before the next PICK", 20.0)
            return "failed"
        st["state"], st["plan"] = "lock", None
        # the head may have been moved by something else since the last pick: start from where it is
        self.head_goal = self.head_now()
        st["visible"], st["boxes"] = {}, {}
        result = self._chain()
        self.box(self.marker_id, result if result in ("placed", "picked") else "failed")
        # Not handeye's: every other package seen alongside the first goes the same way, one
        # after another, stacked at the place pose (place_hover lands each on the last). Only
        # the ones not yet taken are looked for, so the box just put in the body isn't found
        # again; one not seen at the start is looked for where it was last seen, no sweep.
        done = [self.marker_id]
        while place and result == "placed" and len(ids) > 1 and not self.abort.is_set():
            left = tuple(i for i in ids if i not in done)
            queued = tuple(i for i in left if st["boxes"].get(i) == "next")
            if not queued:
                queued = self.quick_look(left)
            if not queued:
                # a full head sweep for the rest: one in view at the start meant no sweep then, and
                # the other box, never seen, ended the run after one (twice, 2026-12-12)
                st["state"], st["plan"], st["visible"] = "lock", None, {}
                self.find_ids, self.marker_id = (left if len(left) > 1 else None), left[0]
                self.head_goal = self.head_now()
                # True with nothing seen is find_marker leaving it to the lock's step-aside: here it
                # sent the pick after a box that wasn't there and a good place ended "failed"
                if not self.find_marker(search=True) or not self.find_seen or self.abort.is_set():
                    log.info("pick: placed %s; no other box found in a sweep", ", ".join(map(str, done)))
                    # the box placed last, not the one swept for: the result names it
                    self.find_ids, self.marker_id = None, done[-1]
                    break
                queued = (self.marker_id,)
            self.say(f"placed marker {done[-1]}; next: marker {', '.join(map(str, queued))}", 8.0)
            self.find_ids, self.marker_id = (queued if len(queued) > 1 else None), queued[0]
            st["state"], st["plan"], st["visible"] = "lock", None, {}
            result = self._chain()
            self.box(self.marker_id, result if result in ("placed", "picked") else "failed")
            done.append(self.marker_id)
        if self.abort.is_set():
            return "aborted"
        return result

    def quick_look(self, ids):
        """Packages in `ids` seen from here or from where each was last seen (no sweep): those
        ids, nearest first, or ()."""
        looks = [None] + [_LAST_SEEN_HEAD[i] for i in ids if i in _LAST_SEEN_HEAD]
        for look in looks:
            if look is not None and not self.move_head(*look):
                return ()
            locs = tuple(i for i, b in head_cam.PACKAGE_LOCATORS.items() if b in ids)
            seen = [e for e in self.entries(tuple(ids) + locs, n=FIND_SURVEY_FRAMES, timeout=2.0, give_up_s=1.0)
                    if self.unloading or not self.in_basket(e)]
            for e in seen:   # a front marker stands for its box, where the box's centre is
                b = head_cam.PACKAGE_LOCATORS.get(int(e.get("id", -1)))
                if b is not None and e.get("centre") is not None:
                    e["id"], e["target_pt"] = b, e["centre"]
            if seen:
                hp = self.head_now()
                T = self.hc.matrix(hp["head_pan"], hp["head_tilt"])
                found = {int(e.get("id", ids[0])) for e in seen}
                for i in found:
                    self.st["boxes"][i] = "next"
                return tuple(sorted(found, key=lambda i: float(np.hypot(*(
                    (T @ np.append(np.median([m["target_pt"] for m in seen if m.get("id") == i], 0), 1.0))[:2]
                    - [head_cam.PAN_AXIS_X_M, 0.0])))))
        return ()

    def pick_from_here(self, place=True):
        """Not handeye's: the arm was driven onto a package by hand; take it from there. The
        magnet's own direction says which face (top or side), the magnet goes on, a side face gets
        the hold check, then the pick's own lift and place (asked for 2026-11-28, after a manual
        approach). -> "placed" | "picked" | "failed" | "aborted"."""
        st, kin, mm = self.st, self.kin, self.hc.magnet_m
        self.abort.clear()
        self.place_after = place
        if not self.mag.magnet:
            self.say("no magnet board: plug in the ESP32 and restart", 20.0)
            return "failed"
        if st["state"] == "holding":
            self.say("holding a package (magnet ON): place or release it first", 20.0)
            return "failed"
        if not st["arm_held"]:
            self.hold(True)
        for j in PRESS_JOINTS:   # start()'s reset: a crashed press can leave the RAM limit low
            self.io.set_torque_limit(j, FULL_TORQUE)
        q = self.arm_q()
        z = kin.flange(q)[:3, 2]
        p = kin.tool_point(q, mm)
        elev = face_elev(z)
        if elev >= 90.0 - FACE_TOP_DEG:
            st["face"], st["axis"] = "top", np.array([0.0, 0.0, 1.0])
        elif abs(elev) <= FACE_SIDE_DEG:
            # level: a side face is vertical, and a flush magnet reads a few deg off level in the
            # model (side_pitch_deg), which would tilt the pull-back and the lift
            st["face"], st["axis"] = "side", np.array([z[0], z[1], 0.0]) / np.linalg.norm(z[:2])
        else:
            self.say(f"the magnet points {elev:.0f} deg up: neither a top nor a side face", 20.0)
            return "failed"
        st["locked"], st["high_m"], st["hover_m"] = p.copy(), SIDE_HIGH_M, SIDE_HOVER_M
        st["pitch_top"], st["state"], st["plan"] = None, "lock", None
        # which package, for the hold check's look: whichever known marker is in view
        self.head_goal = self.head_now()
        ids = tuple(head_cam.PACKAGE_TARGETS_M)
        seen = self.entries(ids, n=3, timeout=1.5, give_up_s=1.0)
        self.marker_id = int(seen[0].get("id", ids[0])) if seen else ids[0]
        log.info("from here: %s face, magnet at %s cm, marker %s", st["face"], np.round(p * 100, 1),
                 self.marker_id if seen else "not in view")
        for attempt in (1, 2):
            if self.magnet_set(True) is True:
                break
            if attempt == 2:
                self.say("the magnet did NOT confirm ON: not lifting", 1e9)
                st["flag"] = "ABORTED"
                return "failed"
            self.clock.sleep(0.3)
        self.clock.sleep(GRIP_WAIT_S)
        settled = self.model_pitch(q)
        if st["face"] == "side" and self.cfg.side_hold_check and seen:
            held = self.side_held(0.0, settled)
            if held is False or (held is None and st["flag"] == "ABORTED"):
                return "aborted" if self.abort.is_set() else "failed"
        q = self.arm_q()
        p = kin.tool_point(q, mm)
        z_now = float((p - st["locked"]) @ st["axis"])
        up = (self.lift_path(p, SIDE_LIFT_M, settled) if st["face"] == "side"
              else self.straight(z_now, HIGH_M, 0.01, pitch=settled))
        if up is None:
            self.say("magnet ON and holding, but the lift isn't solvable from here: drive it up by hand", 1e9)
            st["state"], st["flag"] = "holding", "HOLDING"
            return "picked"
        if not self.move_path(up, "LIFTING", LIFT_MPS):
            self.say("ABORTED during the lift: holding, magnet still ON", 1e9)
            st["state"] = "holding"
            return "aborted"
        st["state"], st["flag"] = "holding", "HOLDING"
        self.say("HOLDING: magnet on, lifted", 1e9)
        if place and st["place_q"] is not None and self.do_place(st["place_q"]):
            return "placed"
        return "aborted" if self.abort.is_set() else ("picked" if st["state"] == "holding" else "failed")

    # ---- hand-eye touch samples (handeye capture --touch's LOOK and TOUCH, not its page) ------
    def sample_look(self):
        """handeye take_look over the pick's camera: the magnet target of whichever package
        marker is in view, from 10 frames, and the head's measured angles. -> (message, pending
        or None). The arm should be clear of the marker."""
        ids = tuple(head_cam.PACKAGE_TARGETS_M)
        ents = self.entries(ids, n=10, timeout=4.0, give_up_s=2.0)
        by = {}
        for e in ents:
            by.setdefault(int(e.get("id", ids[0])), []).append(e)
        if not by:
            return "no package marker in view: point the head at it", None
        mid, es = max(by.items(), key=lambda kv: len(kv[1]))
        if len(es) < 6:
            return f"marker {mid} seen in {len(es)}/10 frames: move the arm out of the way", None
        pts = np.array([e["target_pt"] for e in es])
        spread = float(np.linalg.norm(pts.std(0)) * 1000)
        if spread > 4.0:
            return f"target jitters {spread:.1f} mm: not taken", None
        hp = self.head_now()
        px = np.median([e["px"] + [e["size_px"]] for e in es], 0)
        return (f"LOOKED at marker {mid}. Put the magnet flat on the circle, then touch"), {
            "p_cam": [float(v) for v in np.median(pts, 0)], "head_deg": [hp["head_pan"], hp["head_tilt"]],
            "px": [float(px[0]), float(px[1])], "size_px": float(px[2]), "marker": mid}

    def sample_touch(self, pending, path):
        """handeye take_touch: the arm's joints now (magnet flat on the circle) finish the
        pending look's sample, appended to `path` (handeye_samples.json). -> message."""
        pos = self.io.read()
        moved = max(abs(pos["head_pan"] - pending["head_deg"][0]), abs(pos["head_tilt"] - pending["head_deg"][1]))
        if moved > 1.5:   # handeye HEAD_MOVED_DEG
            return f"the head moved {moved:.1f} deg since the look: look again"
        path = Path(path)
        samples = json.loads(path.read_text()) if path.is_file() else []
        samples.append({"arm_deg": [float(pos[j]) for j in ARM], "head_deg": pending["head_deg"],
                        "p_cam": pending["p_cam"], "px": pending["px"], "size_px": pending["size_px"],
                        "kind": "touch", "t": time.time()})
        path.write_text(json.dumps(samples, indent=1))
        q = self.arm_q()
        T = self.hc.matrix(*pending["head_deg"])
        cam_pt = (T @ np.append(pending["p_cam"], 1.0))[:3]
        err = np.linalg.norm(self.kin.tool_point(q, self.hc.magnet_m) - cam_pt) * 1000
        return (f"sample {len(samples)} taken (marker {pending['marker']}): the current model puts the magnet "
                f"{err:.0f} mm from where the camera puts the circle")

    def unload(self, marker_id=None, look=None, want=None, cls=None):
        """_unload, then back out of any close-in: the drop at B closed in to 11 cm off the
        table and the next leg's Nav2 saw "collision ahead" there until it gave up (2026-12-14).
        The pick backs out the same way (arm_driver back_out). Placed or not, it goes back."""
        self._closed_xy = [0.0, 0.0]
        try:
            return self._unload(marker_id, look, want, cls)
        finally:
            dx, dy = self._closed_xy
            if math.hypot(dx, dy) > 0.02 and self.base is not None and not self.abort.is_set():
                self.say(f"backing out the {math.hypot(dx, dy) * 100:.0f} cm it closed in on the table", 8.0)
                if not self.base.move_xy(-dx, -dy, CLOSE_MPS):
                    log.warning("close-in back-out stopped short")
            self._closed_xy = [0.0, 0.0]

    def _unload(self, marker_id=None, look=None, want=None, cls=None):
        """The operator view's Unload: the package the place pose left in the body, out onto the
        table. The head aimed at the place pose's magnet spot, then the pick's own lock, plan and
        press (no pull-in), then the taught table pose with the base where it is. No table pose:
        it holds the package for the pad, and Save table keeps where it's driven to. Not in
        handeye. -> "placed" | "picked" | "failed" | "aborted".
        look / want / cls (a drop at a map pin, arm frame): the free spot is looked for there,
        nearest `want`, on what the segmenter calls `cls`; never the taught table pose, which is
        another table."""
        st, cfg = self.st, self.cfg
        st["spot"] = None
        if st["place_q"] is None:
            self.say("no place pose saved: Unload looks where the place pose leaves the package", 20.0)
            return "failed"
        if not self.mag.magnet:
            self.say("no magnet board: plug in the ESP32 and restart", 20.0)
            return "failed"
        if st["state"] == "holding":
            self.say("holding a package (magnet ON): place or release it before Unload", 20.0)
            return "failed"
        ids = tuple(head_cam.PACKAGE_TARGETS_M) if marker_id is None else (int(marker_id),)
        self.marker_id, self.find_ids = ids[0], (ids if len(ids) > 1 else None)
        # The box whose height plans the place (place_heights, the side place). A drop at a map
        # pin names none: the cargo's newest box, the one unload_all takes first and the one on
        # top. Without it the pin drop on table B (+18 cm) only tried face-down: out of reach
        # (2026-12-07).
        self.place_box = (int(marker_id) if marker_id is not None
                          else _CARGO[-1]["id"] if _CARGO else None)
        self.place_mode = None
        self.place_after = True
        self.abort.clear()
        st["state"], st["plan"], st["visible"] = "lock", None, {}
        self.head_goal = self.head_now()
        # A box the cargo knows is looked for in its own half; one it doesn't (put in by hand, or
        # before the cargo was kept) leaves the halves unknown: felt for again, as before.
        known = [e for e in _CARGO if marker_id is not None and e["id"] == int(marker_id)]
        self.unload_spot = known[-1]["spot"] if known else None
        if not _CARGO:
            _FILLED_SPOTS.clear()
        # the table first, the arm at rest and nothing held: a refusal leaves the box in the body
        drop = look is not None
        st["table_dy"] = 0.0
        if getattr(self, "_need_box", False) and not drop:
            # a later box of an Unload all with no cargo list: one in the basket first, or the
            # table look strafed 30 cm for a box that wasn't there (2026-12-12)
            self._need_box = False
            if st["place_q"] is not None and self.cam is not None:
                pb = self.kin.tool_point(st["place_q"], self.hc.magnet_m)
                self.move_head(*self.aim_head_at(np.array([pb[0], pb[1], pb[2] - 0.05])))
            if not self.find_marker(search=False):
                log.info("unload: no more boxes in the basket")
                return "failed"
        if (not drop and cfg.unload_target == "table_q" and (cfg.table_spot_shift_cm or cfg.table_align)
                and st["table_q"] is not None
                and getattr(self.base, "move_xy", None) is not None):
            if not st["arm_held"]:
                self.hold(True)
            if st["rest_q"] is not None and np.max(np.abs(self.arm_q() - st["rest_q"])) > math.radians(3) \
                    and not self.go_rest():
                return "failed"
            if cfg.table_align and not self.table_align():
                return "aborted" if self.abort.is_set() else "failed"
            dy = self.table_free_shift()
            if dy is None:
                self.say(f"NOT unloading: no free table here or {cfg.table_spot_shift_cm:.0f} cm either side: "
                         "move the robot closer or along the table, or clear it", 20.0)
                return "failed"
            st["table_dy"] = 0.0
            if dy:
                # there now, the arm at rest and nothing held (asked for 2026-12-12: camera picks
                # the spot, then the base shifts sideways)
                log.info("unload: base %+.0f cm left to the free table spot", dy * 100)
                if not self.drive_xy(0.0, dy):
                    return "aborted" if self.abort.is_set() else "failed"
                self._table_off = getattr(self, "_table_off", 0.0) + dy
            self._table_spot = getattr(self, "_table_off", 0.0)
        if not drop and st["place_q"] is not None and self.cam is not None:
            # the head into the basket first, wherever it was left: an earlier run's head on the
            # table (track_box) looked for box 10 there, unseen from all three looks (2026-12-12)
            pb = self.kin.tool_point(st["place_q"], self.hc.magnet_m)
            self.move_head(*self.aim_head_at(np.array([pb[0], pb[1], pb[2] - 0.05])))
        if cfg.unload_target == "free_spot" or drop:
            if not st["arm_held"]:
                self.hold(True)
            if st["rest_q"] is not None and np.max(np.abs(self.arm_q() - st["rest_q"])) > math.radians(3) \
                    and not self.go_rest():
                return "failed"
            if cfg.close_in:
                ci = self.close_in(look=look, cls=cls or cfg.place_cls)
                if ci == "aborted":
                    return "aborted" if self.abort.is_set() else "failed"
                log.info("close-in: %s", ci)
            got = self.survey_surface(look=look, want=want,
                                      cls=cls or (cfg.place_cls if self.seg is not None else None))
            # A table seen with free room but too high for the magnet to come down flat onto from
            # over the tallest package (+7.5 cm in the arm's frame, 2026-12-07: nothing solves from
            # 10 to 42 cm out) is still the table the taught pose was saved on: that, as with no table.
            reach = got == "refused" and st.get("survey_reach") and st["table_q"] is not None and not drop
            if not reach and (got == "refused" or (got == "none" and (st["table_q"] is None or drop))):
                return "aborted" if self.abort.is_set() else "failed"
            if reach:
                self.say("the free part of the table is out of the arm's reach: unloading onto the taught "
                         "table pose", 8.0)
            elif got == "none":
                self.say("no table seen: unloading onto the taught table pose", 8.0)
        self._unload_backed = 0.0
        if not drop and cfg.unload_target == "table_q" and cfg.unload_back_cm and getattr(self.base, "_drive", None):
            # Lifted where it stood, the box caught the table's edge and came off the magnet
            # (2026-12-16): back first, unload_carry comes forward again with the box raised.
            log.info("unload: base back %.0f cm, so the box clears the table on the way up", cfg.unload_back_cm)
            if not self.drive_timed(-cfg.unload_back_cm / 100.0):
                return "aborted" if self.abort.is_set() else "failed"
            self._unload_backed = cfg.unload_back_cm / 100.0
        self.unloading = True
        try:
            result = self._chain(unload=True)
        finally:
            self.unloading = False
        if self._unload_backed and st["state"] != "holding" and not self.abort.is_set():
            # nothing picked: back to where it stood, so the next Unload starts there
            back, self._unload_backed = self._unload_backed, 0.0
            self.drive_timed(back)
        if result == "placed" and self.still_in_basket():
            self.say(f"NOT unloaded: box {self.marker_id} is still in the basket", 1e9)
            return "failed"
        if result in ("placed", "picked"):
            cargo_remove(self.marker_id)
        if self.abort.is_set():
            return "aborted"
        if result == "picked" and st["table_q"] is None:
            self.say("holding it: drive the arm over the table with the pad, then Save table", 1e9)
        return result

    def still_in_basket(self):
        """After an unload: the box's marker seen in the basket. The board's "on" is no proof of a
        hold: box 10 came off against the table's edge and the arm set nothing down, "placed"
        (2026-12-16). False when it isn't seen: no proof either way."""
        if self.cam is None or self.st.get("place_q") is None:
            return False
        pb = self.kin.tool_point(self.st["place_q"], self.hc.magnet_m)
        if not self.move_head(*self.aim_head_at(np.array([pb[0], pb[1], pb[2] - 0.05]))):
            return False
        return any(self.in_basket(e) for e in self.entries((self.marker_id,), n=5, timeout=2.0, give_up_s=1.5))

    def unload_all(self, most=4):
        """Unload every box the cargo lists, the last one in first (a stacked box is on top); with
        none listed, Unload any box until one isn't found, at most `most`. Each goes to the table
        pose. -> "placed" when at least one came out and the run ended on an empty body,
        else the failing unload's result."""
        todo = [e["id"] for e in reversed(_CARGO)][:most]
        out = []
        for mid in (todo or [None] * most):
            self._need_box = bool(out) and mid is None
            r = self.unload(mid)
            self._need_box = False
            if r != "placed":
                if r == "failed" and out and not todo:   # nothing more to find in the body
                    break
                if out:   # the failing unload already said why: keep its words on screen
                    log.info("unload all: box %s out, then %s", ", ".join(map(str, out)), r)
                return r
            out.append(self.marker_id)
        if out:
            self.say(f"unloaded {len(out)} box{'es' if len(out) > 1 else ''} ({', '.join(map(str, out))})", 1e9)
            return "placed"
        return "failed"

    def _chain(self, unload=False):
        st = self.st
        if not st["arm_held"]:
            self.hold(True)
        from_rest = st["rest_q"] is not None
        if from_rest and np.max(np.abs(self.arm_q() - st["rest_q"])) > math.radians(3):
            if not self.go_rest():
                return "failed"
        # Unload: the package sits where the place pose's magnet left it; look there first
        if unload:
            st["flag"] = "SEARCHING"
            aim = self.kin.tool_point(st["place_q"], self.hc.magnet_m)
            spot = getattr(self, "unload_spot", None)
            if spot is not None and spot < len(self.cfg.place_spots_cm or ()):
                aim = aim + [self.cfg.place_spots_cm[spot][0] / 100.0, self.cfg.place_spots_cm[spot][1] / 100.0, 0.0]
            if not self.move_head(*self.aim_head_at(aim)):
                return "failed"
        # Unload knows where the box is: unseen there, the arm is in the way, and a head sweep
        # can't help (68 s of it before the step-aside, 2026-11-28): straight to the step-aside
        if not self.find_marker(search=not unload) or not self.approach() or not self.lock_and_plan():
            return "failed"
        # from rest the joint move starts above and behind: no raise first (handeye, 2026-11-15)
        if st["face"] == "top" and not from_rest and not self.raise_clear():
            return "failed"
        if not self.do_go():
            return "failed"
        self.descend_and_pick()
        if unload and st.get("spot") is not None and st["state"] == "holding":
            return "placed" if self.do_place_spot(st["spot"]) else "picked" if st["state"] == "holding" else "failed"
        q_pl = st["table_q"] if unload else st["place_q"]
        st["spots_seen_taken"] = None
        if (st["state"] == "holding" and q_pl is not None and getattr(self, "place_after", True) and not unload
                and self.cfg.place_look and len(self.cfg.place_spots_cm or ()) > 1):
            st["spots_seen_taken"] = self.look_in_basket(q_pl)
        if st["state"] == "holding" and q_pl is not None and getattr(self, "place_after", True):
            if self.do_place(q_pl, base_back=not unload):
                return "placed"
        return "picked" if st["state"] == "holding" else "failed"

    def place(self):
        """handeye's Place button (n): only while holding, with a place pose."""
        if self.st["state"] != "holding" or self.st["place_q"] is None:
            self.say("nothing held, or no place pose saved", 20.0)
            return False
        self.abort.clear()
        return self.do_place()
