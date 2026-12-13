"""The package registry: configs/packages.yaml, the boxes the pick knows by ArUco marker.

Stdlib + PyYAML only, no numpy: serve.py (system python3 in the console container) reads and
writes it for the operator view's Boxes popover, head_cam (lerobot env, and arm_driver in the
robot stack) turns it into the pick's PACKAGE_TARGETS_M / PACKAGE_LOCATORS.

A box is measured the way the operator does it with a ruler on the top face: the midpoint of
the marker's TOP black edge is `right_mm` right of and `above_mm` above the magnet disc's
centre, in the marker's own axes as printed (x right, y up). head_cam's offset is the other way
round (the disc from the marker, metres), so target = (-right_mm, -above_mm) / 1000.
`locators` are markers on the box's other faces: they carry no target, seen alone they only say
where the box is (head_cam.PACKAGE_LOCATORS).
"""
from __future__ import annotations

import os
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
REGISTRY = REPO / "configs" / "packages.yaml"

DICT_IDS = range(0, 50)      # cv2.aruco.DICT_4X4_50: every marker the pick can decode
MAX_MM = 150.0               # the disc and the marker share one face; a box's face is < 30 cm
MAX_LABEL = 32
MIN_HEIGHT_MM = 10.0        # a box's height_mm: thinner than this is a typo, not a box
MAX_LOCATORS = 8

# What configs/packages.yaml held when it was made (2026-11-29), and what the pick uses when the
# file is missing or invalid, so a bad hand edit never leaves the robot knowing no box at all.
DEFAULT_BOXES = [
    # measured 2026-11-11: the layout every package had then
    {"id": 10, "label": "white", "right_mm": 35.68, "above_mm": 47.93, "locators": [0], "height_mm": 55.0},
    # measured 2026-11-28; 5 is on another side (read beside 4 and 7; unknown, it sent the robot
    # after box 4 once that was in the basket)
    {"id": 4, "label": "brown", "right_mm": 30.95, "above_mm": 44.04, "locators": [7, 5]},
    # added 2026-11-29: its marker sits where box 10's does over the magnet
    {"id": 6, "label": "", "right_mm": 35.68, "above_mm": 47.93, "locators": []},
]

HEADER = """\
# The packages the pick knows, by the ArUco id of the marker on their top face (DICT_4X4_50,
# 0-49). Edited from the operator view (Robot view, the arm pad's ... menu -> Boxes), or by hand.
#   right_mm, above_mm: the midpoint of the marker's TOP black edge is this far right of and
#     above the magnet disc's centre, in the marker's axes as printed (negative = left / below)
#   locators: markers on the box's other faces; seen alone they only say where the box is
#   height_mm (optional): top face to bottom; the table place plans from it (else the tallest box)
# A running pick re-reads this at the start of each pick (scripts/head_cam.py refresh_packages).
# If it does not validate, the pick falls back to scripts/box_registry.py DEFAULT_BOXES.
"""


class RegistryError(ValueError):
    pass


def _marker_id(v, what):
    # bool is an int to Python: `true` in YAML must not become marker 1
    if isinstance(v, bool) or not isinstance(v, (int, float, str)):
        raise RegistryError(f"{what} must be a marker id 0-49")
    try:
        f = float(v)
    except ValueError:
        raise RegistryError(f"{what} must be a marker id 0-49, not {v!r}")
    if f != int(f) or int(f) not in DICT_IDS:
        raise RegistryError(f"{what} must be a whole number 0-49 (DICT_4X4_50), not {v!r}")
    return int(f)


def _mm(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float, str)):
        raise RegistryError(f"{what} must be a number of mm")
    try:
        f = float(v)
    except ValueError:
        raise RegistryError(f"{what} must be a number of mm, not {v!r}")
    if f != f or abs(f) > MAX_MM:   # f != f: NaN
        raise RegistryError(f"{what} must be within +-{MAX_MM:g} mm, not {v!r}")
    return round(f, 2)


def validate_box(raw) -> dict:
    """One box, normalised: {id, label, right_mm, above_mm, locators}. Raises RegistryError."""
    if not isinstance(raw, dict):
        raise RegistryError("a box must be a mapping")
    bid = _marker_id(raw.get("id"), "id")
    label = raw.get("label")
    label = "" if label is None else str(label).strip()
    if len(label) > MAX_LABEL:
        raise RegistryError(f"box {bid}: label longer than {MAX_LABEL} characters")
    if "right_mm" not in raw or "above_mm" not in raw:
        raise RegistryError(f"box {bid}: needs right_mm and above_mm")
    locs = raw.get("locators") or []
    if isinstance(locs, (int, str)) and not isinstance(locs, bool):
        locs = [x for x in str(locs).replace(",", " ").split() if x]
    if not isinstance(locs, (list, tuple)):
        raise RegistryError(f"box {bid}: locators must be a list of marker ids")
    if len(locs) > MAX_LOCATORS:
        raise RegistryError(f"box {bid}: at most {MAX_LOCATORS} locator markers")
    locs = [_marker_id(x, f"box {bid}: locator") for x in locs]
    if len(set(locs)) != len(locs):
        raise RegistryError(f"box {bid}: a locator is listed twice")
    out = {"id": bid, "label": label, "right_mm": _mm(raw["right_mm"], f"box {bid}: right_mm"),
           "above_mm": _mm(raw["above_mm"], f"box {bid}: above_mm"), "locators": locs}
    # height_mm (optional): top face to bottom. Known, the table place plans from it instead of
    # the tallest box's clearance (pick_core.place_heights): table B, +15 cm in the arm's frame,
    # was "out of reach" for a 12 cm box and in reach for box 10 at ~5.5 cm (2026-12-07)
    h = raw.get("height_mm")
    if h not in (None, ""):
        h = _mm(h, f"box {bid}: height_mm")
        if not MIN_HEIGHT_MM <= h <= MAX_MM:
            raise RegistryError(f"box {bid}: height_mm must be {MIN_HEIGHT_MM:g}-{MAX_MM:g} mm, not {h:g}")
        out["height_mm"] = h
    return out


def validate(boxes) -> list[dict]:
    """The whole registry: every box valid, and no marker id used twice anywhere (a top marker
    and a locator, or two boxes'), since the pick maps each id to exactly one box."""
    if not isinstance(boxes, (list, tuple)):
        raise RegistryError("boxes must be a list")
    out, owner = [], {}
    for raw in boxes:
        b = validate_box(raw)
        if any(o["id"] == b["id"] for o in out):
            raise RegistryError(f"marker {b['id']} is used twice: two boxes have that id")
        for i, role in [(b["id"], "its top marker")] + [(x, "a locator") for x in b["locators"]]:
            if i in owner:
                raise RegistryError(f"marker {i} is used twice: by box {owner[i]} and as box {b['id']}'s {role}"
                                    if owner[i] != b["id"] else f"box {b['id']}: marker {i} is its top marker and a locator")
            owner[i] = b["id"]
        out.append(b)
    return out


def read(path: Path | None = None) -> list[dict]:
    """configs/packages.yaml, validated. Raises OSError (missing/unreadable) or RegistryError."""
    import yaml
    try:
        raw = yaml.safe_load(Path(path or REGISTRY).read_text())
    except yaml.YAMLError as e:
        raise RegistryError(f"not valid YAML: {e}")
    if not isinstance(raw, dict) or "boxes" not in raw:
        raise RegistryError("needs a top-level `boxes:` list")
    return validate(raw["boxes"] or [])


def load(path: Path | None = None) -> tuple[list[dict], str | None]:
    """(boxes, problem): the file's boxes, or DEFAULT_BOXES and why the file wasn't used."""
    try:
        return read(path), None
    except FileNotFoundError:
        return [dict(b) for b in DEFAULT_BOXES], f"{Path(path or REGISTRY).name} is missing: the built-in boxes"
    except (OSError, ImportError, RegistryError) as e:
        return [dict(b) for b in DEFAULT_BOXES], f"{Path(path or REGISTRY).name}: {e}"


def targets_m(boxes) -> dict:
    """{marker id: (x, y)} the magnet disc from the marker's top-edge midpoint, metres (head_cam's
    convention). round(.., 7): -35.68 / 1000 must be the same float as the old literal -0.03568."""
    return {b["id"]: (round(-b["right_mm"] / 1000.0, 7), round(-b["above_mm"] / 1000.0, 7)) for b in boxes}


def heights_m(boxes) -> dict:
    """{top marker id: height in metres} for the boxes that have one."""
    return {b["id"]: round(b["height_mm"] / 1000.0, 5) for b in boxes if b.get("height_mm") is not None}


def locators(boxes) -> dict:
    """{locator marker id: its box's id}."""
    return {i: b["id"] for b in boxes for i in b["locators"]}


def dump(boxes) -> str:
    """The file's text: written by hand, not yaml.safe_dump, so the header stays and each box is
    one short block (a diff of one edit is a few lines)."""
    lines = [HEADER, "boxes:"]
    for b in boxes:
        lines.append(f"  - id: {b['id']}")
        if b.get("label"):
            lines.append(f"    label: {_quote(b['label'])}")
        lines.append(f"    right_mm: {b['right_mm']:g}")
        lines.append(f"    above_mm: {b['above_mm']:g}")
        if b.get("height_mm") is not None:
            lines.append(f"    height_mm: {b['height_mm']:g}")
        lines.append(f"    locators: [{', '.join(str(i) for i in b['locators'])}]")
    return "\n".join(lines) + "\n"


def _quote(s):
    import json
    return json.dumps(s)   # a JSON string is a YAML double-quoted scalar: any label round-trips


def write(boxes, path: Path | None = None) -> list[dict]:
    """Validate and write atomically (temp file in the same directory, then rename): a pick that
    re-reads the file mid-write sees the old registry or the new one, never half of one."""
    boxes = validate(boxes)
    path = Path(path or REGISTRY)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        tmp.write_text(dump(boxes))
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            tmp.unlink()
    return boxes


def apply(boxes, op, box=None, box_id=None, was=None) -> list[dict]:
    """One edit from the operator view: op "upsert" adds `box` or replaces the box with its id
    (or with `was`, when an edit changed the id), in place in the list; op "delete" drops
    `box_id`. The result is validated whole, so an id clash names both boxes."""
    boxes = [dict(b) for b in boxes]
    if op == "delete":
        bid = _marker_id(box_id, "id")
        if not any(b["id"] == bid for b in boxes):
            raise RegistryError(f"no box {bid}")
        return validate([b for b in boxes if b["id"] != bid])
    if op != "upsert":
        raise RegistryError("op must be upsert or delete")
    new = validate_box(box)
    old = new["id"] if was is None or was == "" else _marker_id(was, "was")
    at = next((k for k, b in enumerate(boxes) if b["id"] == old), None)
    if old != new["id"] and any(b["id"] == new["id"] for b in boxes):
        raise RegistryError(f"box {new['id']} already exists: edit that one, or pick another id")
    if at is None:
        if was not in (None, ""):
            raise RegistryError(f"no box {old}")
        boxes.append(new)
    else:
        boxes[at] = new
    return validate(boxes)
