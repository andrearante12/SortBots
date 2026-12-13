#!/usr/bin/env python3
"""The saved-map library: manifest schema, listing, and artifact copying.

A *library map* is a named, committed snapshot of an explored environment,
living in `maps/<name>/`. It exists so a demo or test run can start from an
already-explored warehouse instead of re-exploring for twenty minutes:

    maps/<name>/
      map.json          # the manifest this module reads and writes
      grid.pgm          # occupancy grid, map_saver trinary output
      grid.yaml         # its metadata; `image:` stays RELATIVE (see below)
      map.db            # the primary robot's RTAB-Map pose graph (git-lfs)
      map_<rid>.db      # additional robots from a fleet save (git-lfs)

The GRID and the POSE GRAPH have different lifetimes, and that asymmetry is the
whole reason `db_state` exists. The grid can only be captured while the stack is
UP (it comes off the live fused /map topic); a plain copy of the sqlite pose
graph is only safe while the stack is DOWN, or via RTAB-Map's own backup service
which closes the file first. So `scripts/maps.sh save` is idempotent: run it
mid-run and you may get `db_state: "pending"` (grid in, pose graph not yet); run
it again after teardown and it promotes to `"complete"`.

Deliberately ROS-free — pure stdlib + PyYAML + numpy, same constraint as
webui/session.py, so it unit-tests offline (tests/maps_test.py) and imports
cleanly into serve.py's request path with no rclpy anywhere near it.

Grid metadata note: `grid.yaml`'s `image:` MUST stay relative.
scripts/map_coverage.py resolves a relative image against the yaml's own parent,
which is what keeps a `maps/<name>/` directory relocatable after a clone. An
absolute path baked in at save time would break on every other machine.
"""
from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
import re
import sqlite3
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent

# map_coverage.py is the single authority on turning a .yaml/.pgm pair into cell
# counts and areas — it defends against a subtlety this module must not
# re-derive (trinary sentinels vs. thresholds; see its classify_file docstring).
sys.path.insert(0, str(REPO_ROOT / "scripts"))
import map_coverage  # noqa: E402

# Overridable for the same reason session.py's SESSIONS_DIR is: tests point the
# whole chain (maps.sh, serve.py, session.py) at a temp dir instead of the
# repo's own maps/.
MAPS_DIR = Path(os.environ["SORTBOTS_MAPS_DIR"]) if os.environ.get("SORTBOTS_MAPS_DIR") \
    else REPO_ROOT / "maps"

# Lowercase-only, and no dots: a name becomes a directory name, an
# `<option value>` in the dashboard, and a shell word in `maps.sh save <name>`.
# Keeping it to this class means none of those three ever need quoting rules of
# their own, and it can't collide with `.` / `..`.
NAME_RX = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")

# Bumped only on a change that an older reader would MISREAD (not merely one it
# doesn't know about). read_manifest refuses anything higher rather than
# guessing, because the alternative is a demo silently loading the wrong DB.
SCHEMA_VERSION = 1

MANIFEST_NAME = "map.json"
GRID_STEM = "grid"

# git-lfs replaces a large file with a ~130-byte text pointer on a clone that
# doesn't have the extension installed. The file LOOKS present, so RTAB-Map
# opens it and fails deep inside sqlite. Catch it at the door instead.
LFS_POINTER_MAGIC = b"version https://git-lfs"

DB_STATES = ("pending", "complete", "pointer", "missing")


# Operator waypoints (the dashboard's Navigate panel). Two places:
#   - the WORKING set, data/nav_waypoints.json — what the dashboard edits live,
#     keyed by platform (the sim's world-anchored `map` frame and the robot's
#     are unrelated coordinates). data/ is gitignored: pins are working state.
#   - a map's own copy, maps/<name>/waypoints.json — snapshotted on save,
#     restored on load and kept current by edits made while that map is the
#     working set's owner, because a waypoint is only meaningful in the frame of
#     the map it was placed on.
# The working set records whose it is under WORKING_OWNER_KEY ({platform: map
# name, or null for a fresh map's own set}). Without that, a fresh-map run
# kept showing the previous saved map's pins (seen on the robot 2026-12-07:
# seh3040's A and B on a brand-new RTAB-Map db), because nothing could tell
# "this map's pins" from "whatever the last run left". A file with no tag for
# a platform predates this and is resolved by retire_working_waypoints.
NAV_WAYPOINTS_FILE = Path(os.environ["SORTBOTS_NAV_WAYPOINTS"]) \
    if os.environ.get("SORTBOTS_NAV_WAYPOINTS") else REPO_ROOT / "data" / "nav_waypoints.json"
MAP_WAYPOINTS_NAME = "waypoints.json"
# A leading underscore so it can never be mistaken for a platform key: readers
# (nodes/waypoints.py, the gateway's copy) only ever .get(platform).
WORKING_OWNER_KEY = "_maps"
MAX_NAV_WAYPOINTS = 64


class MapError(ValueError):
    """Bad map name, bad manifest, or a refused library operation."""


def utcnow() -> str:
    """UTC ISO-8601 to the second, matching session.py's session-id timestamps."""
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# --------------------------------------------------------------------------
# Naming and path confinement
# --------------------------------------------------------------------------

def resolve_dir(name: str, *, must_exist: bool = False) -> Path:
    """`maps/<name>/`, or raise. The only way to turn a request into a path.

    serve.py exposes `POST /api/map/save` on an interface that binds 0.0.0.0,
    so `name` is untrusted input. NAME_RX alone already excludes `/` and `..`,
    but the resolve()-and-confine check below is kept as well: NAME_RX could be
    loosened some day, and a symlink placed inside maps/ can escape MAPS_DIR
    without the name containing anything suspicious at all.
    """
    if not isinstance(name, str) or not NAME_RX.match(name):
        raise MapError(f"map name {name!r} does not match {NAME_RX.pattern}")
    root = MAPS_DIR.resolve()
    path = (root / name).resolve()
    if not _is_within(path, root):
        raise MapError(f"map name {name!r} resolves outside {root}")
    if must_exist and not (path / MANIFEST_NAME).is_file():
        raise MapError(f"no map named {name!r} in {root} (scripts/maps.sh list)")
    return path


def _is_within(path: Path, root: Path) -> bool:
    return path == root or root in path.parents


# --------------------------------------------------------------------------
# Manifest read / validate / write
# --------------------------------------------------------------------------

_REQUIRED = ("schema", "name", "created", "dbs", "db_state")


def validate(manifest: dict, *, name: str | None = None) -> dict:
    """Structural check. Returns the manifest so it can be used inline."""
    if not isinstance(manifest, dict):
        raise MapError(f"manifest must be a mapping, got {type(manifest).__name__}")

    missing = [k for k in _REQUIRED if k not in manifest]
    if missing:
        raise MapError(f"manifest missing required key(s) {missing}")

    schema = manifest["schema"]
    if not isinstance(schema, int) or schema < 1:
        raise MapError(f"schema must be a positive int, got {schema!r}")
    if schema > SCHEMA_VERSION:
        raise MapError(
            f"manifest schema {schema} is newer than this code understands "
            f"({SCHEMA_VERSION}) — update the repo rather than loading it blind"
        )

    if not NAME_RX.match(str(manifest["name"])):
        raise MapError(f"manifest name {manifest['name']!r} does not match {NAME_RX.pattern}")
    if name is not None and manifest["name"] != name:
        # Same rule as configs/scenarios/*.yaml: the name IS the address, so a
        # manifest disagreeing with its directory would make `maps.sh show X`
        # and `maps.sh rm X` operate on different things.
        raise MapError(f"manifest name {manifest['name']!r} != directory name {name!r}")

    if not isinstance(manifest["dbs"], dict):
        raise MapError("dbs must be a mapping of robot_id -> db entry")
    for rid, entry in manifest["dbs"].items():
        if not isinstance(entry, dict):
            raise MapError(f"dbs[{rid!r}] must be a mapping")
        for key in ("file", "state"):
            if key not in entry:
                raise MapError(f"dbs[{rid!r}] missing {key!r}")
        if entry["state"] not in DB_STATES:
            raise MapError(f"dbs[{rid!r}].state {entry['state']!r} not in {DB_STATES}")
        if "/" in str(entry["file"]) or str(entry["file"]).startswith("."):
            raise MapError(f"dbs[{rid!r}].file must be a bare filename, got {entry['file']!r}")

    if manifest["db_state"] not in DB_STATES:
        raise MapError(f"db_state {manifest['db_state']!r} not in {DB_STATES}")

    return manifest


def read_manifest(name: str, *, check_files: bool = True) -> dict:
    """Load, validate, and reconcile `maps/<name>/map.json` against the disk.

    `check_files` recomputes `db_state` from what is actually there, because the
    manifest records intent and the filesystem records fact, and they diverge in
    two ordinary ways: a clone without git-lfs leaves a pointer file, and
    someone can delete a .db by hand. Both must degrade to a disabled option in
    the UI rather than to a confusing RTAB-Map crash.
    """
    d = resolve_dir(name, must_exist=True)
    try:
        manifest = json.loads((d / MANIFEST_NAME).read_text())
    except json.JSONDecodeError as e:
        raise MapError(f"{d / MANIFEST_NAME}: not valid JSON ({e})") from e
    validate(manifest, name=name)
    if check_files:
        _reconcile(manifest, d)
    return manifest


def _reconcile(manifest: dict, d: Path) -> None:
    """Downgrade db entries whose file is missing or an unfetched LFS pointer."""
    for entry in manifest["dbs"].values():
        if entry["state"] != "complete":
            continue
        p = d / entry["file"]
        if not p.is_file():
            entry["state"] = "missing"
        elif is_lfs_pointer(p):
            entry["state"] = "pointer"
    manifest["db_state"] = rollup_db_state(manifest["dbs"])

    grid_yaml = d / f"{GRID_STEM}.yaml"
    manifest["has_grid"] = grid_yaml.is_file() and (d / f"{GRID_STEM}.pgm").is_file()


def rollup_db_state(dbs: dict) -> str:
    """One badge for the whole entry: the worst state any of its DBs is in.

    Ordered worst-first so a fleet map with one unfetched DB reads as "pointer"
    rather than as complete — the UI decides whether the entry is loadable from
    this single field.
    """
    if not dbs:
        return "pending"
    for state in ("missing", "pointer", "pending"):
        if any(e["state"] == state for e in dbs.values()):
            return state
    return "complete"


def write_manifest(name: str, manifest: dict) -> Path:
    """Validate then write atomically.

    Atomic because `maps.sh save` writes the manifest LAST, as the commit point
    of a multi-file operation: a reader must never see a manifest that claims a
    DB the copy hadn't finished writing. Same .tmp + os.replace pattern as
    SessionManager._persist().
    """
    d = resolve_dir(name)
    validate(manifest, name=name)
    d.mkdir(parents=True, exist_ok=True)
    target = d / MANIFEST_NAME
    tmp = d / f".{MANIFEST_NAME}.tmp"
    tmp.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
    os.replace(tmp, target)
    return target


def new_manifest(name: str, **kw) -> dict:
    """A schema-correct empty entry: grid pending, no DBs yet."""
    manifest = {
        "schema": SCHEMA_VERSION,
        "name": name,
        "title": kw.get("title") or name,
        "description": kw.get("description") or "",
        "created": utcnow(),
        "updated": utcnow(),
        "scene": kw.get("scene", "nvidia"),
        "robot_ids": list(kw.get("robot_ids") or [kw.get("primary_robot_id", "robot_0")]),
        "primary_robot_id": kw.get("primary_robot_id", "robot_0"),
        "source": kw.get("source") or {},
        "grid": None,
        "coverage": None,
        "dbs": {},
        "db_state": "pending",
        "versions": versions(),
    }
    return manifest


# --------------------------------------------------------------------------
# Listing
# --------------------------------------------------------------------------

def list_maps() -> list[dict]:
    """Every entry in MAPS_DIR, newest first, invalid ones INCLUDED.

    A manifest that fails to load comes back as `status: "invalid"` with an
    `error` string rather than being dropped — same contract as
    session.py's load_scenarios(). Silently hiding a broken entry is how you
    get "my map disappeared" with nothing to go on; showing it with the reason
    attached is how you get it fixed.
    """
    root = MAPS_DIR
    if not root.is_dir():
        return []
    out: list[dict] = []
    for d in sorted(p for p in root.iterdir() if p.is_dir()):
        if not (d / MANIFEST_NAME).is_file():
            continue
        try:
            manifest = read_manifest(d.name)
            manifest["status"] = "ready"
        except MapError as e:
            manifest = {
                "schema": SCHEMA_VERSION,
                "name": d.name,
                "title": d.name,
                "status": "invalid",
                "error": str(e),
                "db_state": "missing",
                "dbs": {},
                "created": "",
            }
        manifest["db_path"] = str(db_path(d.name, manifest))
        out.append(manifest)
    out.sort(key=lambda m: m.get("created") or "", reverse=True)
    return out


def db_path(name: str, manifest: dict) -> Path:
    """Absolute path of the DB `--map` should be pointed at for this entry."""
    d = MAPS_DIR / name
    primary = manifest.get("primary_robot_id", "robot_0")
    entry = (manifest.get("dbs") or {}).get(primary)
    return d / (entry["file"] if entry else "map.db")


# --------------------------------------------------------------------------
# Artifacts: grid stats and DB copying
# --------------------------------------------------------------------------

def grid_stats(yaml_path: Path) -> tuple[dict, dict]:
    """(grid metadata, coverage) for a map_saver .yaml/.pgm pair.

    Coverage numbers come straight from map_coverage.classify_file — the areas
    are the defensible metric (nodes/explorer.py's own explored_pct is a
    convenience readout whose denominator grows as the map does).
    """
    yaml_path = Path(yaml_path)
    summary = map_coverage.classify_file(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    grid = {
        "image": str(meta["image"]),
        "yaml": yaml_path.name,
        "resolution": float(meta["resolution"]),
        "width": summary["width"],
        "height": summary["height"],
        "origin": [float(v) for v in meta.get("origin", [0.0, 0.0, 0.0])],
        "occupied_thresh": float(meta.get("occupied_thresh", 0.65)),
        "free_thresh": float(meta.get("free_thresh", 0.25)),
        "mode": meta.get("mode", "trinary"),
        "negate": int(meta.get("negate", 0)),
    }
    coverage = {
        "free_m2": summary["area_m2"]["free"],
        "occupied_m2": summary["area_m2"]["occupied"],
        "known_m2": summary["area_m2"]["known"],
        "extent_m2": summary["area_m2"]["extent"],
        "cells": summary["cells"],
    }
    return grid, coverage


def is_lfs_pointer(path: Path) -> bool:
    """True for an unfetched git-lfs pointer standing in for the real file."""
    try:
        with open(path, "rb") as f:
            return f.read(len(LFS_POINTER_MAGIC)) == LFS_POINTER_MAGIC
    except OSError:
        return False


def sha256_file(path: Path, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(chunk), b""):
            h.update(block)
    return h.hexdigest()


def copy_db(src: Path, dst: Path, *, vacuum: bool = True) -> dict:
    """Consistent copy of an RTAB-Map sqlite pose graph. Returns a `dbs` entry.

    Done in Python, never by shelling out to sqlite3(1): the sqlite3 on PATH
    here is conda's and /usr/bin/sqlite3 does not exist, which is the same
    PATH-ordering trap that bites ros2's python shebangs.

    `Connection.backup()` takes sqlite's own consistent snapshot even if the
    source is being written — belt and braces behind maps.sh's pgrep guard.
    VACUUM INTO then rewrites it compactly; these DBs are 150-500 MB and every
    saved entry is a tracked git-lfs object, so the reclaim is worth the extra
    pass. --no-vacuum exists for when save time matters more than bytes.
    """
    src, dst = Path(src), Path(dst)
    if not src.is_file():
        raise MapError(f"no database at {src}")
    if is_lfs_pointer(src):
        raise MapError(f"{src} is an unfetched git-lfs pointer — run `git lfs pull`")
    dst.parent.mkdir(parents=True, exist_ok=True)

    staged = dst.with_suffix(dst.suffix + ".tmp")
    for leftover in (staged, staged.with_suffix(".tmp.vac")):
        leftover.unlink(missing_ok=True)
    try:
        # closing(), not a bare `with`: sqlite3's context manager commits the
        # transaction but does NOT close the connection, and os.replace on a
        # file this process still holds open is asking for trouble on the
        # copies that follow.
        with contextlib.closing(sqlite3.connect(f"file:{src}?mode=ro", uri=True)) as source, \
                contextlib.closing(sqlite3.connect(staged)) as target:
            source.backup(target)

        if vacuum:
            vac = staged.with_suffix(".tmp.vac")
            vac.unlink(missing_ok=True)
            with contextlib.closing(sqlite3.connect(staged)) as conn:
                # VACUUM INTO writes a fresh, defragmented database rather than
                # rewriting in place, so a failure here leaves `staged` intact.
                conn.execute("VACUUM INTO ?", (str(vac),))
            os.replace(vac, staged)

        os.replace(staged, dst)
    finally:
        staged.unlink(missing_ok=True)
        staged.with_suffix(".tmp.vac").unlink(missing_ok=True)

    return {
        "file": dst.name,
        "bytes": dst.stat().st_size,
        "sha256": sha256_file(dst),
        "vacuumed": bool(vacuum),
        "state": "complete",
    }


def integrity_ok(path: Path) -> tuple[bool, str]:
    """sqlite `pragma integrity_check` — catches a torn or truncated copy."""
    if is_lfs_pointer(path):
        return False, "unfetched git-lfs pointer (run `git lfs pull`)"
    try:
        with contextlib.closing(sqlite3.connect(f"file:{path}?mode=ro", uri=True)) as conn:
            result = conn.execute("pragma integrity_check").fetchone()[0]
    except sqlite3.Error as e:
        return False, f"sqlite error: {e}"
    return result == "ok", result


def load_or_init(name: str, **kw) -> dict:
    """Existing manifest if there is one, otherwise a fresh empty entry.

    This is what makes `maps.sh save` idempotent: the mid-run call creates the
    entry with the grid, the post-teardown call finds it and adds the pose
    graph, and either one alone is a valid (if incomplete) library entry.
    """
    try:
        return read_manifest(name)
    except MapError as e:
        if "no map named" not in str(e):
            raise
        return new_manifest(name, **kw)


# --------------------------------------------------------------------------
# CLI — the manifest half of scripts/maps.sh
# --------------------------------------------------------------------------
#
# maps.sh owns everything that needs ROS (map_saver_cli, the rtabmap/backup
# service); this owns everything that needs the schema. Split that way so the
# schema stays testable without a running graph.

def _cmd_list(args) -> int:
    entries = list_maps()
    if args.json:
        print(json.dumps(entries, indent=2))
        return 0
    if not entries:
        print(f"no saved maps in {MAPS_DIR}  (scripts/maps.sh save NAME)")
        return 0
    for m in entries:
        if m.get("status") == "invalid":
            print(f"! {m['name']:<24} invalid  {m['error']}")
            continue
        cov = m.get("coverage") or {}
        free = f"{cov['free_m2']:.0f} m2" if cov.get("free_m2") is not None else "no grid"
        print(
            f"{_MARK.get(m['db_state'], ' ')} {m['name']:<24} {m['db_state']:<9} "
            f"{free:>9}  {m.get('created', '')[:10]}  {m.get('title', '')}"
        )
    return 0


# Mirrors session.py --list's marker column: a glyph so a scan of the list
# shows loadability without reading the state word.
_MARK = {"complete": "•", "pending": "·", "pointer": "!", "missing": "!"}


def _cmd_show(args) -> int:
    manifest = read_manifest(args.name)
    if args.json:
        print(json.dumps(manifest, indent=2))
        return 0
    print(f"{manifest['name']}  —  {manifest.get('title', '')}")
    if manifest.get("description"):
        print(f"  {manifest['description'].strip()}")
    print(f"  created    {manifest.get('created')}   updated {manifest.get('updated')}")
    print(f"  scene      {manifest.get('scene')}   robots {manifest.get('robot_ids')}")
    grid, cov = manifest.get("grid"), manifest.get("coverage")
    if grid and cov:
        print(f"  grid       {grid['width']}x{grid['height']} @ {grid['resolution']:.3f} m")
        print(f"  coverage   {cov['free_m2']:.1f} m2 free, {cov['known_m2']:.1f} m2 known")
    else:
        print("  grid       (none saved)")
    for rid, e in manifest["dbs"].items():
        print(f"  db {rid:<10} {e['state']:<9} {e['bytes'] / 1e6:.0f} MB  {e['file']}")
    print(f"  db_state   {manifest['db_state']}")
    print(f"  load with  scripts/sim_ctl.sh start library_localize "
          f"map={db_path(args.name, manifest)}")
    return 0


def _cmd_init(args) -> int:
    manifest = load_or_init(
        args.name,
        title=args.title,
        description=args.description,
        scene=args.scene,
        primary_robot_id=args.robot_id,
        robot_ids=args.robot_ids.split(",") if args.robot_ids else None,
        source=json.loads(args.source) if args.source else None,
    )
    # An existing entry keeps its `created` but takes new metadata, so a
    # re-save can correct a title without orphaning the entry.
    for key, value in (("title", args.title), ("description", args.description),
                       ("scene", args.scene)):
        if value:
            manifest[key] = value
    manifest["updated"] = utcnow()
    write_manifest(args.name, manifest)
    print(f"[maps] {args.name}: manifest ready ({MAPS_DIR / args.name})")
    return 0


def _cmd_add_grid(args) -> int:
    manifest = load_or_init(args.name)
    manifest["grid"], manifest["coverage"] = grid_stats(Path(args.yaml))
    manifest["updated"] = utcnow()
    write_manifest(args.name, manifest)
    cov = manifest["coverage"]
    print(f"[maps] {args.name}: grid saved — {cov['free_m2']:.1f} m2 free, "
          f"{cov['known_m2']:.1f} m2 known")
    return 0


def _cmd_add_db(args) -> int:
    manifest = load_or_init(args.name)
    rid = args.robot_id
    primary = manifest.get("primary_robot_id", "robot_0")
    # The primary robot's DB is the one `--map` points at, so it gets the
    # unadorned name; others are suffixed. Only the primary is loadable today —
    # sortbots_bringup.launch.py hardwires every non-primary robot's
    # database_path to ~/.ros/sortbots_<rid>.db to work around a launch-config
    # leak, so a fleet entry is save-many / load-one.
    filename = "map.db" if rid == primary else f"map_{rid}.db"
    entry = copy_db(Path(args.src), MAPS_DIR / args.name / filename, vacuum=not args.no_vacuum)
    manifest["dbs"][rid] = entry
    if rid not in manifest["robot_ids"]:
        manifest["robot_ids"].append(rid)
    manifest["db_state"] = rollup_db_state(manifest["dbs"])
    manifest["updated"] = utcnow()
    write_manifest(args.name, manifest)
    print(f"[maps] {args.name}: {rid} pose graph saved — {entry['bytes'] / 1e6:.0f} MB "
          f"({filename})")
    return 0


def _cmd_verify(args) -> int:
    manifest = read_manifest(args.name)
    d = MAPS_DIR / args.name
    rc = 0
    if manifest.get("grid"):
        pgm = d / manifest["grid"]["image"]
        if pgm.is_file():
            print(f"  grid       ok ({pgm.name})")
        else:
            print(f"  grid       MISSING ({pgm})")
            rc = 1
    else:
        print("  grid       (none saved)")

    for rid, e in manifest["dbs"].items():
        p = d / e["file"]
        if not p.is_file():
            print(f"  db {rid:<10} MISSING ({p})")
            rc = 1
            continue
        if is_lfs_pointer(p):
            print(f"  db {rid:<10} UNFETCHED git-lfs pointer — run `git lfs pull`")
            rc = 1
            continue
        digest = sha256_file(p)
        if e.get("sha256") and digest != e["sha256"]:
            print(f"  db {rid:<10} SHA MISMATCH (manifest {e['sha256'][:12]}, "
                  f"disk {digest[:12]})")
            rc = 1
            continue
        ok, detail = integrity_ok(p)
        print(f"  db {rid:<10} {'ok' if ok else 'CORRUPT: ' + detail}")
        rc = rc or (0 if ok else 1)
    print(f"[maps] {args.name}: {'ok' if rc == 0 else 'PROBLEMS FOUND'}")
    return rc


def _cmd_rm(args) -> int:
    import shutil
    d = resolve_dir(args.name, must_exist=True)
    shutil.rmtree(d)
    print(f"[maps] removed {d}")
    return 0


# -- operator waypoints ------------------------------------------------------

def detect_platform() -> str:
    """Same rule as webui/session.py's, duplicated to keep this module leaf."""
    env = os.environ.get("SORTBOTS_PLATFORM")
    if env in ("sim", "real"):
        return env
    return "real" if Path("/etc/nv_tegra_release").exists() else "sim"


def validate_waypoints(raw) -> list[dict]:
    if not isinstance(raw, list) or len(raw) > MAX_NAV_WAYPOINTS:
        raise MapError(f"waypoints must be a list of at most {MAX_NAV_WAYPOINTS}")
    out, seen = [], set()
    for w in raw:
        if not isinstance(w, dict):
            raise MapError("each waypoint must be an object")
        name = str(w.get("name", "")).strip()
        if not name or len(name) > 32:
            raise MapError("waypoint names must be 1-32 characters")
        if name in seen:
            raise MapError(f"duplicate waypoint name: {name}")
        seen.add(name)
        try:
            x, y, yaw = (float(w.get(k, 0.0)) for k in ("x", "y", "yaw"))
        except (TypeError, ValueError):
            raise MapError(f"waypoint {name}: x, y, yaw must be numbers") from None
        wp = {"name": name, "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)}
        # arrival heading: "any" (along the way in, nodes/waypoints.py) or absent (face `yaw`)
        heading = w.get("heading")
        if heading not in (None, "fixed", "any"):
            raise MapError(f"waypoint {name}: heading must be 'fixed' or 'any'")
        if heading == "any":
            wp["heading"] = "any"
        if w.get("place") is not None:
            wp["place"] = _validate_place(name, w["place"], x, y)
        out.append(wp)
    return out


# A waypoint's optional `place`: the spot on a nearby surface where the arm sets a package
# down from that pose (the operator view's 3D Reconstruction mode, operator_droppoint.js). The
# pose is where the base stands; place is {x, y, z} on the surface (map frame) plus the
# surface class to look for there. Only "nearby": the arm reaches well under a metre, and a
# place across the room is a click on the wrong shelf.
PLACE_MAX_DIST_M = 2.0


def _validate_place(name: str, raw, x: float, y: float) -> dict:
    if not isinstance(raw, dict):
        raise MapError(f"waypoint {name}: place must be an object")
    try:
        px, py, pz = (float(raw[k]) for k in ("x", "y", "z"))
    except (KeyError, TypeError, ValueError):
        raise MapError(f"waypoint {name}: place needs numeric x, y, z") from None
    if math.hypot(px - x, py - y) > PLACE_MAX_DIST_M:
        raise MapError(f"waypoint {name}: place is more than {PLACE_MAX_DIST_M} m from the waypoint")
    cls = str(raw.get("cls") or "table").strip()[:32] or "table"
    out = {"x": round(px, 3), "y": round(py, 3), "z": round(pz, 3), "cls": cls}
    if isinstance(raw.get("height"), (int, float)):
        out["height"] = round(float(raw["height"]), 3)
    return out


def _read_json_dict(path: Path) -> dict:
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _write_json_atomic(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    tmp.replace(path)


def read_working_waypoints(platform: str) -> list[dict]:
    return _read_json_dict(NAV_WAYPOINTS_FILE).get(platform, [])


def working_waypoints_owner(platform: str) -> tuple[bool, str | None]:
    """(tagged, owner): whose pins the working set holds for `platform`.

    owner is a library map name, or None for a fresh map's own set. tagged is
    False for a file written before the tag existed (owner unknown)."""
    owners = _read_json_dict(NAV_WAYPOINTS_FILE).get(WORKING_OWNER_KEY)
    owners = owners if isinstance(owners, dict) else {}
    return platform in owners, owners.get(platform)


def _set_working(platform: str, points: list[dict], owner: str | None) -> None:
    data = _read_json_dict(NAV_WAYPOINTS_FILE)
    data[platform] = points
    owners = data.get(WORKING_OWNER_KEY)
    owners = owners if isinstance(owners, dict) else {}
    owners[platform] = owner
    data[WORKING_OWNER_KEY] = owners
    _write_json_atomic(NAV_WAYPOINTS_FILE, data)


def _map_waypoints_file(name: str) -> Path:
    return resolve_dir(name, must_exist=True) / MAP_WAYPOINTS_NAME


def _read_map_waypoints(name: str) -> list[dict] | None:
    f = _map_waypoints_file(name)
    return _read_json_dict(f).get("waypoints", []) if f.is_file() else None


def write_working_waypoints(platform: str, points) -> list[dict]:
    """An operator edit (POST /api/nav_waypoints): the working set, and, when
    it belongs to a saved map, that map's waypoints.json too.

    Written through rather than only on "Save & finish", so a pin placed on map
    X stays X's even when the run is never saved (a read-only run can't change
    its pose graph, but its pins are exactly what the operator meant to keep).
    It is the small JSON sidecar, never the git-lfs map.db the copy-on-load
    rule protects, and it changes only when the operator actually edits a pin.
    """
    points = validate_waypoints(points)
    data = _read_json_dict(NAV_WAYPOINTS_FILE)
    data[platform] = points
    _write_json_atomic(NAV_WAYPOINTS_FILE, data)
    tagged, owner = working_waypoints_owner(platform)
    if tagged and owner:
        try:
            f = _map_waypoints_file(owner)
        except MapError:
            return points   # the map was removed under a live run: keep the working set only
        _write_json_atomic(f, {"waypoints": points})
    return points


def retire_working_waypoints(platform: str, legacy_owner: str | None = None) -> str | None:
    """Make sure the current working set isn't lost before it is replaced.

    A saved map's set is already on disk (write-through). A fresh map's set
    that was never saved, or an untagged legacy file, is copied aside: a legacy
    set goes to `legacy_owner`'s waypoints.json when that map has none yet (the
    caller's best guess of the map it was made on), anything else to a
    timestamped file under data/waypoints_unattached/. Returns a note, or None.
    """
    points = read_working_waypoints(platform)
    tagged, owner = working_waypoints_owner(platform)
    if not points or (tagged and owner):
        return None
    if not tagged and legacy_owner:
        try:
            existing = _read_map_waypoints(legacy_owner)
        except MapError:
            existing = []   # no such map any more: fall through to the copy aside
        else:
            if existing is None:
                _write_json_atomic(_map_waypoints_file(legacy_owner), {"waypoints": points})
                return f"attached {len(points)} legacy waypoint(s) to map {legacy_owner!r}"
            if existing == points:
                return None
    stamp = utcnow().replace(":", "")
    aside = NAV_WAYPOINTS_FILE.parent / "waypoints_unattached" / f"{platform}-{stamp}.json"
    _write_json_atomic(aside, {"platform": platform, "owner": owner if tagged else "unknown",
                               "waypoints": points})
    return f"kept {len(points)} unattached waypoint(s) in {aside}"


def use_map_waypoints(platform: str, name: str | None,
                      legacy_owner: str | None = None) -> int:
    """Switch the working set to map `name`'s own pins (none if it has no
    waypoints.json), or to an empty fresh-map set when `name` is None.

    Always replaces the set: leaving it as it was when the target carries no
    pins is how another map's coordinates leaked into an unrelated frame.
    """
    note = retire_working_waypoints(platform, legacy_owner)
    if note:
        print(f"[maps] waypoints: {note}", file=sys.stderr)
    points = validate_waypoints(_read_map_waypoints(name) or []) if name else []
    _set_working(platform, points, name)
    return len(points)


def detach_working_waypoints(platform: str) -> None:
    """Keep the pins but own them as a fresh set (`waypoints: keep`): carried
    onto another map, an edit must not write through to the map they came from."""
    _set_working(platform, read_working_waypoints(platform), None)


def snapshot_waypoints(name: str, platform: str) -> int | None:
    """Working set -> maps/<name>/waypoints.json. Returns the count written.

    An EMPTY working set leaves the map's existing file alone (returns None):
    saving a map from a fresh dashboard that hasn't loaded its pins yet must
    not silently wipe the pins the map already carries.
    """
    points = read_working_waypoints(platform)
    if not points:
        return None
    _write_json_atomic(_map_waypoints_file(name), {"waypoints": points})
    # From here on they are `name`'s: a later edit in the same run writes
    # through to it. A legacy untagged set stays untagged (owner unknown).
    if working_waypoints_owner(platform)[0]:
        _set_working(platform, points, name)
    return len(points)


def restore_waypoints(name: str, platform: str) -> int:
    """maps/<name>/waypoints.json -> working set (empty when the map carries
    none). Returns the count."""
    return use_map_waypoints(platform, name)


def map_name_for_path(path) -> str | None:
    """`maps/<name>/<anything>` -> name; None for a path outside the library."""
    try:
        rel = Path(path).resolve().relative_to(MAPS_DIR.resolve())
    except (ValueError, OSError):
        return None
    return rel.parts[0] if len(rel.parts) >= 2 and NAME_RX.match(rel.parts[0]) else None


def _cmd_waypoints(args) -> int:
    platform = args.platform or detect_platform()
    if args.action == "save":
        n = snapshot_waypoints(args.name, platform)
        print(f"[maps] {args.name}: " + (f"saved {n} waypoint(s)" if n is not None
              else "no working waypoints — kept the map's existing set"))
    else:
        n = restore_waypoints(args.name, platform)
        print(f"[maps] {args.name}: restored {n} waypoint(s)")
    return 0


def main(argv=None) -> int:
    import argparse
    p = argparse.ArgumentParser(
        prog="maps_lib.py",
        description="Saved-map library manifest operations (the ROS-free half of "
                    "scripts/maps.sh — use that instead for ordinary work).",
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    q = sub.add_parser("list"); q.add_argument("--json", action="store_true")
    q.set_defaults(fn=_cmd_list)

    q = sub.add_parser("show"); q.add_argument("name"); q.add_argument("--json", action="store_true")
    q.set_defaults(fn=_cmd_show)

    q = sub.add_parser("init")
    q.add_argument("name")
    q.add_argument("--title"); q.add_argument("--description")
    q.add_argument("--scene", default="nvidia")
    q.add_argument("--robot-id", default="robot_0")
    q.add_argument("--robot-ids", default="")
    q.add_argument("--source", help="JSON provenance blob")
    q.set_defaults(fn=_cmd_init)

    q = sub.add_parser("add-grid"); q.add_argument("name"); q.add_argument("--yaml", required=True)
    q.set_defaults(fn=_cmd_add_grid)

    q = sub.add_parser("add-db")
    q.add_argument("name")
    q.add_argument("--src", required=True)
    q.add_argument("--robot-id", default="robot_0")
    q.add_argument("--no-vacuum", action="store_true")
    q.set_defaults(fn=_cmd_add_db)

    q = sub.add_parser("verify"); q.add_argument("name"); q.set_defaults(fn=_cmd_verify)
    q = sub.add_parser("rm"); q.add_argument("name"); q.set_defaults(fn=_cmd_rm)
    q = sub.add_parser("waypoints", help="snapshot (save) or restore (load) a map's operator waypoints")
    q.add_argument("action", choices=("save", "load"))
    q.add_argument("name")
    q.add_argument("--platform", choices=("sim", "real"))
    q.set_defaults(fn=_cmd_waypoints)

    args = p.parse_args(argv)
    try:
        return args.fn(args)
    except MapError as e:
        print(f"[maps] {e}", file=sys.stderr)
        return 1


def versions() -> dict:
    """Cheap provenance only.

    Isaac's version is deliberately NOT collected: reading it means sourcing
    activate_isaac.sh, which hard-refuses a ROS-sourced shell — and maps.sh runs
    in exactly such a shell. A null is more honest than a subshell that can't run.
    """
    rtabmap = None
    try:
        for p in Path("/opt/ros/jazzy/include").glob("rtabmap-*"):
            rtabmap = p.name.split("-", 1)[1]
            break
    except OSError:
        pass
    return {
        "rtabmap": rtabmap,
        "ros_distro": os.environ.get("ROS_DISTRO", "jazzy"),
        "isaac": None,
    }


if __name__ == "__main__":
    sys.exit(main())
