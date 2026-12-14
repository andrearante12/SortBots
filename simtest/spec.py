"""Test cases: configs/tests/<name>.yaml — one reproducible, scored question.

    name: crossing_yield
    title: Walker crosses the aisle mouth — yield and arrive
    scenario: moving_obstacles          # configs/scenarios/ — how the stack runs
    overrides: {world: person_crossing}  # only keys that scenario lists under overrides:
    warmup_s: 5                         # sim-s between "stack ready" and t0
    goals:                              # Nav2 goals the probe sends, per robot in order
      - robot: robot_0
        pose: [-8.0, 3.0, -1.57]        # or waypoint: shelf_a (the saved map's own)
        at_s: 0                         # NO EARLIER than this (s after t0); default:
                                        # as soon as this robot's previous goal ends
        timeout_s: 120                  # cancelled + scored `timeout` after this
    tasks:                              # optional task_manager deliveries
      - {robot: robot_0, pickup: shelf_a, dropoff: zone_a, at_s: 10}
      - robot: robot_0                  # or a PACKAGE task (simtest/world.py `packages:`)
        package: pkg_0                  # must exist in the run's world
        pickup: dock                    # dock/here = no Nav2 leg, the pick controller docks;
                                        # or a waypoint NAME, or a pose [x, y, yaw] to drive to
        dropoff: dock                   # same, for the place leg
        place: {shift: [-0.12, 0]}      # where the box comes to rest: shifted from where it
                                        # started, or [x, y] / [x, y, yaw] (z = what is under it)
    stop:
      sim_s: 180                        # hard cap, sim seconds after t0
      until: [goals_done]               # goals_done | tasks_done | explorer_done
      settle_s: 3                       # keep scoring this long after `until` is met
    metrics:                            # simtest/metrics — name, params, pass criteria
      - metric: clearance
        pass: {contacts: {eq: 0}}
    repeats: 3
    pass_rate: 1.0                      # fraction of repeats (per variant) that must pass
    variants:                           # optional: the same test under other settings
      - {label: head_on, set: {overrides.world: person_head_on}}
    record: [dyn]                       # extra event streams to keep (simtest/events.py)

The three layers stay separate on purpose: a world is WHAT is in the
warehouse, a scenario is HOW the stack runs (and is what the dashboard
launches by hand for a live demo), a test is WHAT IS ASKED and HOW IT IS
SCORED. A test can only change what its scenario already lets the dashboard
change (`overrides:`), so nothing here widens what can reach a shell —
session.py's RUN_FLAGS allowlist stays the single gate.

t0 is when the probe restarts the world clock (simtest/world.py "ACTOR
TIME"); every `at_s`, `sim_s` and event time is measured from it.
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
import sys
from pathlib import Path

import yaml

from . import clip as clip_lib
from . import magnet as magnet_lib
from . import metrics as metrics_lib
from . import plain
from . import robots as robots_lib
from . import world as world_lib

REPO_ROOT = Path(__file__).resolve().parent.parent
TESTS_DIR = Path(os.environ.get("SORTBOTS_TESTS_DIR") or REPO_ROOT / "configs" / "tests")
RESULTS_DIR = Path(os.environ.get("SORTBOTS_TEST_RESULTS") or REPO_ROOT / "data" / "simtests")

NAME_RX = world_lib.NAME_RX
UNTIL = ("goals_done", "tasks_done", "explorer_done")
MAX_SIM_S = 3600.0
MAX_REPEATS = 50
MAX_VARIANTS = 20
DEFAULT_SECTION = "Other"   # the heading a test with no `section:` sits under in the Tests tab
TOP_KEYS = {"name", "title", "section", "parked", "description", "scenario", "overrides", "warmup_s", "goals",
            "tasks", "stop", "metrics", "repeats", "pass_rate", "variants", "record", "clip_view"}
# What a variant may change. Not `scenario` or `metrics`: a variant is the
# same question asked under different conditions, and changing the scoring
# would make the variants' rows in one report incomparable.
VARIANT_KEYS_RX = re.compile(r"^(overrides\.[a-z_]+|stop\.(sim_s|settle_s)|warmup_s)$")


class SpecError(ValueError):
    pass


def _session():
    """webui/session.py — ROS-free by design, and the owner of the scenario
    allowlist. Imported lazily so simtest stays importable from Isaac's venv."""
    sys.path.insert(0, str(REPO_ROOT / "webui"))
    import session  # noqa: E402

    return session


def _map_name(s, run: dict) -> str | None:
    """The library map a run loads, or None (fresh map, or a working DB)."""
    m = run.get("map")
    if not m:
        return None
    return m if s.maps_lib.NAME_RX.match(str(m)) else s.maps_lib.map_name_for_path(m)


def _named_waypoints(run: dict) -> dict[str, dict] | None:
    """Named waypoints a goal or task may use: the saved map's own
    maps/<name>/waypoints.json, which the session restores into the working
    set before launch (run["waypoints"] == "map", the default) and which
    task_manager then resolves by name. None when the run can't have a fixed
    set — a fresh map, or a policy of keep/none — because the dashboard's
    working set (data/nav_waypoints.json) is live operator state, and a test
    that depended on it would mean something different on every machine.

    Replaced configs/waypoints.yaml `stations` (retired on main 2026-10-15)."""
    s = _session()
    name = _map_name(s, run)
    if not name or run.get("waypoints", "map") != "map":
        return None
    f = s.maps_lib.resolve_dir(name, must_exist=True) / s.maps_lib.MAP_WAYPOINTS_NAME
    try:
        raw = json.loads(f.read_text()).get("waypoints", []) if f.is_file() else []
    except (ValueError, AttributeError) as e:
        raise SpecError(f"map {name!r} waypoints: {f.name} is not a JSON object ({e})") from None
    try:
        points = s.maps_lib.validate_waypoints(raw)
    except s.maps_lib.MapError as e:
        raise SpecError(f"map {name!r} waypoints: {e}") from None
    return {w["name"]: w for w in points}


def _waypoint(named: dict | None, name, where: str) -> dict:
    if named is None:
        raise SpecError(f"{where}: named waypoints need a saved map that carries them "
                        "(scenario map: <name>, waypoints: map) — or give a pose")
    if name not in named:
        raise SpecError(f"{where}: {name!r} is not one of the map's waypoints "
                        f"({', '.join(sorted(named)) or 'it has none'})")
    return named[name]


def _num(v, what, lo, hi) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not lo <= v <= hi:
        raise SpecError(f"{what}: expected a number in [{lo}, {hi}], got {v!r}")
    return float(v)


def _set_dotted(d: dict, dotted: str, value) -> None:
    keys = dotted.split(".")
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = value


# ---------------------------------------------------------------------------
# validation
# ---------------------------------------------------------------------------

def _resolve_run(raw: dict) -> tuple[dict, dict]:
    """(scenario, run) after overrides, through session.py's own allowlist."""
    s = _session()
    try:
        scen = s.get_scenario(str(raw.get("scenario")))
    except s.ScenarioError as e:
        raise SpecError(f"scenario: {e}") from None
    if scen["status"] != "ready":
        raise SpecError(f"scenario {scen['name']!r} is {scen['status']!r}: "
                        f"{scen.get('error', 'not runnable')}")
    if scen["platform"] != "sim":
        raise SpecError(f"scenario {scen['name']!r} is platform {scen['platform']!r}; "
                        "tests run in the sim")
    overrides = raw.get("overrides") or {}
    if not isinstance(overrides, dict):
        raise SpecError("overrides: expected a mapping of scenario run keys")
    try:
        run = s.apply_overrides(scen, overrides)
    except s.ScenarioError as e:
        raise SpecError(f"overrides: {e}") from None
    _check_map(s, run)
    return scen, run


def _check_map(s, run: dict) -> None:
    """A saved map must be present and loadable NOW, not fail minutes into a
    run: the scenario allowlist only checks a map name's shape, and a clone
    without git-lfs (or a branch without that map) has a pointer or nothing."""
    name = _map_name(s, run)
    if not name:
        return  # fresh map, or a working-DB path outside the library: run_demo.sh owns that
    try:
        state = s.maps_lib.read_manifest(name).get("db_state")
    except s.maps_lib.MapError as e:
        raise SpecError(f"map {name!r}: {e}") from None
    if state != "complete":
        hint = " — run `git lfs pull`" if state == "pointer" else ""
        raise SpecError(f"map {name!r} can't be loaded: pose graph is {state}{hint}")


def robots_for(run: dict) -> list[str]:
    if run.get("robot_ids"):
        return [r for r in str(run["robot_ids"]).split(",") if r]
    return robots_lib.roster()[: int(run.get("robots") or 1)]


def _goals(raw, robots: list[str], named: dict | None) -> list[dict]:
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise SpecError("goals: expected a list")
    out = []
    for i, g in enumerate(raw):
        w = f"goals[{i}]"
        if not isinstance(g, dict):
            raise SpecError(f"{w}: expected a mapping")
        unknown = set(g) - {"robot", "pose", "waypoint", "at_s", "timeout_s"}
        if unknown:
            raise SpecError(f"{w}: unknown key(s) {sorted(unknown)}")
        if g.get("robot") not in robots:
            raise SpecError(f"{w}.robot: {g.get('robot')!r} is not in this run ({robots})")
        if ("pose" in g) == ("waypoint" in g):
            raise SpecError(f"{w}: give exactly one of pose: [x, y, yaw] or waypoint: NAME")
        if "waypoint" in g:
            p = _waypoint(named, g["waypoint"], f"{w}.waypoint")
            pose = [p["x"], p["y"], p["yaw"]]
        else:
            p = g["pose"]
            if not isinstance(p, list) or len(p) not in (2, 3):
                raise SpecError(f"{w}.pose: expected [x, y] or [x, y, yaw]")
            pose = [_num(p[0], f"{w}.pose[0]", -200, 200), _num(p[1], f"{w}.pose[1]", -200, 200),
                    _num(p[2], f"{w}.pose[2]", -2 * math.pi, 2 * math.pi) if len(p) == 3
                    else 0.0]
        out.append({"id": f"g{i}", "robot": g["robot"], "pose": pose,
                    "waypoint": g.get("waypoint"),
                    "at_s": _num(g.get("at_s", 0.0), f"{w}.at_s", 0, MAX_SIM_S),
                    "timeout_s": _num(g.get("timeout_s", 300.0), f"{w}.timeout_s",
                                      1, MAX_SIM_S)})
    return out


def _leg(value, w: str, named: dict | None) -> dict | None:
    """A package task's pickup/dropoff: None (no Nav2 leg: `dock`/`here`, the pick
    controller drives itself to the package), a pose to drive to, or a saved
    waypoint's pose. Always a plain dict, so the dispatch needs no map to resolve it."""
    if value in (None, "dock", "here"):
        return None
    if isinstance(value, list):
        if len(value) != 3:
            raise SpecError(f"{w}: a pose is [x, y, yaw]")
        return {"name": "pose", "x": _num(value[0], f"{w}[0]", -200, 200),
                "y": _num(value[1], f"{w}[1]", -200, 200),
                "yaw": _num(value[2], f"{w}[2]", -2 * math.pi, 2 * math.pi)}
    if isinstance(value, str):
        p = _waypoint(named, value, w)
        return {"name": value, "x": float(p["x"]), "y": float(p["y"]), "yaw": float(p["yaw"])}
    raise SpecError(f"{w}: expected dock | here | a waypoint name | [x, y, yaw]")


def _place(value, w: str, world: dict, pkg: dict) -> dict:
    """Where a package has to come to rest: {x, y, z, yaw, support}. z is whatever is
    under that spot (a deck's top, or the floor), and the spot has to hold the box:
    a place that hangs off its deck is a mis-written test, not a hard one."""
    x0, y0, yaw0 = pkg["pose"]
    if isinstance(value, dict) and set(value) == {"shift"}:
        s = value["shift"]
        if not isinstance(s, list) or len(s) != 2:
            raise SpecError(f"{w}.shift: expected [dx, dy]")
        x, y, yaw = (x0 + _num(s[0], f"{w}.shift[0]", -20, 20),
                     y0 + _num(s[1], f"{w}.shift[1]", -20, 20), yaw0)
    elif isinstance(value, list) and len(value) in (2, 3):
        x, y = _num(value[0], f"{w}[0]", -200, 200), _num(value[1], f"{w}[1]", -200, 200)
        yaw = _num(value[2], f"{w}[2]", -2 * math.pi, 2 * math.pi) if len(value) == 3 else yaw0
    else:
        raise SpecError(f"{w}: expected {{shift: [dx, dy]}} or [x, y] or [x, y, yaw]")
    z = magnet_lib.support_top_z(world, x, y)
    virtual = {"id": pkg["id"], "size": pkg["size"], "pose": (x, y, yaw), "z": z}
    try:
        under = world_lib.support_for({"props": world["props"]}, virtual)
    except world_lib.WorldError as e:
        raise SpecError(f"{w}: {e}") from None
    return {"x": round(x, 4), "y": round(y, 4), "z": z, "yaw": round(yaw, 4),
            "support": under["id"] if under else "floor"}


TASK_KEYS = {"robot", "pickup", "dropoff", "at_s", "package", "place", "find"}


def _tasks(raw, robots: list[str], named: dict | None, world: dict | None = None) -> list[dict]:
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise SpecError("tasks: expected a list")
    out = []
    for i, t in enumerate(raw):
        w = f"tasks[{i}]"
        if not isinstance(t, dict) or set(t) - TASK_KEYS:
            raise SpecError(f"{w}: expected {{robot, pickup, dropoff, at_s, package?, place?, find?}}")
        if t.get("robot") not in robots:
            raise SpecError(f"{w}.robot: {t.get('robot')!r} is not in this run ({robots})")
        at_s = _num(t.get("at_s", 0.0), f"{w}.at_s", 0, MAX_SIM_S)
        if "package" not in t:
            if "place" in t:
                raise SpecError(f"{w}.place: only a package task has a place")
            # task_manager takes waypoint names; any waypoint can be either end.
            for key in ("pickup", "dropoff"):
                _waypoint(named, t.get(key), f"{w}.{key}")
            out.append({"id": f"t{i}", "robot": t["robot"], "pickup": t["pickup"],
                        "dropoff": t["dropoff"], "package": None, "place": None, "at_s": at_s})
            continue
        pid = t["package"]
        pkg = next((p for p in (world or {}).get("packages", []) if p["id"] == pid), None)
        if pkg is None:
            have = [p["id"] for p in (world or {}).get("packages", [])]
            raise SpecError(f"{w}.package: {pid!r} is not in this run's world "
                            f"({'it has ' + ', '.join(have) if have else 'the world has no packages'})")
        if t.get("find", "geometry") != "geometry":
            raise SpecError(f"{w}.find: the only way to find a package is `geometry`")
        if "place" not in t:
            raise SpecError(f"{w}.place: a package task says where the box comes to rest, "
                            "or `hold` to keep it on the magnet")
        out.append({"id": f"t{i}", "robot": t["robot"], "package": pid,
                    "pickup": _leg(t.get("pickup", "dock"), f"{w}.pickup", named),
                    "dropoff": _leg(t.get("dropoff", "dock"), f"{w}.dropoff", named),
                    # `hold`: a pick-only task, done once the box is on the magnet
                    "place": None if t["place"] == "hold"
                    else _place(t["place"], f"{w}.place", world, pkg),
                    # What a work order says about the package, so the pick controller can
                    # tell it from the other plates in view: its size, which face carries
                    # the magnet, and roughly where it is (the shelf slot, not its pose).
                    "size": list(pkg["size"]), "face": pkg["magnet_face"], "marker": pkg["marker"],
                    # `find: geometry` leaves that out: the robot finds it from depth alone
                    "at": None if t.get("find") == "geometry"
                    else {"x": pkg["pose"][0], "y": pkg["pose"][1]}, "at_s": at_s})
    return out


def _stop(raw, goals, tasks, explore: bool) -> dict:
    if not isinstance(raw, dict) or set(raw) - {"sim_s", "until", "settle_s"}:
        raise SpecError("stop: expected {sim_s, until?, settle_s?}")
    until = raw.get("until") or []
    if not isinstance(until, list) or set(until) - set(UNTIL):
        raise SpecError(f"stop.until: expected a list from {list(UNTIL)}")
    if "goals_done" in until and not goals:
        raise SpecError("stop.until: goals_done needs at least one goal")
    if "tasks_done" in until and not tasks:
        raise SpecError("stop.until: tasks_done needs at least one task")
    if "explorer_done" in until and not explore:
        raise SpecError("stop.until: explorer_done needs a scenario that explores")
    return {"sim_s": _num(raw.get("sim_s"), "stop.sim_s", 1, MAX_SIM_S),
            "until": list(until),
            "settle_s": _num(raw.get("settle_s", 0.0), "stop.settle_s", 0, 600)}


def _resolve_one(raw: dict) -> dict:
    """Validate one variant (or the base) end to end, including metric context."""
    scen, run = _resolve_run(raw)
    robots = robots_for(run)
    named = _named_waypoints(run) if raw.get("goals") or raw.get("tasks") else None
    world = world_lib.load(run["world"]) if run.get("world") else None
    goals = _goals(raw.get("goals"), robots, named)
    tasks = _tasks(raw.get("tasks"), robots, named, world)
    stop = _stop(raw.get("stop"), goals, tasks, bool(run.get("explore")))
    try:
        entries = metrics_lib.validate_list(raw.get("metrics"))
    except metrics_lib.MetricError as e:
        raise SpecError(str(e)) from None
    resolved = {
        "scenario": scen["name"], "overrides": dict(raw.get("overrides") or {}),
        "run": run, "robots": robots, "world": world, "goals": goals, "tasks": tasks,
        "stop": stop, "metrics": entries,
        "warmup_s": _num(raw.get("warmup_s", 5.0), "warmup_s", 0, 600),
        "clip_view": _clip_view(raw.get("clip_view")),
    }
    try:
        metrics_lib.MetricSet(entries, context(resolved))  # check_context() per metric
    except metrics_lib.MetricError as e:
        raise SpecError(str(e)) from None
    return resolved


def _clip_view(raw) -> dict | None:
    """A fixed camera for this test's Tests-tab clip (simtest/clip.py), when riding along
    with robot_0 would miss what the test is about — e.g. a second robot crossing its path.
    Same shape as a world's `view:`, or {chase: [back, up, ahead]} (metres): a camera
    that rides `back` behind and `up` above the test's first robot, looking `ahead` of
    it, for a clip that is about what that robot meets."""
    if isinstance(raw, dict) and set(raw) == {"chase"}:
        c = raw["chase"]
        if not (isinstance(c, (list, tuple)) and len(c) == 3
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in c)
                and 0.3 <= c[0] <= 10 and 0.3 <= c[1] <= 10 and 0 <= c[2] <= 10):
            raise SpecError("clip_view.chase: expected [back, up, ahead] in metres "
                            "(back and up 0.3..10, ahead 0..10)")
        return {"chase": [float(v) for v in c]}
    try:
        return world_lib._validate_view(raw)
    except world_lib.WorldError as e:
        raise SpecError(str(e).replace("view", "clip_view", 1)) from None


def validate(raw, *, stem: str | None = None) -> dict:
    """A test-case mapping -> {name, title, ..., variants: [(label, resolved)]}."""
    if not isinstance(raw, dict):
        raise SpecError("test file must contain a YAML mapping")
    unknown = set(raw) - TOP_KEYS
    if unknown:
        raise SpecError(f"unknown key(s) {sorted(unknown)} (allowed: {sorted(TOP_KEYS)})")
    name = raw.get("name")
    if not isinstance(name, str) or not NAME_RX.match(name):
        raise SpecError(f"name: must match {NAME_RX.pattern}")
    if stem is not None and name != stem:
        raise SpecError(f"name: {name!r} must equal the filename stem {stem!r}")
    reps = raw.get("repeats", 1)
    if isinstance(reps, bool) or not isinstance(reps, int) or not 1 <= reps <= MAX_REPEATS:
        raise SpecError(f"repeats: integer 1..{MAX_REPEATS}")
    pass_rate = _num(raw.get("pass_rate", 1.0), "pass_rate", 0.0, 1.0)
    record = raw.get("record") or []
    from .events import STREAMS
    if not isinstance(record, list) or set(record) - set(STREAMS):
        raise SpecError(f"record: expected stream names from {sorted(STREAMS)}")

    named = raw.get("variants") or []
    if not isinstance(named, list) or len(named) > MAX_VARIANTS:
        raise SpecError(f"variants: a list of at most {MAX_VARIANTS} {{label, set}}")
    variants, labels = [], set()
    if not named:
        variants.append(("base", _resolve_one(raw)))
    for i, v in enumerate(named):
        w = f"variants[{i}]"
        if not isinstance(v, dict) or set(v) - {"label", "set"} or \
                not isinstance(v.get("label"), str) or not isinstance(v.get("set") or {}, dict):
            raise SpecError(f"{w}: expected {{label: str, set: {{dotted.key: value}}}}")
        if v["label"] in labels or not re.match(r"^[A-Za-z0-9_.=-]{1,40}$", v["label"]):
            raise SpecError(f"{w}.label: must be unique, 1-40 of [A-Za-z0-9_.=-]")
        labels.add(v["label"])
        body = copy.deepcopy({k: raw[k] for k in raw if k != "variants"})
        for key, value in (v.get("set") or {}).items():
            if not VARIANT_KEYS_RX.match(key):
                raise SpecError(f"{w}.set.{key}: variants may set overrides.<key>, "
                                "stop.sim_s, stop.settle_s or warmup_s")
            _set_dotted(body, key, value)
        try:
            variants.append((v["label"], _resolve_one(body)))
        except SpecError as e:
            raise SpecError(f"variant {v['label']!r}: {e}") from None

    return {"name": name, "title": str(raw.get("title") or name),
            "section": str(raw.get("section") or DEFAULT_SECTION),
            "parked": raw.get("parked") is True,
            "description": str(raw.get("description") or "").strip(),
            "repeats": reps, "pass_rate": pass_rate, "record": list(record),
            "variants": variants}


def context(resolved: dict) -> metrics_lib.Context:
    return metrics_lib.Context(
        robots=resolved["robots"], world=resolved["world"],
        footprint=robots_lib.footprint_points(), camera_hfov_rad=robots_lib.camera_hfov_rad(),
        goals=resolved["goals"], tasks=resolved["tasks"])


def streams_for(test: dict, resolved: dict) -> set[str]:
    """What the probe must subscribe to and record for one variant."""
    from .events import ALWAYS_RECORDED

    need = metrics_lib.MetricSet(resolved["metrics"], context(resolved)).streams()
    return set(ALWAYS_RECORDED) | need | set(test["record"])


# ---------------------------------------------------------------------------
# files
# ---------------------------------------------------------------------------

def path_for(name: str) -> Path:
    if not isinstance(name, str) or not NAME_RX.match(name):
        raise SpecError(f"test name {name!r} must match {NAME_RX.pattern}")
    return TESTS_DIR / f"{name}.yaml"


def load_raw(name: str) -> dict:
    p = path_for(name)
    try:
        return yaml.safe_load(p.read_text())
    except FileNotFoundError:
        raise SpecError(f"no test named {name!r} (looked for {p})") from None
    except yaml.YAMLError as e:
        raise SpecError(f"{p.name}: {e}") from None


def load(name: str, sets: list[tuple[str, object]] = ()) -> dict:
    raw = load_raw(name)
    for key, value in sets:
        _set_dotted(raw, key, value)
    t = validate(raw, stem=name)
    t["raw"] = raw
    return t


def _filing_of(path: Path) -> tuple[str, bool]:
    """A test's (section, parked) even when it doesn't validate: one that only lacks its
    saved map on this machine still belongs under its heading, not under Other."""
    try:
        raw = yaml.safe_load(path.read_text()) or {}
        return str(raw.get("section") or DEFAULT_SECTION), raw.get("parked") is True
    except (OSError, yaml.YAMLError, AttributeError):
        return DEFAULT_SECTION, False


def _passes_when(entries: list[dict]) -> list[str]:
    """Every pass criterion in words; one with no sentence yet shows as the raw check."""
    return [plain.sentence(e, v, op, th)
            or f"{e['id']} {v} {metrics_lib.OP_TEXT[op]} {th}".replace("_", " ")
            for e in entries for v, op, th in e["pass"]]


def _clip_of(name: str) -> tuple[str | None, str | None]:
    """(URL under webui/, kind) of its Tests-tab GIF (simtest/clip.py): "pass" for one cut
    from a passing run, "preview" for one that only shows what the test sets up, (None,
    None) for neither. A passing clip wins."""
    for kind, path in (("pass", clip_lib.media_path(name)), ("preview", clip_lib.preview_path(name))):
        if path.exists():
            return f"{path.parent.name}/{path.name}", kind
    return None, None


def list_tests() -> list[dict]:
    """Every configs/tests/*.yaml; invalid ones kept and explained."""
    out = []
    for p in sorted(TESTS_DIR.glob("*.yaml")):
        try:
            t = load(p.stem)
            base = t["variants"][0][1]
            out.append({
                "name": t["name"], "title": t["title"], "section": t["section"], "parked": t["parked"],
                "description": t["description"],
                "status": "ready", "scenario": base["scenario"],
                "world": base["run"].get("world"), "robots": base["robots"],
                "variants": [label for label, _ in t["variants"]],
                "repeats": t["repeats"], "runs": len(t["variants"]) * t["repeats"],
                "sim_s": base["stop"]["sim_s"],
                "passes_when": _passes_when(base["metrics"]),
                "clip": _clip_of(t["name"])[0], "clip_kind": _clip_of(t["name"])[1],
                "metrics": [{"id": e["id"], "metric": e["metric"],
                             "criteria": [f"{v} {metrics_lib.OP_TEXT[op]} {th}"
                                          for v, op, th in e["pass"]]}
                            for e in base["metrics"]],
            })
        except SpecError as e:
            section, parked = _filing_of(p)
            out.append({"name": p.stem, "title": p.stem, "section": section, "parked": parked,
                        "description": "", "status": "invalid", "error": str(e),
                        # Its clip was cut on a machine where it does run (a test is
                        # most often invalid for a map this checkout doesn't have):
                        # the Tests tab's gallery still shows it.
                        "clip": _clip_of(p.stem)[0], "clip_kind": _clip_of(p.stem)[1]})
    return out


def listed_tests() -> list[dict]:
    """What the Tests tab offers. A `parked: true` test stays valid and runnable from
    scripts/simtest.py, and the offline tests keep checking it; it just isn't on the list."""
    return [t for t in list_tests() if not t["parked"]]
