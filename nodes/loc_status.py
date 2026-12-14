"""Is the robot localized in its saved map? The operator card's colour chip.

RTAB-Map's /<id>/info says so only for an instant: loop_closure_id or
proximity_detection_id is non-zero on the one update that matched the map
(nodes/map_handoff.py has the same rule). The page can't watch that itself: a
throttled rosbridge subscription drops exactly that update, and an unthrottled one
moves ~15 kB per update per page. So the robot keeps the verdict and repeats it on
/<id>/loc_status (std_msgs/String JSON) every couple of seconds:

    {"state": "not_localized" | "localized" | "drifting" | "mapping" | "no_slam",
     "since_m": 0.9, "ago_s": 12.0, "set": true}

"set": the pose came from the operator (Set pose -> /<id>/initialpose), not a match. The
operator vouches for it, so it counts as localized and a held task starts; the next real
match drops the flag. Without it a set pose never released a task: RTAB-Map took the pose
but in a changed scene (people, chairs) no nearby view cleared 25 inliers (2026-12-08).

`since_m` is RTAB-Map's own Loop/Distance_since_last_loc/m: how far the robot has
dead-reckoned since the last match. It is counted from the start too, so it can't
tell "never matched" from "just matched": the latch here can.

Mapping vs localizing comes from rtabmap's Mem/IncrementalMemory (false =
localizing on a saved map): in a mapping run nothing is "not localized".
Pure logic, no rclpy: task_manager feeds it.
"""
from __future__ import annotations

# Dead reckoning since the last match beyond this reads amber, not green: past ~1.5 m
# the visual-odometry drift is the size of the 0.3 m goal tolerance (seh3040, 2026-12-07,
# matches came every 0.5-1 m while driving in view of the mapped tables).
DRIFT_M = 1.5
# No /info for this long: RTAB-Map isn't running (or is saving), so no verdict.
INFO_TTL_S = 10.0
DIST_KEY = "Loop/Distance_since_last_loc/m"


def incremental_from_param(value) -> bool | None:
    """Mem/IncrementalMemory as rtabmap declares it: a string "true"/"false"."""
    if isinstance(value, bool):
        return value
    if isinstance(value, str) and value.strip().lower() in ("true", "false"):
        return value.strip().lower() == "true"
    return None


class LocTracker:
    def __init__(self) -> None:
        self.incremental: bool | None = None  # None = not read yet
        self.info_at: float | None = None
        self.matched_at: float | None = None
        self.since_m: float | None = None
        # Latched once rtabmap says it localizes in a saved map (incremental False): a manip-mode
        # pause resets `incremental`, and a task held for the first match must stay held.
        self.saw_localizing = False
        # A pose the operator set: since_m is counted from RTAB-Map's distance at that moment
        # (it isn't known to reset it for an initialpose). None once a real match comes.
        self.set_base_m: float | None = None

    def on_info(self, loop_id: int, prox_id: int, stats: dict, now: float) -> None:
        self.info_at = now
        if loop_id > 0 or prox_id > 0:
            self.matched_at = now
            self.set_base_m = None
        d = stats.get(DIST_KEY)
        if isinstance(d, (int, float)):
            self.since_m = float(d)
            if self.set_base_m is not None and self.since_m < self.set_base_m:
                self.set_base_m = 0.0     # RTAB-Map did reset its count: it starts at the set pose

    def on_set_pose(self, now: float) -> None:
        """The operator said where the robot is (Set pose). Localized from here, flagged."""
        self.matched_at = now
        self.set_base_m = self.since_m or 0.0

    def wants_home(self) -> bool:
        """A localize run with no match and no set pose yet: the moment to assume the robot
        was started on the map's Home waypoint (task_manager._home_start). Once anything has
        placed it, a match or the operator, Home is never applied over that."""
        return self.saw_localizing and self.matched_at is None and self.set_base_m is None

    def waits_for_match(self) -> bool:
        """A localize run that hasn't matched the saved map yet: task_manager starts no task.
        One started anyway drove to where the robot THOUGHT B was, 0.8 m and 51 deg off the
        table it should unload onto (2026-12-07)."""
        return self.saw_localizing and self.matched_at is None

    def waits_for_match(self) -> bool:
        """A localize run that hasn't matched the saved map yet: task_manager starts no task.
        One started anyway drove to where the robot THOUGHT B was, 0.8 m and 51 deg off the
        table it should unload onto (2026-12-07)."""
        return self.saw_localizing and self.matched_at is None

    def status(self, now: float) -> dict:
        if self.info_at is None or now - self.info_at > INFO_TTL_S:
            return {"state": "no_slam"}
        if self.incremental is True:
            return {"state": "mapping"}
        if self.matched_at is None:
            return {"state": "not_localized"}
        out = {"ago_s": round(now - self.matched_at, 1)}
        since = None if self.since_m is None else max(0.0, self.since_m - (self.set_base_m or 0.0))
        if since is not None:
            out["since_m"] = round(since, 2)
        if self.set_base_m is not None:
            out["set"] = True
        out["state"] = "drifting" if (since or 0.0) > DRIFT_M else "localized"
        return out
