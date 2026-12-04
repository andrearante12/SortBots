"""serve.py's /api/snapshot: the camera tiles' one road to web_video_server.

ros-jazzy-web-video-server 3.1.0 deadlocks for good with ~4 /snapshot requests
in flight at once (diagnosed live on the Jetson 2026-11-28): every thread parks
in a futex wait, DDS goes idle, every later request hangs, and the camera topics
keep publishing at 15 Hz the whole time. Two at once ran 36 rounds clean; four
wedged it on round 3. The operator view polled /snapshot per feed every 400 ms
straight from the browser, so Split mode in two tabs (or two clients) was four
in flight, and the server wedged within a second of every watchdog restart (a
~34 s cycle, 58k web_video_server logs in ~/.ros/log).

So every browser now asks serve.py, and this keeps what reaches web_video_server
bounded no matter how many tabs are open:
  - at most ONE upstream request per topic: a request that arrives while one is
    in flight waits for it and gets the same answer (success or failure);
  - a short cache (TTL_S) so tabs polling the same topic share one fetch;
  - at most MAX_UPSTREAM requests in flight across all topics, under the four
    that wedged it (two robots in Split is four topics on its own).

Every upstream request carries qos_profile=sensor_data: a RELIABLE subscription
from web_video_server back-pressures Isaac's image writers until they die at
sim-t ~100-140 s (CLAUDE.md).
"""
from __future__ import annotations

import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

# Shared by every tab: long enough that N tabs polling every 400 ms mostly hit
# the cache, short enough that the picture doesn't visibly lag a lone tab.
TTL_S = 0.2
# Under the ~4 concurrent that deadlocked 3.1.0; 2 was measured clean (36 rounds).
MAX_UPSTREAM = 2
# A fresh subscription takes ~5 s for its first frame on a loaded Jetson (load
# ~15); a tighter timeout would fail a server that is merely slow.
TIMEOUT_S = 12.0
# The topic goes into the upstream query string, and the route is reachable
# from the public internet (Funnel), so only plain ROS names get through.
TOPIC_RE = re.compile(r"^(/[A-Za-z_][A-Za-z0-9_]*)+$")
# Entries are per topic; this bounds the table against a caller spraying names.
MAX_ENTRIES = 64


# No proxy handler: web_video_server is on this machine, and an http_proxy in the
# environment would otherwise route localhost through it.
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _urllib_fetch(url: str, timeout: float) -> bytes:
    with _OPENER.open(url, timeout=timeout) as r:
        return r.read()


class _Entry:
    __slots__ = ("jpeg", "at", "busy", "gen", "last")

    def __init__(self):
        self.jpeg: bytes | None = None  # last good frame
        self.at = 0.0                   # when it was fetched (clock())
        self.busy = False               # an upstream request is in flight
        self.gen = 0                    # bumped when that request finishes
        self.last: bytes | None = None  # what it returned (None = failed)


class SnapshotProxy:
    def __init__(self, base: str = "http://127.0.0.1:8080", ttl: float = TTL_S,
                 max_upstream: int = MAX_UPSTREAM, timeout: float = TIMEOUT_S,
                 fetch=_urllib_fetch, clock=time.monotonic):
        self.base = base.rstrip("/")
        self.ttl = ttl
        self.timeout = timeout
        self._fetch = fetch
        self._clock = clock
        self._cond = threading.Condition()
        self._entries: dict[str, _Entry] = {}
        self._upstream = threading.BoundedSemaphore(max_upstream)

    @staticmethod
    def valid_topic(topic: str) -> bool:
        return bool(TOPIC_RE.match(topic or ""))

    def url_for(self, topic: str) -> str:
        # safe="/": web_video_server 3.1.0 drops the connection (empty reply, no status) on a
        # topic whose slashes arrive as %2F, so every proxied snapshot failed in ~3 ms with a 502
        # (found 2026-12-04 on the support robot's camera). TOPIC_RE already limits the topic to
        # plain ROS names, so nothing else in it needs escaping.
        q = urllib.parse.urlencode({"topic": topic, "qos_profile": "sensor_data"}, safe="/")
        return f"{self.base}/snapshot?{q}"

    def get(self, topic: str) -> bytes | None:
        """A JPEG of `topic` no older than the TTL, or None if upstream failed."""
        with self._cond:
            e = self._entry(topic)
            if e.jpeg is not None and self._clock() - e.at < self.ttl:
                return e.jpeg
            if e.busy:
                # Ride along on the request already in flight rather than queue
                # another one behind it: that queue is what wedges the server.
                gen = e.gen
                deadline = self._clock() + 2 * self.timeout + 1
                while e.gen == gen:
                    left = deadline - self._clock()
                    if left <= 0:
                        return None
                    self._cond.wait(left)
                return e.last
            e.busy = True
        jpeg = None
        try:
            # Bounded so a stuck semaphore can't hold a browser request forever.
            if self._upstream.acquire(timeout=self.timeout):
                try:
                    jpeg = self._fetch(self.url_for(topic), self.timeout) or None
                finally:
                    self._upstream.release()
        except (urllib.error.URLError, OSError, ValueError):
            jpeg = None
        finally:
            with self._cond:
                if jpeg is not None:
                    e.jpeg, e.at = jpeg, self._clock()
                e.last = jpeg
                e.busy = False
                e.gen += 1
                self._cond.notify_all()
        return jpeg

    def _entry(self, topic: str) -> _Entry:
        e = self._entries.get(topic)
        if e is None:
            if len(self._entries) >= MAX_ENTRIES:
                for k in [k for k, v in self._entries.items() if not v.busy]:
                    del self._entries[k]
            e = self._entries[topic] = _Entry()
        return e
