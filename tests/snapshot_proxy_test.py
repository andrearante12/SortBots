"""webui/snapshot_proxy.py, serve.py's /api/snapshot: however many tabs poll, what reaches
web_video_server stays at one request per topic and MAX_UPSTREAM overall. 3.1.0 deadlocks
for good with ~4 /snapshot requests in flight (Jetson, 2026-11-28), so these are the
properties that keep the camera tiles alive. Fake upstreams only, no ROS."""
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "webui"))
import serve  # noqa: E402
from snapshot_proxy import SnapshotProxy  # noqa: E402

TOPIC = "/robot_0/camera/rgb"


class FakeUpstream:
    """A fetch() that counts calls and the most in flight at once, and holds each
    request until `gate` is set (so callers pile up behind it)."""

    def __init__(self, delay=0.0, fail=False):
        self.calls, self.urls = 0, []
        self.inflight = self.peak = 0
        self.delay, self.fail = delay, fail
        self.gate = threading.Event()
        self.gate.set()
        self.lock = threading.Lock()

    def __call__(self, url, timeout):
        with self.lock:
            self.calls += 1
            self.urls.append(url)
            self.inflight += 1
            self.peak = max(self.peak, self.inflight)
        try:
            self.gate.wait(5)
            time.sleep(self.delay)
            if self.fail:
                raise urllib.error.URLError("refused")
            return b"jpeg:" + parse_qs(urlsplit(url).query)["topic"][0].encode()
        finally:
            with self.lock:
                self.inflight -= 1


def _hammer(proxy, topics, n):
    out, ts = [], []
    for t in topics:
        for _ in range(n):
            th = threading.Thread(target=lambda t=t: out.append((t, proxy.get(t))))
            th.start()
            ts.append(th)
    return out, ts


def test_concurrent_requests_for_one_topic_share_one_upstream_fetch():
    up = FakeUpstream()
    up.gate.clear()
    proxy = SnapshotProxy(fetch=up)
    out, ts = _hammer(proxy, [TOPIC], 8)
    time.sleep(0.2)  # let all eight arrive while the first is held upstream
    up.gate.set()
    for th in ts:
        th.join(5)
    assert up.calls == 1
    assert [j for _, j in out] == [b"jpeg:" + TOPIC.encode()] * 8


def test_cache_serves_within_ttl_and_refetches_after():
    now = [100.0]
    up = FakeUpstream()
    proxy = SnapshotProxy(fetch=up, ttl=0.2, clock=lambda: now[0])
    assert proxy.get(TOPIC)
    now[0] += 0.1
    assert proxy.get(TOPIC)
    assert up.calls == 1
    now[0] += 0.2
    assert proxy.get(TOPIC)
    assert up.calls == 2


def test_upstream_concurrency_is_capped_across_topics():
    # Two robots in Split, four tabs each: 16 browser requests over four topics. That
    # was four in flight upstream at least, which is what wedged 3.1.0.
    up = FakeUpstream(delay=0.1)
    proxy = SnapshotProxy(fetch=up, max_upstream=2)
    topics = [f"/robot_{i}/camera/{f}" for i in (0, 1) for f in ("rgb", "depth_color")]
    out, ts = _hammer(proxy, topics, 4)
    for th in ts:
        th.join(5)
    assert up.peak <= 2
    assert up.calls <= 2 * len(topics)  # coalesced, not one per tab
    assert all(j == b"jpeg:" + t.encode() for t, j in out)


def test_failure_is_shared_and_not_cached():
    up = FakeUpstream(fail=True)
    up.gate.clear()
    proxy = SnapshotProxy(fetch=up)
    out, ts = _hammer(proxy, [TOPIC], 4)
    time.sleep(0.2)
    up.gate.set()
    for th in ts:
        th.join(5)
    assert up.calls == 1 and [j for _, j in out] == [None] * 4
    up.fail = False
    assert proxy.get(TOPIC) == b"jpeg:" + TOPIC.encode()  # the next poll tries again
    assert up.calls == 2


def test_upstream_url_keeps_sensor_data_qos():
    up = FakeUpstream()
    SnapshotProxy("http://127.0.0.1:8080/", fetch=up).get(TOPIC)
    q = parse_qs(urlsplit(up.urls[0]).query)
    assert urlsplit(up.urls[0]).path == "/snapshot"
    assert q == {"topic": [TOPIC], "qos_profile": ["sensor_data"]}
    # the slashes go as they are: web_video_server 3.1.0 drops a %2F topic unanswered
    assert f"topic={TOPIC}&" in urlsplit(up.urls[0]).query


def test_only_plain_ros_names_pass():
    ok = SnapshotProxy.valid_topic
    assert ok(TOPIC) and ok("/sim/view/rgb")
    for bad in ("", "robot_0/camera/rgb", "/a&type=ros_compressed", "/a/../b", "/a//b", "/a/", "/0a"):
        assert not ok(bad), bad


# -- through serve.py, over real HTTP ----------------------------------------


class _Wvs(BaseHTTPRequestHandler):
    """A web_video_server stand-in that is slow to answer and records peak concurrency."""
    lock = threading.Lock()
    inflight = peak = calls = 0
    qos = set()

    def do_GET(self):
        cls = type(self)
        with cls.lock:
            cls.calls += 1
            cls.inflight += 1
            cls.peak = max(cls.peak, cls.inflight)
            cls.qos.add(parse_qs(urlsplit(self.path).query).get("qos_profile", [""])[0])
        try:
            time.sleep(0.05)
            body = b"\xff\xd8fake\xff\xd9"
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        finally:
            with cls.lock:
                cls.inflight -= 1

    def log_message(self, *a):
        pass


def _serve(handler):
    srv = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


def test_serve_route_keeps_the_repro_under_the_deadlock(monkeypatch):
    # The live repro: 8 rounds of 4 concurrent requests (depth_color, rgb, depth_color,
    # rgb), each with a unique cache-buster. Direct to 3.1.0 it hung on round 3.
    wvs, wvs_url = _serve(_Wvs)
    monkeypatch.setattr(serve, "SNAPSHOTS", SnapshotProxy(wvs_url))
    web, web_url = _serve(serve.DashboardHandler)
    try:
        n = 0
        for _ in range(8):
            got, ts = [], []
            for f in ("depth_color", "rgb", "depth_color", "rgb"):
                n += 1
                url = f"{web_url}/api/snapshot?topic=/robot_0/camera/{f}&_={n}"
                th = threading.Thread(target=lambda u=url: got.append(urllib.request.urlopen(u, timeout=5)))
                th.start()
                ts.append(th)
            for th in ts:
                th.join(10)
            assert [r.status for r in got] == [200] * 4
            assert all(r.headers["Content-Type"] == "image/jpeg" for r in got)
        assert _Wvs.peak <= 2
        assert _Wvs.calls <= 16  # at most one per topic per round
        assert _Wvs.qos == {"sensor_data"}
        try:
            urllib.request.urlopen(f"{web_url}/api/snapshot?topic=/a%26type%3Dpng", timeout=5)
            raise AssertionError("bad topic accepted")
        except urllib.error.HTTPError as e:
            assert e.code == 400
    finally:
        web.shutdown()
        wvs.shutdown()


def test_serve_route_says_502_when_upstream_is_down(monkeypatch):
    monkeypatch.setattr(serve, "SNAPSHOTS", SnapshotProxy("http://127.0.0.1:9", timeout=1))
    web, web_url = _serve(serve.DashboardHandler)
    try:
        urllib.request.urlopen(f"{web_url}/api/snapshot?topic={TOPIC}", timeout=5)
        raise AssertionError("expected 502")
    except urllib.error.HTTPError as e:
        assert e.code == 502
    finally:
        web.shutdown()


def test_upstream_url_keeps_the_topics_slashes():
    # web_video_server 3.1.0 gives an empty reply for topic=%2Frobot_1%2F... (2026-12-04).
    from snapshot_proxy import SnapshotProxy
    url = SnapshotProxy("http://127.0.0.1:8080").url_for("/robot_1/camera/rgb")
    assert url == "http://127.0.0.1:8080/snapshot?topic=/robot_1/camera/rgb&qos_profile=sensor_data"
