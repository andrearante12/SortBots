"""webui/hub.py: the fleet hub's robot list (from configs/consoles.yaml), the page it serves,
and where it asks for each robot's camera frames. No network, no ROS."""
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "webui"))
import hub  # noqa: E402


def test_repo_consoles_give_every_real_robot():
    robots = hub.load_robots(REPO / "configs" / "consoles.yaml")
    assert [r["id"] for r in robots] == ["robot_0", "robot_2", "robot_1"]
    assert robots[1]["rosbridge"] == "ws://worker2.tail0d28f9.ts.net:9090"
    assert robots[2]["rosbridge"] == "ws://ugv-orin.tail0d28f9.ts.net:9090"
    assert robots[2]["console"] == "http://ugv-orin.tail0d28f9.ts.net:8081"
    assert [r["role"] for r in robots] == ["worker", "worker", "support"]


def test_only_real_consoles_with_a_valid_robot_and_url(tmp_path):
    p = tmp_path / "consoles.yaml"
    p.write_text(
        "consoles:\n"
        "  - {name: a, url: 'http://a:8081/', platform: real, robot: robot_0}\n"
        "  - {name: sim, url: 'http://s:8081/', platform: sim, robot: robot_5}\n"
        "  - {name: nobot, url: 'http://n:8081/', platform: real}\n"
        "  - {name: bad, url: 'http://b:8081/', platform: real, robot: 'robot_1; rm'}\n"
        "  - {name: js, url: 'javascript:x', platform: real, robot: robot_2}\n"
        "  - {name: dup, url: 'http://d:8081/', platform: real, robot: robot_0}\n"
        "  - not a mapping\n")
    robots = hub.load_robots(p)
    assert [(r["id"], r["rosbridge"]) for r in robots] == [("robot_0", "ws://a:9090")]
    assert hub.load_robots(tmp_path / "missing.yaml") == []


def test_inject_puts_the_fleet_before_roslib_and_cannot_close_the_script():
    html = '<head></head><body><script src="vendor/roslib.min.js"></script><script src="operator.js"></script>'
    out = hub.inject(html, [{"id": "robot_0", "name": "</script><b>x"}])
    assert out.index("window.__sortbotsHub") < out.index("vendor/roslib.min.js")
    assert out.count("</script>") == html.count("</script>") + 1       # only its own closing tag
    blob = out.split("window.__sortbotsHub = ", 1)[1].split(";</script>", 1)[0]
    assert json.loads(blob.replace("<\\/", "</"))["robots"][0]["name"] == "</script><b>x"


def test_snapshots_go_to_the_topics_robot_console():
    h = hub.Hub([{"id": "robot_1", "console": "http://ugv:8081"}])
    asked = []
    h.snapshots["robot_1"]._fetch = lambda url, timeout: asked.append(url) or b"jpeg"
    assert h.snapshot("/robot_1/camera/rgb") == b"jpeg"
    assert asked == ["http://ugv:8081/api/snapshot?topic=/robot_1/camera/rgb"]
    assert h.snapshot("/robot_9/camera/rgb") is None                    # not in the fleet
    assert hub.robot_of_topic("/map") is None
