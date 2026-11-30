"""configs/packages.yaml (scripts/box_registry.py): the pick's boxes, how head_cam turns them into
PACKAGE_TARGETS_M / PACKAGE_LOCATORS (and re-reads them per pick), and serve.py's /api/packages
that the operator view's Boxes popover edits. Offline: temp files, a local HTTP server.

No pytest needed (none of the robot's or the desktop's pythons has it): plain asserts, temp dirs
and a __main__ runner like pick_core_test's; pytest still collects the test_* functions."""
import contextlib
import io
import json
import re
import sys
import tempfile
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "webui"))
import box_registry as R  # noqa: E402
import head_cam  # noqa: E402

OLD_TARGETS = {10: (-0.03568, -0.04793), 4: (-0.03095, -0.04404), 6: (-0.03568, -0.04793)}
OLD_LOCATORS = {0: 10, 7: 4, 5: 4}
_dirs = []


@contextlib.contextmanager
def raises(exc, match):
    try:
        yield
    except exc as e:
        assert re.search(match, str(e)), f"{e!r} does not match {match!r}"
    else:
        raise AssertionError(f"no {exc.__name__}")


def tmpdir():
    d = tempfile.TemporaryDirectory()
    _dirs.append(d)
    return Path(d.name)


def test_committed_registry_is_todays_boxes():
    """The file as committed gives exactly the literals the pick used before it existed, in the
    same order (pick_core iterates them)."""
    boxes = R.read()
    assert list(R.targets_m(boxes).items()) == list(OLD_TARGETS.items())
    assert list(R.locators(boxes).items()) == list(OLD_LOCATORS.items())
    assert R.targets_m(R.DEFAULT_BOXES) == head_cam.DEFAULT_PACKAGE_TARGETS_M == OLD_TARGETS
    assert R.locators(R.DEFAULT_BOXES) == head_cam.DEFAULT_PACKAGE_LOCATORS == OLD_LOCATORS
    assert head_cam.PACKAGE_TARGETS_M == OLD_TARGETS and head_cam.PACKAGE_LOCATORS == OLD_LOCATORS
    assert head_cam.target_offset(4) == (-0.03095, -0.04404)
    assert head_cam.target_offset(10) == head_cam.TARGET_FROM_TOP_EDGE_M


def test_dump_round_trips():
    p = tmpdir() / "p.yaml"
    boxes = R.DEFAULT_BOXES + [{"id": 12, "label": 'say "hi": #1', "right_mm": -5.5, "above_mm": 0,
                                "locators": [13, 14]}]
    R.write(boxes, p)
    assert R.read(p) == R.validate(boxes)
    assert p.read_text().startswith("# The packages")


REFUSED = [
    ([{"id": 50, "right_mm": 1, "above_mm": 1}], "0-49"),
    ([{"id": -1, "right_mm": 1, "above_mm": 1}], "0-49"),
    ([{"id": 2.5, "right_mm": 1, "above_mm": 1}], "whole number"),
    ([{"id": True, "right_mm": 1, "above_mm": 1}], "marker id"),
    ([{"id": 3, "right_mm": 151, "above_mm": 1}], "150"),
    ([{"id": 3, "right_mm": "x", "above_mm": 1}], "number"),
    ([{"id": 3, "right_mm": float("nan"), "above_mm": 1}], "150"),
    ([{"id": 3, "above_mm": 1}], "needs right_mm"),
    ([{"id": 3, "right_mm": 1, "above_mm": 1}, {"id": 3, "right_mm": 1, "above_mm": 1}], "used twice"),
    ([{"id": 3, "right_mm": 1, "above_mm": 1, "locators": [8]},
      {"id": 8, "right_mm": 1, "above_mm": 1}], "used twice"),
    ([{"id": 3, "right_mm": 1, "above_mm": 1, "locators": [3]}], "top marker and a locator"),
    ([{"id": 3, "right_mm": 1, "above_mm": 1, "locators": [8, 8]}], "twice"),
    ([{"id": 3, "right_mm": 1, "above_mm": 1, "locators": [60]}], "0-49"),
]


def test_validation_refuses():
    for boxes, msg in REFUSED:
        with raises(R.RegistryError, msg):
            R.validate(boxes)


def test_locators_as_text():
    assert R.validate_box({"id": 1, "right_mm": 1, "above_mm": 2, "locators": "7, 5"})["locators"] == [7, 5]


def test_apply_upsert_edit_delete():
    boxes = R.validate(R.DEFAULT_BOXES)
    new = {"id": 12, "label": "red", "right_mm": 30, "above_mm": 40, "locators": [13]}
    b = R.apply(boxes, "upsert", new)
    assert [x["id"] for x in b] == [10, 4, 6, 12]
    b = R.apply(b, "upsert", {**new, "right_mm": 31})            # same id: replaced in place
    assert b[-1]["right_mm"] == 31 and len(b) == 4
    b = R.apply(b, "upsert", {**new, "id": 20}, was=12)          # id changed in an edit
    assert [x["id"] for x in b] == [10, 4, 6, 20]
    with raises(R.RegistryError, "already exists"):
        R.apply(b, "upsert", {**new, "id": 4, "locators": []}, was=20)
    with raises(R.RegistryError, "used twice"):
        R.apply(b, "upsert", {**new, "id": 21, "locators": [0]})  # box 10's locator
    b = R.apply(b, "delete", box_id=20)
    assert [x["id"] for x in b] == [10, 4, 6]
    with raises(R.RegistryError, "no box"):
        R.apply(b, "delete", box_id=33)


def test_head_cam_reloads_on_change_and_falls_back():
    d = tmpdir()
    p = d / "p.yaml"
    err = io.StringIO()
    try:
        R.write(R.DEFAULT_BOXES + [{"id": 12, "right_mm": 20, "above_mm": 10, "locators": [13]}], p)
        assert head_cam.refresh_packages(p) is None
        assert head_cam.target_offset(12) == (-0.02, -0.01) and head_cam.PACKAGE_LOCATORS[13] == 12
        before = id(head_cam.PACKAGE_TARGETS_M)
        R.write(R.DEFAULT_BOXES, p)
        head_cam.refresh_packages(p)
        assert 12 not in head_cam.PACKAGE_TARGETS_M and id(head_cam.PACKAGE_TARGETS_M) == before
        p.write_text("boxes:\n  - id: 99\n    right_mm: 1\n    above_mm: 1\n")
        with contextlib.redirect_stderr(err):
            assert "0-49" in head_cam.refresh_packages(p)
        assert head_cam.PACKAGE_TARGETS_M == OLD_TARGETS and head_cam.PACKAGE_LOCATORS == OLD_LOCATORS
        assert "0-49" in err.getvalue()
        with contextlib.redirect_stderr(err):
            assert "missing" in head_cam.refresh_packages(d / "none.yaml")
        assert head_cam.PACKAGE_TARGETS_M == OLD_TARGETS
    finally:
        head_cam.refresh_packages(force=True)
    assert head_cam.PACKAGE_TARGETS_M == OLD_TARGETS


# ---- serve.py /api/packages ----------------------------------------------------------------
@contextlib.contextmanager
def api():
    import serve
    p = tmpdir() / "packages.yaml"
    R.write(R.DEFAULT_BOXES, p)
    keep, serve.PACKAGES_FILE = serve.PACKAGES_FILE, p
    srv = ThreadingHTTPServer(("127.0.0.1", 0), serve.DashboardHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}/api/packages"

    def call(body=None):
        req = urllib.request.Request(base, data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())
    try:
        yield call, p
    finally:
        srv.shutdown()
        srv.server_close()
        serve.PACKAGES_FILE = keep


def test_api_lists_adds_edits_deletes():
    with api() as (call, p):
        code, out = call()
        assert code == 200 and [b["id"] for b in out["boxes"]] == [10, 4, 6] and out["problem"] is None
        code, out = call({"op": "upsert", "box": {"id": 12, "label": "red", "right_mm": "30.5",
                                                  "above_mm": -2, "locators": [13]}})
        assert code == 200 and out["boxes"][-1] == {"id": 12, "label": "red", "right_mm": 30.5,
                                                    "above_mm": -2.0, "locators": [13]}
        assert R.targets_m(R.read(p))[12] == (-0.0305, 0.002)
        code, out = call({"op": "upsert", "box": {"id": 14, "right_mm": 1, "above_mm": 1}, "was": 12})
        assert code == 200 and [b["id"] for b in out["boxes"]] == [10, 4, 6, 14]
        code, out = call({"op": "delete", "id": 14})
        assert code == 200 and [b["id"] for b in R.read(p)] == [10, 4, 6]


def test_api_refuses_bad_edits_and_leaves_the_file():
    with api() as (call, p):
        before = p.read_text()
        for body, msg in [({"op": "upsert", "box": {"id": 51, "right_mm": 1, "above_mm": 1}}, "0-49"),
                          ({"op": "upsert", "box": {"id": 12, "right_mm": 1, "above_mm": 1, "locators": [7]}}, "used twice"),
                          ({"op": "delete", "id": 30}, "no box"),
                          ({"op": "nuke"}, "op must be")]:
            code, out = call(body)
            assert code == 400 and msg in out["error"], (body, out)
        assert p.read_text() == before


def test_api_wont_overwrite_a_broken_hand_edit():
    with api() as (call, p):
        p.write_text("boxes: [oops\n")
        code, out = call()
        assert code == 200 and out["problem"] and [b["id"] for b in out["boxes"]] == [10, 4, 6]
        code, out = call({"op": "upsert", "box": {"id": 12, "right_mm": 1, "above_mm": 1}})
        assert code == 409 and "fix it by hand" in out["error"]
        assert p.read_text() == "boxes: [oops\n"


if __name__ == "__main__":  # no pytest: run every test_* and report
    failed = 0
    for name, fn in [(k, v) for k, v in list(globals().items()) if k.startswith("test_") and callable(v)]:
        try:
            fn()
            print(f"PASS {name}")
        except Exception:  # noqa: BLE001
            import traceback
            failed += 1
            print(f"FAIL {name}")
            traceback.print_exc()
    sys.exit(1 if failed else 0)
