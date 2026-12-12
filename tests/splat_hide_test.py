"""splat/hide.py: which cubes of the room are a chair, and the gaussians that go with them.

No model, no GPU: the detector and SAM are splat_movers_test's fakes, the keyframe set is
splat_dropmodel_test's rendered room (a table on a floor). numpy, scipy and Pillow.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
Image = pytest.importorskip("PIL.Image")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
sys.path.insert(0, str(REPO / "tests"))
import hide as HD  # noqa: E402
import splat_dropmodel_test as DT  # noqa: E402
import splat_movers_test as MT  # noqa: E402
from convert import SPLAT_DTYPE  # noqa: E402

quiet = lambda *_: None  # noqa: E731


class TableSeg:
    """SAM that answers with the table's pixels of whichever keyframe it was shown."""
    def __init__(self, truth):
        self.truth, self.n = truth, -1

    def set_image(self, rgb):
        self.n += 1

    def segment(self, p):
        return self.truth[self.n], 1.0


class TableDet:
    """Finds the table as a "chair" wherever it shows, except in every third such keyframe."""
    def __init__(self, truth):
        self.truth, self.n, self.k = truth, -1, 0

    def detect(self, rgb):
        self.n += 1
        t = self.truth[self.n]
        if t.sum() <= 200:
            return []
        self.k += 1
        if self.k % 3 == 0:
            return []
        v, u = np.nonzero(t)
        return [MT.det("chair", [u.min(), v.min(), u.max() + 1, v.max() + 1])]


class SeenSeg(TableSeg):
    """set_image is only called for a keyframe with a detection: follow the detector."""
    def __init__(self, truth, det):
        super().__init__(truth)
        self.det = det

    def segment(self, p):
        return self.truth[self.det.n], 1.0


@pytest.fixture(scope="module")
def room(tmp_path_factory):
    ds = tmp_path_factory.mktemp("hide") / "ds"
    DT.make_dataset(ds, ghost=False)
    frames = json.loads((ds / "transforms.json").read_text())["frames"]
    truth = [MT.table_pixels(ds, f) for f in frames]
    # the fakes answer at the depth image's size; give the colour image that size too
    for f in frames:
        Image.fromarray(np.full((DT.H, DT.W, 3), 128, np.uint8)).save(ds / f["file_path"])
    det = TableDet(truth)
    cubes, info = HD.vote(ds, {"grow_px": 0, "vote_decimate": 1}, log=quiet, models=(det, SeenSeg(truth, det)))
    return ds, cubes, info


def test_the_object_is_voted_into_cubes_and_the_floor_is_not(room):
    _, cubes, info = room
    assert info["classes"] == ["chair"] and info["cubes"]["chair"] == len(cubes) > 50
    assert (cubes["cls"] == 1).all()
    z = cubes["pos"][:, 2]
    assert (z > 0.15).mean() > 0.97, "floor cubes were voted a chair"


def test_gaussians_on_the_object_take_its_class_and_the_rest_do_not(room):
    _, cubes, _ = room
    on = cubes["pos"][:: max(1, len(cubes) // 40)] + 0.01
    off = on + [0.0, 0.0, 3.0]
    lab = HD.labels(np.concatenate([on, off]), cubes)
    assert (lab[: len(on)] == 1).all() and (lab[len(on):] == 0).all()


def test_the_floor_under_it_stays(room):
    _, cubes, _ = room
    low = cubes[np.argmin(cubes["pos"][:, 2])]["pos"]
    floor_z = float(low[2]) - 0.03
    p = np.array([[low[0], low[1], floor_z + 0.005], [low[0], low[1], floor_z + 0.04]], np.float32)
    assert HD.labels(p, cubes, floor_z=floor_z).tolist() == [0, 1]


def test_build_writes_cubes_and_labels_in_each_files_order(room, tmp_path):
    ds, cubes, _ = room
    job = tmp_path / "job"
    job.mkdir()
    rng = np.random.default_rng(0)
    for name, n in (("model.splat", 300), ("model.clean.splat", 120)):
        s = np.zeros(n, SPLAT_DTYPE)
        s["pos"] = rng.uniform(-3, 3, (n, 3))
        s["pos"][::3] = cubes["pos"][rng.integers(0, len(cubes), len(s[::3]))]
        s.tofile(job / name)
    truth = [MT.table_pixels(ds, f) for f in json.loads((ds / "transforms.json").read_text())["frames"]]
    det = TableDet(truth)
    out = HD.build(ds, job, {"grow_px": 0, "vote_decimate": 1}, log=quiet, models=(det, SeenSeg(truth, det)))
    assert set(out["labelled"]) == set(HD.SPLATS)
    for name, n in (("model.splat", 300), ("model.clean.splat", 120)):
        lab = np.fromfile(HD.labels_path(job / name), np.uint8)
        assert len(lab) == n and (lab[::3] == 1).all() and out["labelled"][name]["chair"] == int((lab == 1).sum())
    # Another clean rewrote the file: labelled again from the cubes alone, no dataset.
    s = np.fromfile(job / "model.clean.splat", SPLAT_DTYPE)[::-1][:50]
    s.tofile(job / "model.clean.splat")
    HD.write_labels(job, log=quiet)
    lab = np.fromfile(HD.labels_path(job / "model.clean.splat"), np.uint8)
    assert len(lab) == 50 and (lab == HD.labels(s["pos"], np.fromfile(job / HD.CUBES_NAME, HD.CUBE_DTYPE))).all()


def test_a_job_without_cubes_is_left_alone(tmp_path):
    np.zeros(4, SPLAT_DTYPE).tofile(tmp_path / "model.splat")
    assert HD.write_labels(tmp_path, log=quiet) == {}
    assert not HD.labels_path(tmp_path / "model.splat").exists()


def test_no_depth_is_an_error(tmp_path):
    MT.make_dataset(tmp_path)
    with pytest.raises(HD.HideError):
        HD.vote(tmp_path, log=quiet, models=(MT.Det([[]]), MT.Seg()))


def test_the_default_class_is_in_the_detectors_vocabulary():
    yaml = pytest.importorskip("yaml")
    vocab = yaml.safe_load((REPO / "configs" / "dynamic_segment.yaml").read_text())["detector"]["classes"]
    cfg = yaml.safe_load((REPO / "configs" / "splat.yaml").read_text())["hide"]
    assert set(HD.DEFAULTS["classes"]) <= set(vocab) and set(cfg["classes"]) <= set(vocab)
