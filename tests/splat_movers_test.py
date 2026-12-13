"""splat/movers.py: masks of what moves, written beside a keyframe set, and who honours them.

No model, no GPU: the detector and SAM are fakes with the two methods movers calls. Needs
numpy, scipy and Pillow, as the worker does.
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
sys.path.insert(0, str(REPO / "tests"))     # the rendered keyframe set of splat_dropmodel_test
import movers as M  # noqa: E402

W, H = 212, 120


class Det:
    def __init__(self, per_frame):
        self.per_frame, self.n = per_frame, 0

    def detect(self, rgb):
        self.n += 1
        return self.per_frame[min(self.n - 1, len(self.per_frame) - 1)]


class Seg:
    """Fills the prompt's box, or whatever `answer` says for that class."""
    def __init__(self, answer=None):
        self.answer, self.images = answer or {}, 0

    def set_image(self, rgb):
        self.images += 1
        self.hw = rgb.shape[:2]

    def segment(self, p):
        if p.cls in self.answer:
            return self.answer[p.cls], 1.0
        m = np.zeros(self.hw, bool)
        u0, v0, u1, v1 = map(int, p.bbox)
        m[v0:v1, u0:u1] = True
        return m, 1.0


def det(cls, box, score=0.9):
    return {"cls": cls, "bbox": box, "score": score}


def make_dataset(root: Path, n=3):
    (root / "images").mkdir(parents=True)
    frames = []
    for i in range(n):
        Image.fromarray(np.full((H, W, 3), 128, np.uint8)).save(root / "images" / f"{i}.jpg")
        frames.append({"id": i, "file_path": f"images/{i}.jpg", "w": W, "h": H})
    (root / "transforms.json").write_text(json.dumps({"frames": frames}))
    return frames


def test_only_the_listed_classes_are_masked_and_the_mask_is_grown():
    rgb = np.zeros((H, W, 3), np.uint8)
    d = Det([[det("chair", [50, 40, 90, 100]), det("box", [120, 10, 160, 50]), det("table", [0, 60, 200, 110])]])
    m, found = M.frame_mask(rgb, d, Seg(), {"grow_px": 3})
    assert found == ["chair"]
    assert m[70, 70] and m[38, 70] and m[70, 92]        # the box, and 3 px past its edge
    assert not m[35, 70] and not m[30, 140] and not m[105, 10]


def test_a_weak_detection_and_a_mask_that_left_its_box_are_not_masked():
    rgb = np.zeros((H, W, 3), np.uint8)
    whole = np.ones((H, W), bool)                         # SAM answered with the desk behind the chair
    d = Det([[det("chair", [50, 40, 90, 100], 0.2), det("person", [100, 20, 130, 110])]])
    m, found = M.frame_mask(rgb, d, Seg({"person": whole}))
    assert m is None and found == []


def test_no_detection_never_runs_sam():
    seg = Seg()
    assert M.frame_mask(np.zeros((H, W, 3), np.uint8), Det([[]]), seg) == (None, [])
    assert seg.images == 0


def test_build_writes_a_mask_only_where_something_was_found(tmp_path):
    frames = make_dataset(tmp_path)
    d = Det([[det("chair", [50, 40, 90, 100])], [], [det("person", [10, 10, 40, 100]), det("chair", [150, 40, 190, 100])]])
    info = M.build(tmp_path, {"grow_px": 0}, log=lambda *_: None, models=(d, Seg()))
    assert info["frames"] == 3 and info["masked"] == 2 and info["classes"] == {"chair": 2, "person": 1}
    assert json.loads((tmp_path / M.INFO_NAME).read_text()) == info
    assert M.load(tmp_path, frames[1]) is None
    m = M.load(tmp_path, frames[0])
    assert m.shape == (H, W) and m[70, 70] and not m[70, 100] and m.sum() == 40 * 60
    half = M.load(tmp_path, frames[0], (W // 2, H // 2))     # the trainer's downscale
    assert half.shape == (H // 2, W // 2) and half[35, 35] and not half[35, 50]


def test_a_second_build_replaces_the_first(tmp_path):
    frames = make_dataset(tmp_path, n=1)
    M.build(tmp_path, log=lambda *_: None, models=(Det([[det("chair", [50, 40, 90, 100])]]), Seg()))
    assert M.load(tmp_path, frames[0]) is not None
    M.build(tmp_path, log=lambda *_: None, models=(Det([[]]), Seg()))
    assert M.load(tmp_path, frames[0]) is None


def test_missing_models_say_what_to_run(tmp_path, monkeypatch):
    pytest.importorskip("yaml")
    pytest.importorskip("cv2")
    pytest.importorskip("onnxruntime")
    cfg = tmp_path / "seg.yaml"
    cfg.write_text("detector: {model: nope/yolo.onnx, classes: [person, chair], size: 640}\n"
                   "segmenter: {encoder: nope/e.onnx, decoder: nope/d.onnx}\n")
    with pytest.raises(M.MoversError, match="dynamic_seg_models.sh"):
        M.open_models({"segment_config": str(cfg), "classes": ["chair"]})


def test_the_default_classes_are_in_the_detectors_vocabulary():
    yaml = pytest.importorskip("yaml")
    vocab = yaml.safe_load((REPO / "configs" / "dynamic_segment.yaml").read_text())["detector"]["classes"]
    cfg = yaml.safe_load((REPO / "configs" / "splat.yaml").read_text())["mask"]
    assert set(M.DEFAULTS["classes"]) <= set(vocab) and set(cfg["classes"]) <= set(vocab)
    # stock stays in the room
    assert not {"box", "pallet", "bin", "table"} & set(cfg["classes"])


# --- the 3D vote: a chair found in some keyframes is masked in all of them ---------------

def table_pixels(ds, f):
    """Bool HxW: pixels whose depth lands between the floor and just over the table top."""
    d = np.asarray(Image.open(ds / f["depth_file_path"]), np.float32) * 0.001
    T = np.array(f["transform_matrix"])
    v, u = np.nonzero(d > 0)
    cam = np.column_stack([(u - f["cx"]) / f["fl_x"] * d[v, u], (v - f["cy"]) / f["fl_y"] * d[v, u], d[v, u]])
    z = (cam @ T[:3, :3].T + T[:3, 3])[:, 2]
    m = np.zeros(d.shape, bool)
    m[v[(z > 0.2) & (z < 0.9)], u[(z > 0.2) & (z < 0.9)]] = True
    return m


def test_the_vote_masks_the_object_where_the_detector_missed_it(tmp_path):
    import splat_dropmodel_test as DT
    ds = tmp_path / "ds"
    DT.make_dataset(ds, ghost=False)
    frames = json.loads((ds / "transforms.json").read_text())["frames"]
    truth = [table_pixels(ds, f) for f in frames]
    sees = [i for i, t in enumerate(truth) if t.sum() > 200]
    assert len(sees) >= 6
    (ds / M.MASK_DIR).mkdir()
    found = [i for k, i in enumerate(sees) if k % 3]        # the detector missed it in every third
    for i in found:
        Image.fromarray(truth[i].astype(np.uint8) * 255).save(M.mask_path(ds, frames[i]))
    # Every pixel, not every other: at this test's quarter resolution a table top seen at a
    # grazing angle is one row of pixels per cube.
    out = M.vote(ds, {"grow_px": 0, "vote_decimate": 1}, log=lambda *_: None)
    assert out["frames_added"] >= len(sees) - len(found) and out["voxels"] > 50
    for i in sees:
        m = M.load(ds, frames[i])
        assert m is not None, i
        assert (m & truth[i]).sum() > 0.7 * truth[i].sum(), i           # most of the table, found or not
        assert (m & ~truth[i]).sum() < 0.03 * (~truth[i]).sum(), i      # and not the floor around it


def test_one_stray_mask_is_outvoted_and_changes_no_other_keyframe(tmp_path):
    import splat_dropmodel_test as DT
    ds = tmp_path / "ds"
    DT.make_dataset(ds, ghost=False)
    frames = json.loads((ds / "transforms.json").read_text())["frames"]
    (ds / M.MASK_DIR).mkdir()
    stray = np.zeros((DT.H, DT.W), bool)
    stray[80:110, 20:90] = True                             # a patch of floor, in one keyframe only
    Image.fromarray(stray.astype(np.uint8) * 255).save(M.mask_path(ds, frames[0]))
    out = M.vote(ds, {"grow_px": 0}, log=lambda *_: None)
    assert out["voxels"] == 0 and out["frames_added"] == 0
    assert [M.load(ds, f) is not None for f in frames] == [True] + [False] * (len(frames) - 1)
    assert (M.load(ds, frames[0]) == stray).all()           # its own mask stays as the detector made it


def test_no_depth_no_vote(tmp_path):
    make_dataset(tmp_path)
    info = M.build(tmp_path, log=lambda *_: None, models=(Det([[det("chair", [50, 40, 90, 100])]]), Seg()))
    assert info["masked"] == 3 and "vote" not in info
