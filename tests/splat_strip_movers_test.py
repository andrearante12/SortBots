"""splat/strip_movers.py: features on masked pixels leave a COPY of the map, nothing else does."""
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
Image = pytest.importorskip("PIL.Image")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import movers as M  # noqa: E402
import strip_movers as S  # noqa: E402

W, H = 212, 120


def make(tmp_path):
    db = tmp_path / "map.db"
    con = sqlite3.connect(db)
    con.execute("CREATE TABLE Feature (node_id INTEGER, word_id INTEGER, pos_x FLOAT, pos_y FLOAT)")
    #            node 1: two on the chair, one beside it, one far      node 2: no mask
    rows = [(1, 10, 60.0, 60.0), (1, 11, 79.4, 90.0), (1, 12, 95.0, 60.0), (1, 13, 200.0, 10.0),
            (2, 10, 60.0, 60.0), (2, 14, 70.0, 70.0)]
    con.executemany("INSERT INTO Feature VALUES (?,?,?,?)", rows)
    con.commit()
    con.close()
    ds = tmp_path / "ds"
    (ds / M.MASK_DIR).mkdir(parents=True)
    frames = [{"id": i, "file_path": f"images/robot_0_{i}.jpg"} for i in (1, 2)]
    (ds / "transforms.json").write_text(json.dumps({"frames": frames}))
    m = np.zeros((H, W), bool)
    m[40:100, 50:80] = True
    Image.fromarray(m.astype(np.uint8) * 255).save(M.mask_path(ds, frames[0]))
    return db, ds


def left(db):
    con = sqlite3.connect(db)
    try:
        return sorted(con.execute("SELECT node_id, word_id FROM Feature").fetchall())
    finally:
        con.close()


def test_features_on_the_mask_go_and_the_rest_stay(tmp_path):
    db, ds = make(tmp_path)
    out = S.strip(db, ds, grow_px=0, log=lambda *_: None)
    assert out["removed"] == 2 and out["left"] == 4 and out["keyframes_touched"] == 1
    assert left(db) == [(1, 12), (1, 13), (2, 10), (2, 14)]


def test_the_margin_takes_the_feature_just_off_the_edge(tmp_path):
    db, ds = make(tmp_path)
    assert S.strip(db, ds, grow_px=20, log=lambda *_: None)["removed"] == 3
    assert left(db) == [(1, 13), (2, 10), (2, 14)]


def test_the_input_map_is_never_the_output(tmp_path):
    db, ds = make(tmp_path)
    before = left(db)
    assert S.main([str(db), str(db), "--dataset", str(ds)]) == 2
    assert left(db) == before
    assert S.main([str(db), str(tmp_path / "out.db"), "--dataset", str(ds), "--grow-px", "0"]) == 0
    assert left(db) == before and len(left(tmp_path / "out.db")) == 4
