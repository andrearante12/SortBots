"""splat/train.py: the per-keyframe pose correction. Needs torch (CPU is enough), which
only the splat env has; skipped elsewhere."""
import sys
from pathlib import Path

import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("yaml")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import train as T  # noqa: E402


def test_zero_correction_changes_nothing():
    p = T.PoseDelta(3, "cpu")
    vm = torch.linalg.inv(torch.tensor([[0., 0, 1, 2], [-1, 0, 0, 3], [0, -1, 0, 1.2], [0, 0, 0, 1]]))
    assert torch.allclose(p.viewmat(vm, 1)[0], vm, atol=1e-6)
    assert torch.allclose(p.c2w(vm[None].repeat(3, 1, 1))[2], torch.linalg.inv(vm), atol=1e-6)


def test_correction_is_in_the_cameras_own_frame_and_has_a_gradient():
    p = T.PoseDelta(2, "cpu")
    c2w = torch.tensor([[0., 0, 1, 2], [-1, 0, 0, 3], [0, -1, 0, 1.2], [0, 0, 0, 1]])
    with torch.no_grad():
        p.t[1] = torch.tensor([0.0, 0.0, 0.1])          # 10 cm along the camera's forward axis
        p.r[1] = torch.tensor([0.0, 0.02, 0.0])
    moved = torch.linalg.inv(p.viewmat(torch.linalg.inv(c2w), 1)[0])
    assert torch.allclose(moved[:3, 3], c2w[:3, 3] + 0.1 * c2w[:3, 2], atol=1e-6)   # forward is world +x here
    R = moved[:3, :3]
    assert torch.allclose(R.T @ R, torch.eye(3), atol=1e-6)
    assert torch.allclose(p.viewmat(torch.linalg.inv(c2w), 0)[0], torch.linalg.inv(c2w), atol=1e-6)  # others untouched
    # a point 2 m ahead: the loss on where it lands reaches both parameters of that keyframe only
    pt = torch.tensor([4.0, 3.0, 1.2, 1.0])
    (p.viewmat(torch.linalg.inv(c2w), 1)[0] @ pt)[:3].square().sum().backward()
    assert p.t.grad[1].abs().sum() > 0 and p.r.grad[1].abs().sum() > 0
    assert p.t.grad[0].abs().sum() == 0 and p.r.grad[0].abs().sum() == 0


def test_a_gaussian_seen_only_where_keyframes_are_masked_is_dropped():
    #                        trained   under a chair   mostly masked   wall behind   drawn nowhere
    unmasked = torch.tensor([900.0,    0.5,            20.0,           300.0,        0.0])
    total = torch.tensor([   1000.0,   400.0,          900.0,          1000.0,       0.0])
    assert T.never_seen(unmasked, total, 4.0, 0.05).tolist() == [False, True, True, False, False]
