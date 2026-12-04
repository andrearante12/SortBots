"""nodes/csi_camera.py's frame splitter: JPEGs out of the host's multipart stream, however
the TCP reads cut it. No ROS, no camera."""
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
import csi_camera as cc  # noqa: E402


def jpeg(tag: bytes) -> bytes:
    # SOI, a body with a stuffed 0xFF (FF 00, as entropy-coded data has), EOI
    return b"\xff\xd8" + tag + b"\xff\x00" + tag + b"\xff\xd9"


def part(j: bytes) -> bytes:
    return b"--sortbotsframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(j) + j + b"\r\n"


def test_whole_stream_gives_every_frame():
    frames = [jpeg(b"a" * 50), jpeg(b"b" * 70), jpeg(b"c" * 10)]
    got, rest = cc.split_jpegs(b"".join(part(f) for f in frames))
    assert got == frames and b"\xff\xd8" not in rest


def test_any_cut_reassembles_the_same_frames():
    frames = [jpeg(b"x" * 33), jpeg(b"y" * 47)]
    stream = b"".join(part(f) for f in frames)
    for cut in range(1, len(stream)):
        got1, rest = cc.split_jpegs(stream[:cut])
        got2, _ = cc.split_jpegs(rest + stream[cut:])
        assert got1 + got2 == frames, cut


def test_a_partial_frame_is_kept_for_the_next_read():
    whole = part(jpeg(b"z" * 20))
    cut = whole.index(b"\xff\xd8") + 10             # partway into the JPEG
    got, rest = cc.split_jpegs(whole[:cut])
    assert got == [] and rest == whole[whole.index(b"\xff\xd8"):cut]
