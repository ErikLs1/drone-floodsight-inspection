import struct
import zlib

import numpy as np
import pytest

from app.flight import check_request, fly
from app.png import to_png
from config import WORLD_SIZE
from drone.mission.mission import CLOSE_ENOUGH
from simulation.world import World


def flat_world():
    """A meadow without houses."""
    cells = 3000
    zeros = np.zeros((cells, cells), dtype=np.float32)
    color = np.full((cells, cells, 3), 120, dtype=np.uint8)
    return World(ground=zeros, surface=zeros, kind=zeros.astype(np.uint8), color=color, houses=[])


def test_request_is_read():
    area, height = check_request({"area": [10, 20, 50, 60], "height": 30})
    assert area == (10, 20, 50, 60)
    assert height == 30


@pytest.mark.parametrize(
    "request_",
    [
        {},
        {"area": [0, 0, 50], "height": 30},
        {"area": [0, 0, 50, "far"], "height": 30},
        {"area": [0, 0, WORLD_SIZE + 1, 50], "height": 30},
        {"area": [50, 0, 10, 50], "height": 30},
        {"area": [0, 50, 50, 10], "height": 30},
        {"area": [0, 0, 5, 50], "height": 30},
        {"area": [0, 0, 50, 5], "height": 30},
        {"area": [0, 0, float("nan"), 50], "height": 30},
        {"area": [0, 0, 50, 50], "height": 5},
        {"area": [0, 0, 50, 50], "height": float("nan")},
        [],
    ],
)
def test_impossible_requests_are_refused(request_):
    with pytest.raises(ValueError, match=r"\w"):
        check_request(request_)


def test_png_holds_the_picture():
    picture = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    png = to_png(picture)
    assert png.startswith(b"\x89PNG")
    assert struct.unpack(">II", png[16:24]) == (3, 2)  # width and height
    start = png.index(b"IDAT")
    length = struct.unpack(">I", png[start - 4 : start])[0]
    rows = zlib.decompress(png[start + 4 : start + 4 + length])
    assert rows == b"\0" + picture[0].tobytes() + b"\0" + picture[1].tobytes()


def test_flight_tells_the_page_everything(drone):
    pictures = {}
    events = list(fly(flat_world(), (0, 0, 20, 20), 30, drone, pictures))
    photos = [event for event in events if event["type"] == "photo"]
    frames = [event for event in events if event["type"] == "frame"]
    assert [photo["number"] for photo in photos] == list(range(1, len(photos) + 1))
    assert set(pictures) == {f"{name}-{photo['number']}" for photo in photos for name in ("photo", "map")}
    times = [event["time"] for event in events]
    assert times == sorted(times)
    for photo in photos:
        nearest = min(frames, key=lambda frame: abs(frame["time"] - photo["time"]))
        assert nearest["position"][2] == pytest.approx(-30, abs=CLOSE_ENOUGH)
    assert len(frames[0]["corners"]) == 4
