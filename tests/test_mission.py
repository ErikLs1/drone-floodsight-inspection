from types import SimpleNamespace

import numpy as np
import pytest

from config import CELL, CRUISE_SPEED, MAP_CELL, PHOTO_OVERLAP
from drone.mission.mission import CLOSE_ENOUGH, Mission
from drone.mission.photo_map import PhotoMap
from drone.mission.route import plan_route, spread
from simulation.survey import STEP, fly_survey
from simulation.world import World

HOME = np.zeros(3)


def at(position, speed=0.0):
    """A level drone."""
    return SimpleNamespace(
        position=np.array(position, dtype=float), velocity=np.array([speed, 0, 0]), rotation=np.eye(3)
    )


@pytest.mark.parametrize("length", [10, 30, 47, 150])
def test_photos_cover_everything_with_enough_overlap(length):
    size = 20
    middles = spread(5, 5 + length, size)
    assert middles[0] - size / 2 <= 5 + 1e-9
    assert middles[-1] + size / 2 >= 5 + length - 1e-9
    assert all(np.diff(middles) <= size * (1 - PHOTO_OVERLAP) + 1e-9)


def test_flying_twice_as_high_needs_fewer_photos():
    area = (0, 0, 150, 150)
    assert len(plan_route(area, 40)) < len(plan_route(area, 20)) / 2


def test_every_second_lane_goes_back():
    route = np.array(plan_route((0, 0, 150, 150), 40))
    assert (route[:, 2] == -40).all()
    lanes = [route[route[:, 1] == y][:, 0] for y in np.unique(route[:, 1])]
    assert all(np.diff(lanes[0]) > 0)  # north
    assert all(np.diff(lanes[1]) < 0)  # and back south


def test_the_target_moves_at_cruise_speed():
    mission = Mission([np.array([0.0, 0.0, -20.0])], HOME)
    mission.update(at(HOME), dt=1.0)
    assert mission.target == pytest.approx([0, 0, -CRUISE_SPEED])


def test_takes_photos_only_on_the_route_and_only_when_still():
    spot = np.array([10.0, 0.0, -20.0])
    mission = Mission([spot], HOME)
    assert not mission.update(at([0, 0, -20]), STEP)  # above home
    assert not mission.update(at(spot, speed=3), STEP)
    assert mission.update(at(spot), STEP)
    assert not mission.update(at([0, 0, -20]), STEP)
    assert mission.finished


def test_surveys_a_small_world(drone):
    size = round(40 / CELL)
    flat = np.zeros((size, size))
    color = np.full((size, size, 3), 100, dtype=np.uint8)
    color[300:340, 500:540] = 255  # a white square of 2 x 2 m, its middle at x 16 (north), y 26 (east)
    world = World(flat, flat.copy(), flat.astype(int), color, [])

    photo_map = PhotoMap(40)
    for _, position, rotation, photo in fly_survey(world, plan_route((0, 0, 40, 40), 20), drone):
        if photo is not None:
            photo_map.add(photo, position, rotation)
    assert not drone.armed
    assert drone.position == pytest.approx([0, 0, -20], abs=CLOSE_ENOUGH)  # back above home, where it lands
    assert photo_map.covered > 0.95  # only a thin strip at the edge can be missing
    rows, columns = np.nonzero(photo_map.picture[..., 0] > 200)
    assert (rows.mean() * MAP_CELL, columns.mean() * MAP_CELL) == pytest.approx((16, 26), abs=0.3)
