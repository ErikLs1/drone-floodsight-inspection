import math

import numpy as np
import pytest

from config import CELL, FIELD_OF_VIEW, PHOTO_HEIGHT, PHOTO_WIDTH
from drone.sensors.camera import pixel_to_ground
from rotation import rotation_from_angles
from simulation.photo import take_photo
from simulation.world import World

MIDDLE = (PHOTO_WIDTH - 1) / 2, (PHOTO_HEIGHT - 1) / 2
ABOVE = np.array([20.0, 20.0, -15.0])  # 15 m above the middle of the empty world


def empty_world():
    """40 x 40 m of flat black ground."""
    size = round(40 / CELL)
    flat = np.zeros((size, size))
    return World(flat, flat.copy(), flat.astype(int), np.zeros((size, size, 3), dtype=np.uint8), [])


def test_the_middle_pixel_shows_what_is_straight_below():
    spot = pixel_to_ground(*MIDDLE, np.array([3.0, 4.0, -20.0]), np.eye(3))
    assert spot == pytest.approx([3, 4, 0])


def test_the_field_of_view_is_as_wide_as_promised():
    left, right = (pixel_to_ground(c, MIDDLE[1], np.array([0, 0, -20.0]), np.eye(3)) for c in (0, PHOTO_WIDTH - 1))
    assert math.dist(left, right) == pytest.approx(2 * 20 * math.tan(FIELD_OF_VIEW / 2), rel=0.01)


def test_the_top_of_the_photo_is_where_the_nose_points():
    east = rotation_from_angles(0, 0, math.radians(90))
    top = pixel_to_ground(MIDDLE[0], 0, np.array([0, 0, -20.0]), east)
    right = pixel_to_ground(PHOTO_WIDTH - 1, MIDDLE[1], np.array([0, 0, -20.0]), east)
    assert top[1] > 5 and top[0] == pytest.approx(0)
    assert right[0] < -5 and right[1] == pytest.approx(0)  # nose east, so the right side is south


def test_leaning_forward_makes_the_camera_look_back():
    nose_down = rotation_from_angles(0, math.radians(-20), 0)
    spot = pixel_to_ground(*MIDDLE, np.array([0, 0, -20.0]), nose_down)
    assert spot[0] == pytest.approx(-20 * math.tan(math.radians(20)))


@pytest.mark.parametrize("angles", [(0, 0, 0), (10, -15, 40)])
def test_a_spot_in_the_photo_leads_back_to_its_place(angles):
    world = empty_world()
    x, y = 22.0, 17.0
    row, column = round(x / CELL), round(y / CELL)
    world.color[row - 2 : row + 3, column - 2 : column + 3] = 255
    rotation = rotation_from_angles(*np.radians(angles))
    rows, columns = np.nonzero(take_photo(world, ABOVE, rotation)[..., 0])
    spot = pixel_to_ground(columns.mean(), rows.mean(), ABOVE, rotation)
    assert spot == pytest.approx([x, y, 0], abs=0.05)


def test_a_house_hides_the_ground_behind_it():
    world = empty_world()
    world.color[:] = 255
    house = (slice(500, 540), slice(380, 420))  # 2 x 2 m, 5 m north of the drone
    world.color[house] = 0
    flat = (take_photo(world, ABOVE, np.eye(3))[..., 0] == 0).sum()
    world.surface[house] = 5
    tall = (take_photo(world, ABOVE, np.eye(3))[..., 0] == 0).sum()
    assert tall > 1.5 * flat
