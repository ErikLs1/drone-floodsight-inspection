import math

import numpy as np
import pytest

from rotation import angles_from_rotation, rotation_from_angles, turn

UP = [0, 0, 1]
NOSE = [1, 0, 0]


def test_leaning_forward_pushes_forward():
    push = rotation_from_angles(roll=0, pitch=math.radians(30), yaw=0) @ UP
    assert push == pytest.approx([0.5, 0, 0.866], abs=0.001)


def test_leaning_right_pushes_right():
    push = rotation_from_angles(roll=math.radians(30), pitch=0, yaw=0) @ UP
    assert push == pytest.approx([0, -0.5, 0.866], abs=0.001)


def test_yaw_turns_the_nose_north():
    nose = rotation_from_angles(roll=0, pitch=0, yaw=math.radians(90)) @ NOSE
    assert nose == pytest.approx([0, 1, 0])


def test_angles_survive_the_round_trip():
    angles = (0.2, -0.3, 2.0)
    assert angles_from_rotation(rotation_from_angles(*angles)) == pytest.approx(angles)


def test_turning_in_small_steps():
    rotation = np.eye(3)
    for _ in range(100):
        rotation = turn(rotation, np.array([0, 0, math.radians(90)]), dt=0.01)
    assert rotation == pytest.approx(rotation_from_angles(0, 0, math.radians(90)))
