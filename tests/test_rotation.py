import math

import numpy as np
import pytest

from rotation import rotation_from_angles, rotation_from_quaternion

NOSE = [1, 0, 0]
UP = [0, 0, -1]  # the way the propellers push


def test_yaw_turns_the_nose_east():
    nose = rotation_from_angles(roll=0, pitch=0, yaw=math.radians(90)) @ NOSE
    assert nose == pytest.approx([0, 1, 0])


def test_pitching_up_lifts_the_nose():
    nose = rotation_from_angles(roll=0, pitch=math.radians(30), yaw=0) @ NOSE
    assert nose == pytest.approx([0.866, 0, -0.5], abs=0.001)


def test_rolling_right_pushes_right():
    push = rotation_from_angles(roll=math.radians(30), pitch=0, yaw=0) @ UP
    assert push == pytest.approx([0, 0.5, -0.866], abs=0.001)


def test_quaternion_gives_the_same_rotation_as_the_angles():
    yaw = math.radians(90)
    quaternion = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]  # a turn around the down axis
    assert rotation_from_quaternion(quaternion) == pytest.approx(rotation_from_angles(0, 0, yaw))
    assert rotation_from_quaternion([1, 0, 0, 0]) == pytest.approx(np.eye(3))
