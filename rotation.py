"""Rotations in 3D, used by both the drone and the simulation.

World axes: x = east, y = north, z = up.
Body axes (fixed to the drone): x = nose, y = left, z = the drone's own "up".

A rotation matrix R is a 3x3 table that turns body directions into world directions: world = R @ body.
"""

import math

import numpy as np


def rotation_from_angles(roll, pitch, yaw):
    """Build the rotation matrix of a drone that leans and faces a certain way.

    Args:
        roll: Leaning to the side in rad, positive = right.
        pitch: Leaning forward or back in rad, positive = forward.
        yaw: Where the nose points in rad, 0 = east, positive = turning left.

    Returns:
        A 3x3 rotation matrix.
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    around_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    around_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    around_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return around_z @ around_y @ around_x


def angles_from_rotation(rotation):
    """The other way around: read roll, pitch and yaw (in rad) from a rotation matrix."""
    roll = math.atan2(rotation[2, 1], rotation[2, 2])
    pitch = math.asin(min(max(-rotation[2, 0], -1.0), 1.0))  # rounding can push it just past 1
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return roll, pitch, yaw


def turn(rotation, spin, dt):
    """Turn a little further, with Rodrigues' formula.

    Args:
        rotation: The rotation matrix now.
        spin: How fast the drone turns around its own x, y and z axis, in rad/s.
        dt: For how long, in seconds.

    Returns:
        The new rotation matrix.
    """
    speed = np.linalg.norm(spin)
    if speed == 0:
        return rotation
    angle = speed * dt
    x, y, z = spin / speed  # the axis it turns around
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return rotation @ (np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * cross @ cross)
