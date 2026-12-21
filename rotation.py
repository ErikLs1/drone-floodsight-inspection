"""Rotations in 3D, in PX4's directions.

World axes: x = north, y = east, z = down.
Body axes (fixed to the drone): x = nose, y = right, z = the drone's own "down".

A rotation matrix R is a 3x3 table that turns body directions into world directions: world = R @ body.
"""

import math

import numpy as np


def rotation_from_angles(roll, pitch, yaw):
    """Build the rotation matrix of a drone that leans and faces a certain way.

    Args:
        roll: Leaning to the side in rad, positive = right side down.
        pitch: Leaning forward or back in rad, positive = nose up.
        yaw: Where the nose points in rad, 0 = north, positive = turning right, towards east.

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


def rotation_from_quaternion(quaternion):
    """Build the rotation matrix from a quaternion, the four numbers PX4 uses for a rotation.

    Args:
        quaternion: w, x, y and z, from the body to the world.

    Returns:
        A 3x3 rotation matrix.
    """
    w, x, y, z = np.asarray(quaternion, dtype=float) / np.linalg.norm(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )
