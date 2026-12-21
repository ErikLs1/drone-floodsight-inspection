import math

import numpy as np

from config import FIELD_OF_VIEW, PHOTO_HEIGHT, PHOTO_WIDTH

FOCAL_LENGTH = PHOTO_WIDTH / 2 / math.tan(FIELD_OF_VIEW / 2)  # pixels


def pixel_rays(column, row, rotation):
    """Which way each pixel looks, for a camera that looks straight down under the drone.

    Args:
        column: Pixels from the left edge of the photo, one number or an array.
        row: Pixels from the top edge of the photo, which is where the nose points.
        rotation: Rotation of the drone, body to world.

    Returns:
        How far the line of sight goes north, east and down for every metre down.
    """
    right = (column - (PHOTO_WIDTH - 1) / 2) / FOCAL_LENGTH
    back = (row - (PHOTO_HEIGHT - 1) / 2) / FOCAL_LENGTH
    body = np.stack([-back, right, np.ones_like(right)], axis=-1)
    world = body @ rotation.T
    return world / world[..., 2:]


def pixel_to_ground(column, row, position, rotation, height=0.0):
    """Find the place in the world that a pixel shows.

    Args:
        column, row: The pixel, one or an array.
        position: Position of the drone, in m.
        rotation: Rotation of the drone, body to world.
        height: Height of what the pixel shows, in m. 0 is the water level.

    Returns:
        The x, y and z of that place, in m.
    """
    return position + pixel_rays(column, row, rotation) * (-height - position[2])
