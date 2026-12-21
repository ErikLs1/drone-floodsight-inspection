import numpy as np

from config import CELL, PHOTO_HEIGHT, PHOTO_WIDTH
from drone.sensors.camera import pixel_rays

STEP = 0.1  # m, how far down the lines of sight go before looking again


def take_photo(world, position, rotation):
    """Take a photo of the world from under the drone.

    Args:
        world: The World.
        position: Where the drone is, in m.
        rotation: Rotation of the drone, body to world.

    Returns:
        The photo: red, green and blue from 0 to 255 for each row and column. Black is outside the world.
    """
    rows, columns = np.mgrid[0:PHOTO_HEIGHT, 0:PHOTO_WIDTH]
    rays = pixel_rays(columns.ravel(), rows.ravel(), rotation)
    photo = np.zeros((PHOTO_HEIGHT * PHOTO_WIDTH, 3), dtype=np.uint8)
    searching = np.arange(len(photo))  # pixels that haven't hit anything yet
    cells_north, cells_east = world.surface.shape

    top = min(world.surface.max(), -position[2])
    for height in np.arange(top, -2 * STEP, -STEP):  # from the highest roof to just below the water
        points = position + rays[searching] * (-height - position[2])
        north, east = np.rint(points[:, 0] / CELL).astype(int), np.rint(points[:, 1] / CELL).astype(int)
        inside = (north >= 0) & (north < cells_north) & (east >= 0) & (east < cells_east)
        north, east = north * inside, east * inside
        hit = inside & (world.surface[north, east] >= height)
        photo[searching[hit]] = world.color[north[hit], east[hit]]
        searching = searching[~hit]
    return photo.reshape(PHOTO_HEIGHT, PHOTO_WIDTH, 3)
