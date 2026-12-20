import numpy as np

from config import CELL, PHOTO_HEIGHT, PHOTO_WIDTH
from drone.sensors.camera import pixel_rays

STEP = 0.1  # m, how far down the lines of sight go before looking again


def take_photo(world, state):
    """Take a photo of the world from under the drone.

    Args:
        world: The World.
        state: The true state of the drone.

    Returns:
        The photo: red, green and blue from 0 to 255 for each row and column. Black is outside the world.
    """
    rows, columns = np.mgrid[0:PHOTO_HEIGHT, 0:PHOTO_WIDTH]
    rays = pixel_rays(columns.ravel(), rows.ravel(), state.rotation)
    photo = np.zeros((PHOTO_HEIGHT * PHOTO_WIDTH, 3), dtype=np.uint8)
    searching = np.arange(len(photo))  # pixels that haven't hit anything yet
    cells_north, cells_east = world.surface.shape

    top = min(world.surface.max(), state.position[2])
    for height in np.arange(top, -2 * STEP, -STEP):  # from the highest roof to just below the water
        points = state.position + rays[searching] * (state.position[2] - height)
        x, y = np.rint(points[:, 0] / CELL).astype(int), np.rint(points[:, 1] / CELL).astype(int)
        inside = (x >= 0) & (x < cells_east) & (y >= 0) & (y < cells_north)
        x, y = x * inside, y * inside
        hit = inside & (world.surface[y, x] >= height)
        photo[searching[hit]] = world.color[y[hit], x[hit]]
        searching = searching[~hit]
    return photo.reshape(PHOTO_HEIGHT, PHOTO_WIDTH, 3)
