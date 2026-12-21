import numpy as np

from config import MAP_CELL, PHOTO_HEIGHT, PHOTO_WIDTH
from drone.sensors.camera import pixel_to_ground


class PhotoMap:
    """One picture of the area from above, put together from photos."""

    def __init__(self, size):
        """Start with an empty map.

        Args:
            size: Length of each side of the map, in m.
        """
        cells = round(size / MAP_CELL)
        self.picture = np.zeros((cells, cells, 3), dtype=np.uint8)  # row 0 is the south edge, black was never seen
        self.nearest = np.full((cells, cells), np.inf)  # m, from below the drone to the cell, in the photo used for it

    def add(self, photo, position, rotation):
        """Put one more photo on the map.

        Args:
            photo: Red, green and blue of every pixel.
            position: Where the drone was when it took the photo, in m, as PX4 estimates it.
            rotation: Rotation of the drone then, body to world.
        """
        rows, columns = np.mgrid[0:PHOTO_HEIGHT, 0:PHOTO_WIDTH]
        places = pixel_to_ground(columns, rows, position, rotation)[..., :2]
        north, east = np.moveaxis(np.floor(places / MAP_CELL).astype(int), -1, 0)
        sideways = np.linalg.norm(places - position[:2], axis=-1)
        cells = len(self.picture)
        inside = (north >= 0) & (north < cells) & (east >= 0) & (east < cells)
        north, east, sideways, colors = north[inside], east[inside], sideways[inside], photo[inside]

        better = sideways < self.nearest[north, east]  # seen more from above than in the photos before
        self.picture[north[better], east[better]] = colors[better]
        self.nearest[north[better], east[better]] = sideways[better]

    @property
    def covered(self):
        """How much of the map has been seen, from 0 to 1."""
        return np.isfinite(self.nearest).mean()
