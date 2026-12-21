import math

import numpy as np

from config import FIELD_OF_VIEW, PHOTO_HEIGHT, PHOTO_OVERLAP, PHOTO_WIDTH


def plan_route(area, height):
    """Plan where to take photos so that together they show the whole area.

    The drone flies lanes to the north and back to the south, with its nose always pointing north.

    Args:
        area: South, west, north and east edge of the area, in m.
        height: How high to fly, in m.

    Returns:
        The places to take a photo, in flying order: x, y and z in m.
    """
    south, west, north, east = area
    across = 2 * height * math.tan(FIELD_OF_VIEW / 2)  # m of ground in a photo, from west to east
    ahead = across * PHOTO_HEIGHT / PHOTO_WIDTH  # m of ground in a photo, from south to north

    route = []
    for lane, y in enumerate(spread(west, east, across)):
        stops = spread(south, north, ahead)
        if lane % 2 == 1:
            stops = stops[::-1]  # every second lane goes back
        route += [np.array([x, y, -height]) for x in stops]
    return route


def spread(start, end, size):
    """Spread photos evenly from start to end, with enough overlap.

    Args:
        start, end: The edges to cover, in m.
        size: How much one photo covers, in m.

    Returns:
        The middle of each photo, in m.
    """
    if size >= end - start:
        return np.array([(start + end) / 2])
    gap = size * (1 - PHOTO_OVERLAP)
    count = math.ceil((end - start - size) / gap) + 1
    return np.linspace(start + size / 2, end - size / 2, count)
