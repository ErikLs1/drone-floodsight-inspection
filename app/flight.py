import numpy as np

from app.png import to_png
from config import PHOTO_HEIGHT, PHOTO_WIDTH, WORLD_SIZE
from drone.mission.photo_map import PhotoMap
from drone.mission.route import plan_route
from drone.sensors.camera import pixel_to_ground
from simulation.survey import fly_survey

LOWEST, HIGHEST = 20, 60  # m, above all roofs and trees, and low enough to see something
SMALLEST = 10  # m, for each side of the area


def check_request(request):
    """Read the area and the height from what the page sent.

    Args:
        request: Dictionary with "area" (south, west, north and east edge in m) and "height" (m).

    Returns:
        The area and the height.

    Raises:
        ValueError: If the drone can't fly that. The message says why.
    """
    try:
        south, west, north, east = (float(edge) for edge in request["area"])
        height = float(request["height"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("The area needs four numbers and the height one.") from None
    if not (0 <= south < north <= WORLD_SIZE and 0 <= west < east <= WORLD_SIZE):
        raise ValueError("The area must lie inside the map.")
    if min(north - south, east - west) < SMALLEST:
        raise ValueError(f"Choose a larger area: at least {SMALLEST} m on each side.")
    if not LOWEST <= height <= HIGHEST:
        raise ValueError(f"The height must be between {LOWEST} and {HIGHEST} m.")
    return (south, west, north, east), height


def fly(world, area, height, drone, pictures):
    """Fly a survey with PX4 and describe it step by step, for the page.

    Args:
        world: The World to photograph.
        area: South, west, north and east edge, in m.
        height: How high to fly, in m.
        drone: The drone as PX4 flies it.
        pictures: Dictionary that gets the photos and the growing photo map, as PNG files.

    Yields:
        Dictionaries: "frame" says where the drone is, "photo" that it took one.
    """
    photo_map = PhotoMap(WORLD_SIZE)
    photos = 0
    survey = fly_survey(world, plan_route(area, height), drone)
    try:
        for time, position, rotation, photo in survey:
            if photo is not None:
                photos += 1
                photo_map.add(photo, position, rotation)
                pictures[f"photo-{photos}"] = to_png(photo)
                pictures[f"map-{photos}"] = to_png(photo_map.picture[::-1])  # north at the top
                yield {"type": "photo", "time": round(time, 2), "number": photos}
            yield frame(time, position, rotation, drone.velocity)
    finally:
        survey.close()  # lands the drone when the page stops the flight


def frame(time, position, rotation, velocity):
    """Everything the page shows about the drone at one moment."""
    columns = np.array([0, PHOTO_WIDTH - 1, PHOTO_WIDTH - 1, 0])
    rows = np.array([0, 0, PHOTO_HEIGHT - 1, PHOTO_HEIGHT - 1])
    corners = pixel_to_ground(columns, rows, position, rotation)
    return {
        "type": "frame",
        "time": round(time, 2),
        "position": position.round(3).tolist(),
        "rotation": rotation.round(4).tolist(),
        "speed": round(float(np.linalg.norm(velocity)), 2),
        "corners": corners.round(2).tolist(),
    }
