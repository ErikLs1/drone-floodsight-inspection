"""Experiment, part 7: three photos of the neighbourhood, and which piece of the ground each one shows.

Run: uv run python -m experiments.camera
"""

import math

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from config import CELL, PHOTO_HEIGHT, PHOTO_WIDTH, WORLD_SIZE
from drone.sensors.camera import FOCAL_LENGTH, pixel_to_ground
from rotation import rotation_from_angles
from simulation.photo import take_photo
from simulation.world import build_world

SEED = 7
MAP_STEP = 3  # show every 3rd cell on the map

# name: where the drone is (m, z = down), how far it leans forward (degrees), and a color
PHOTOS = {
    "20 m high": ((52, 68, -20), 0, "yellow"),
    "40 m high": ((52, 68, -40), 0, "cyan"),
    "20 m high, leaning 20° forward": ((52, 68, -20), 20, "magenta"),
}


def footprint(position, rotation):
    """The corners of the piece of ground in the photo, with the first one again at the end."""
    columns = np.array([0, PHOTO_WIDTH - 1, PHOTO_WIDTH - 1, 0, 0])
    rows = np.array([0, 0, PHOTO_HEIGHT - 1, PHOTO_HEIGHT - 1, 0])
    return pixel_to_ground(columns, rows, position, rotation)


def main():
    """Take the photos, print their size on the ground and show them next to the map."""
    world = build_world(SEED)
    fig = make_subplots(rows=2, cols=2, subplot_titles=["Map", *PHOTOS], horizontal_spacing=0.06, vertical_spacing=0.12)
    size = CELL * MAP_STEP
    fig.add_trace(go.Image(z=world.color[::MAP_STEP, ::MAP_STEP], dx=size, dy=size, hoverinfo="x+y"), row=1, col=1)
    fig.update_xaxes(title="y, east (m)", range=[0, WORLD_SIZE], row=1, col=1)
    fig.update_yaxes(
        title="x, north (m)", range=[0, WORLD_SIZE], row=1, col=1
    )  # go.Image would put north at the bottom

    for i, (name, (position, pitch, color)) in enumerate(PHOTOS.items(), start=1):
        position = np.array(position, dtype=float)
        rotation = rotation_from_angles(0, -math.radians(pitch), 0)  # leaning forward = nose down, facing north
        corners = footprint(position, rotation)
        width, middle = math.dist(corners[2], corners[3]), corners[:4].mean(axis=0)
        print(
            f"{name}: {width:.0f} m wide at the bottom edge, middle at x {middle[0]:.0f}, y {middle[1]:.0f}", end=", "
        )
        print(f"{-position[2] / FOCAL_LENGTH * 100:.1f} cm per pixel straight below the drone")

        row, col = divmod(i, 2)
        fig.add_trace(go.Image(z=take_photo(world, position, rotation), hoverinfo="x+y"), row=row + 1, col=col + 1)
        fig.add_scatter(x=corners[:, 1], y=corners[:, 0], mode="lines", line_color=color, name=name, row=1, col=1)
    fig.update_layout(height=950)
    fig.show()


if __name__ == "__main__":
    main()
