"""Part 6: look at the flooded neighbourhood from above and in 3D.

Run: uv run python -m experiments.world
"""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from config import CELL, WORLD_SIZE
from simulation.world import Kind, build_world

SEED = 7
MAP_STEP = 2  # show every 2nd cell on the map
SCENE_STEP = 6  # show every 6th cell in 3D, or the browser gets slow
WALL = (206, 198, 182)


def draw_scene(world):
    """Turn the world into a 3D surface with the right colors. Plotly wants up as positive z, so the axes are east,
    north and height here."""
    heights = world.surface[::SCENE_STEP, ::SCENE_STEP]
    colors = world.color[::SCENE_STEP, ::SCENE_STEP].reshape(-1, 3)
    house = np.isin(world.kind[::SCENE_STEP, ::SCENE_STEP], (Kind.HOUSE, Kind.FLOODED_HOUSE)).ravel()
    along = np.arange(heights.shape[0]) * CELL * SCENE_STEP
    east, north = np.meshgrid(along, along)

    # Every square between four points becomes two triangles.
    points = np.arange(heights.size).reshape(heights.shape)
    a, b, c, d = points[:-1, :-1], points[:-1, 1:], points[1:, 1:], points[1:, :-1]
    triangles = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    triangle_colors = colors[triangles].mean(axis=1)
    triangle_colors[house[triangles].any(axis=1) & ~house[triangles].all(axis=1)] = WALL
    i, j, k = triangles.T
    return go.Mesh3d(
        x=east.ravel(),
        y=north.ravel(),
        z=heights.ravel(),
        i=i,
        j=j,
        k=k,
        facecolor=triangle_colors.astype(np.uint8),
        lighting={"ambient": 1, "diffuse": 0, "specular": 0},  # the sun is already in the colors
        hoverinfo="skip",
    )


def main():
    """Print how bad the flood is and show the world."""
    world = build_world(SEED)
    flooded = sum(house.flooded for house in world.houses)
    print(f"{np.mean(world.ground < 0):.0%} of the land is under water")
    print(f"{flooded} of {len(world.houses)} houses have water at their walls")

    fig = make_subplots(
        rows=1, cols=2, specs=[[{"type": "xy"}, {"type": "scene"}]], subplot_titles=("From above", "In 3D")
    )
    size = CELL * MAP_STEP
    fig.add_trace(go.Image(z=world.color[::MAP_STEP, ::MAP_STEP], dx=size, dy=size, hoverinfo="x+y"), row=1, col=1)
    fig.add_trace(draw_scene(world), row=1, col=2)
    fig.update_xaxes(title="y, east (m)", range=[0, WORLD_SIZE], row=1, col=1)
    fig.update_yaxes(
        title="x, north (m)", range=[0, WORLD_SIZE], row=1, col=1
    )  # go.Image would put north at the bottom
    hidden = {"visible": False}
    fig.update_scenes(
        aspectmode="data", xaxis=hidden, yaxis=hidden, zaxis=hidden, camera_eye={"x": -0.9, "y": -0.9, "z": 0.6}
    )
    fig.update_layout(height=750)
    fig.show()


if __name__ == "__main__":
    main()
