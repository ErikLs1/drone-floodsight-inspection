"""Experiment, part 3: fly a square in 3D, with the nose pointing where the drone flies.

Run: uv run python -m experiments.square
"""

import math

import numpy as np
import plotly.graph_objects as go

from config import DRONE_MASS, DT
from drone.drone import Drone
from rotation import angles_from_rotation
from simulation.quad import State, step

# (x, y, z) in m and where the nose points in degrees
WAYPOINTS = [
    ((0, 0, 5), 0),
    ((10, 0, 5), 0),
    ((10, 10, 5), 90),
    ((0, 10, 5), 180),
    ((0, 0, 5), 270),
    ((0, 0, 1), 270),
]
DURATION = 45.0  # s
FRAME_TIME = 0.1  # s between two pictures of the animation
DRAWN_ARM = 1.0  # m, the drone is drawn five times bigger than it is, to see it lean


def reached(state, target, distance=0.3):
    """True if the drone is close to the waypoint (distance in m) and almost standing still (0.5 m/s)."""
    return np.linalg.norm(target - state.position) < distance and np.linalg.norm(state.velocity) < 0.5


def fly():
    """Fly through all the waypoints. Returns a list with the State at every time step."""
    drone = Drone()
    state = State()
    states = [state]
    current = 0  # which waypoint we are flying to
    for _ in range(round(DURATION / DT)):
        target, target_yaw = WAYPOINTS[current]
        if reached(state, target) and current < len(WAYPOINTS) - 1:
            current += 1

        motors = drone.control(state, target, math.radians(target_yaw), DT)
        state = step(state, motors, DRONE_MASS, DT)
        states.append(state)
    return states


def draw(states, i):
    """Draw the path so far, the drone's two arms and its nose at time step i."""
    state = states[i]
    path = np.array([s.position for s in states[: i + 1 : 10]])
    side = DRAWN_ARM / math.sqrt(2)
    # The corners in the body: front left, back right, (gap), front right, back left. R turns them into the world.
    gap = [np.nan] * 3
    body = np.array([[side, side, 0], [-side, -side, 0], gap, [side, -side, 0], [-side, side, 0]])
    arms = state.position + body @ state.rotation.T
    nose = np.array([state.position, state.position + state.rotation @ [DRAWN_ARM, 0, 0]])
    return [
        go.Scatter3d(x=path[:, 0], y=path[:, 1], z=path[:, 2], mode="lines", line={"color": "royalblue", "width": 3}),
        go.Scatter3d(
            x=arms[:, 0], y=arms[:, 1], z=arms[:, 2], mode="lines+markers", line={"color": "black", "width": 6}
        ),
        go.Scatter3d(x=nose[:, 0], y=nose[:, 1], z=nose[:, 2], mode="lines", line={"color": "red", "width": 8}),
    ]


def build_figure(states):
    """Turn the flight into an animated 3D figure."""
    corners = np.array([target for target, _ in WAYPOINTS])
    targets = go.Scatter3d(
        x=corners[:, 0], y=corners[:, 1], z=corners[:, 2], mode="markers", marker={"size": 4, "color": "gray"}
    )
    frames = [
        go.Frame(data=draw(states, i), traces=[0, 1, 2], name=f"{i * DT:.1f}")
        for i in range(0, len(states), round(FRAME_TIME / DT))
    ]
    fig = go.Figure(data=[*draw(states, 0), targets], frames=frames)

    play = {"frame": {"duration": FRAME_TIME * 1000}, "transition": {"duration": 0}, "fromcurrent": True}
    stop = {"frame": {"duration": 0}, "mode": "immediate"}
    buttons = [
        {"label": "Play", "method": "animate", "args": [None, play]},
        {"label": "Pause", "method": "animate", "args": [[None], stop]},
    ]
    steps = [{"label": f.name, "method": "animate", "args": [[f.name], stop]} for f in frames]
    fig.update_layout(
        title="Flying a square (red = nose)",
        showlegend=False,
        height=800,
        scene={
            "xaxis": {"range": [-2, 12], "title": "x, east (m)"},
            "yaxis": {"range": [-2, 12], "title": "y, north (m)"},
            "zaxis": {"range": [0, 7], "title": "height (m)"},
            "aspectmode": "data",
            "camera": {"eye": {"x": -1.3, "y": -1.5, "z": 0.9}},  # look from the south-west
        },
        updatemenus=[{"type": "buttons", "direction": "left", "buttons": buttons, "x": 0, "y": 1.05}],
        sliders=[{"steps": steps, "currentvalue": {"prefix": "time (s): "}}],
    )
    return fig


def main():
    """Fly the square, print the result and open the animation. Press Play to start it."""
    states = fly()
    x, y, z = states[-1].position
    roll, pitch, yaw = (math.degrees(angle) for angle in angles_from_rotation(states[-1].rotation))
    print(f"ends at x {x:.2f} m, y {y:.2f} m, height {z:.2f} m")
    print(f"roll {roll:.1f}°, pitch {pitch:.1f}°, yaw {yaw:.1f}°")
    build_figure(states).show(auto_play=False)


if __name__ == "__main__":
    main()
