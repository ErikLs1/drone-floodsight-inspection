"""Animation, part 2: watch the drone lean and fly, with a fast and a slow roll controller.

Run: uv run python -m experiments.watch_sideways
"""

import math

import plotly.graph_objects as go
from plotly.subplots import make_subplots

from config import DT
from experiments.sideways import COLORS, ROLL_GAINS, WAYPOINTS, fly

DURATION = 20.0  # s, how much of the flight to show
FRAME_TIME = 0.1  # s between two pictures
HALF_WIDTH = 0.6  # m, the drone is drawn three times bigger than it is, to see it lean
PUSH_LENGTH = 1.5  # m, length of the line that shows where the motors push


def draw(states, i, color):
    """Draw the drone at time step i.

    Args:
        states: All states of the flight.
        i: Which time step to draw.
        color: Color of the drone and its path.

    Returns:
        Three lines: the path so far, the direction the motors push, and the drone itself.
    """
    drone = states[i]
    right_x, right_z = math.cos(drone.roll), -math.sin(drone.roll)  # from the centre to the right motor
    up_x, up_z = math.sin(drone.roll), math.cos(drone.roll)  # the drone's own "up"

    path = go.Scatter(
        x=[s.x for s in states[: i + 1 : 10]], y=[s.z for s in states[: i + 1 : 10]], mode="lines", line_color=color
    )
    push = go.Scatter(
        x=[drone.x, drone.x + PUSH_LENGTH * up_x],
        y=[drone.z, drone.z + PUSH_LENGTH * up_z],
        mode="lines",
        line={"color": "gray", "dash": "dot"},
    )
    body = go.Scatter(
        x=[drone.x - HALF_WIDTH * right_x, drone.x + HALF_WIDTH * right_x],
        y=[drone.z - HALF_WIDTH * right_z, drone.z + HALF_WIDTH * right_z],
        mode="lines+markers",
        line={"color": color, "width": 5},
        marker_size=10,
    )
    return [path, push, body]


def build_figure():
    """Fly both drones and turn the flights into one animated figure."""
    flights = [fly(*gains) for gains in ROLL_GAINS.values()]
    fig = make_subplots(rows=2, cols=1, subplot_titles=list(ROLL_GAINS), vertical_spacing=0.18)

    for row, (states, color) in enumerate(zip(flights, COLORS, strict=True), start=1):
        for line in draw(states, 0, color):
            fig.add_trace(line, row=row, col=1)
    moving = list(range(len(fig.data)))  # these lines change in every frame, the targets below don't
    for row in (1, 2):
        target_x, target_z = zip(*WAYPOINTS, strict=True)
        fig.add_scatter(
            x=target_x, y=target_z, mode="markers", marker={"symbol": "x", "color": "black"}, row=row, col=1
        )

    frames = []
    for i in range(0, round(DURATION / DT) + 1, round(FRAME_TIME / DT)):
        lines = [line for states, color in zip(flights, COLORS, strict=True) for line in draw(states, i, color)]
        frames.append(go.Frame(data=lines, traces=moving, name=f"{i * DT:.1f}"))
    fig.frames = frames

    play = {
        "frame": {"duration": FRAME_TIME * 1000, "redraw": False},
        "transition": {"duration": 0},
        "fromcurrent": True,
    }
    stop = {"frame": {"duration": 0, "redraw": False}, "mode": "immediate"}
    buttons = [
        {"label": "Play", "method": "animate", "args": [None, play]},
        {"label": "Pause", "method": "animate", "args": [[None], stop]},
    ]
    steps = [{"label": f.name, "method": "animate", "args": [[f.name], stop]} for f in frames]
    fig.update_layout(
        showlegend=False,
        height=900,
        updatemenus=[{"type": "buttons", "direction": "left", "buttons": buttons, "x": 0, "y": 1.12}],
        sliders=[{"steps": steps, "currentvalue": {"prefix": "time (s): "}}],
    )
    for row in (1, 2):
        # The same scale in both directions, so that the angles look right.
        fig.update_xaxes(range=[-1.5, 14.5], title="x (m)", row=row, col=1)
        fig.update_yaxes(range=[0, 8], title="height (m)", scaleanchor="x" if row == 1 else "x2", row=row, col=1)
    return fig


def main():
    """Open the animation in the browser. Press Play to start it."""
    build_figure().show(auto_play=False)


if __name__ == "__main__":
    main()
