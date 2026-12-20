"""Experiment, part 2: fly up, right and down. What happens if the roll controller is too slow?

Run: uv run python -m experiments.sideways
"""

import math

from plotly.subplots import make_subplots

from config import DRONE_MASS, DT, ROLL_KD, ROLL_KP
from drone.drone import Drone
from simulation.planar import State, step

WAYPOINTS = [(0.0, 5.0), (10.0, 5.0), (10.0, 2.0)]  # (x, z) in m: up, right, down
DURATION = 30.0  # s

# name: (kp, kd)
ROLL_GAINS = {
    "fast roll": (ROLL_KP, ROLL_KD),
    "slow roll": (0.04, 0.02),
}
COLORS = ("royalblue", "orangered")  # one per controller


def reached(state, target_x, target_z):
    """True if the drone is close to the waypoint (0.3 m) and almost standing still (0.5 m/s)."""
    distance = math.hypot(target_x - state.x, target_z - state.z)
    speed = math.hypot(state.vx, state.vz)
    return distance < 0.3 and speed < 0.5


def fly(roll_kp, roll_kd):
    """Fly through all the waypoints.

    Args:
        roll_kp, roll_kd: Gains of the roll controller.

    Returns:
        A list with the State at every time step.
    """
    drone = Drone(roll_kp, roll_kd)
    state = State()
    states = [state]
    current = 0  # which waypoint we are flying to
    for _ in range(round(DURATION / DT)):
        target_x, target_z = WAYPOINTS[current]
        if reached(state, target_x, target_z) and current < len(WAYPOINTS) - 1:
            current += 1

        # The drone decides, then the world reacts.
        left, right = drone.control(state, target_x, target_z, DT)
        state = step(state, left, right, DRONE_MASS, DT)
        states.append(state)
    return states


def main():
    """Fly with a fast and a slow roll controller, print the results and plot both flights over time."""
    titles = ("Sideways position: the target is 10 m", "Height: first 5 m, then 2 m", "Roll: above 0 = leaning right")
    fig = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.08, subplot_titles=titles)
    for (name, gains), color in zip(ROLL_GAINS.items(), COLORS, strict=True):
        states = fly(*gains)
        times = [i * DT for i in range(len(states))]
        rolls = [math.degrees(s.roll) for s in states]
        end = states[-1]
        print(f"{name}: ends at x {end.x:5.2f} m, z {end.z:4.2f} m, biggest roll {max(map(abs, rolls)):4.1f}°")

        rows = ([s.x for s in states], [s.z for s in states], rolls)
        for row, values in enumerate(rows, start=1):
            # One legend entry per controller, which shows or hides its line in all three plots.
            fig.add_scatter(
                x=times, y=values, name=name, legendgroup=name, showlegend=row == 1, line_color=color, row=row, col=1
            )
    fig.add_hline(y=10, line_dash="dash", row=1, col=1)
    fig.add_hline(y=0, line_dash="dash", row=3, col=1)
    fig.update_yaxes(title="x (m)", row=1, col=1)
    fig.update_yaxes(title="height (m)", row=2, col=1)
    fig.update_yaxes(title="roll (°)", row=3, col=1)
    fig.update_xaxes(title="time (s)", row=3, col=1)
    fig.show()


if __name__ == "__main__":
    main()
