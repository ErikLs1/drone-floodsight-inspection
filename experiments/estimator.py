"""Experiment, part 5: the drone flies the square on its sensors only. What happens when GPS disappears?

Run: uv run python -m experiments.estimator
"""

import math

import numpy as np
from plotly.subplots import make_subplots

from config import DRONE_MASS, DT
from drone.drone import Drone
from drone.navigation.estimator import Estimator
from drone.sensors.sensors import Sensors
from experiments.square import DURATION, WAYPOINTS, reached
from simulation.quad import State, step

STAND_STILL = 3.0  # s before take-off, to measure the bias of the gyroscope
CLOSE_ENOUGH = 0.5  # m, with these sensors the drone can't hit a waypoint much better

# name: between which times there is no GPS, in s
FLIGHTS = {
    "GPS lost for 5 s": (15, 20),
    "GPS lost for good": (15, math.inf),
}


def fly(gps_lost, seed=1):
    """Fly the square. The drone only sees its sensors, never the true state.

    Args:
        gps_lost: Start and end of the time without GPS, in s.
        seed: The same seed gives the same noise.

    Returns:
        The true State and the Estimate at every time step.
    """
    state = State()
    sensors = Sensors(seed)
    estimator = Estimator([sensors.read(state).gyro for _ in range(round(STAND_STILL / DT))])
    drone = Drone()

    states, estimates = [], []
    current = 0  # which waypoint we are flying to
    for i in range(round(DURATION / DT)):
        readings = sensors.read(state, gps_signal=not gps_lost[0] <= i * DT < gps_lost[1])
        estimate = estimator.update(readings, DT)
        states.append(state)
        estimates.append(estimate)

        target, target_yaw = WAYPOINTS[current]
        if reached(estimate, target, CLOSE_ENOUGH) and current < len(WAYPOINTS) - 1:
            current += 1
        motors = drone.control(estimate, target, math.radians(target_yaw), DT)
        state = step(state, motors, DRONE_MASS, DT)
    return states, estimates


def main():
    """Fly with a short and an endless GPS loss, print the errors and plot them."""
    fig = make_subplots(rows=2, cols=1, vertical_spacing=0.12, subplot_titles=list(FLIGHTS))
    for row, (name, gps_lost) in enumerate(FLIGHTS.items(), start=1):
        states, estimates = fly(gps_lost)
        times = [i * DT for i in range(len(states))]
        errors = np.array([np.linalg.norm(e.position - s.position) for s, e in zip(states, estimates, strict=True)])
        uncertainty = [np.linalg.norm(e.uncertainty) for e in estimates]

        before = round(gps_lost[0] / DT)
        print(f"{name}: typical error with GPS {np.median(errors[:before]):.2f} m", end=", ")
        print(f"largest after losing it {errors[before:].max():.1f} m, at the end {errors[-1]:.1f} m")

        fig.add_scatter(x=times, y=errors, name="real error", line_color="crimson", showlegend=row == 1, row=row, col=1)
        fig.add_scatter(
            x=times,
            y=uncertainty,
            name="what the drone expects",
            line_color="gray",
            showlegend=row == 1,
            row=row,
            col=1,
        )
        fig.add_vrect(
            gps_lost[0], min(gps_lost[1], DURATION), fillcolor="gray", opacity=0.2, line_width=0, row=row, col=1
        )
        fig.update_yaxes(title="position error (m)", row=row, col=1)
        fig.update_xaxes(title="time (s)", row=row, col=1)
    fig.show()


if __name__ == "__main__":
    main()
