"""Experiment, part 4: what do the sensors say while the drone flies the square?

Run: uv run python -m experiments.sensors
"""

import numpy as np
from plotly.subplots import make_subplots

from config import DT
from drone.sensors.barometer import Barometer
from drone.sensors.gps import GPS
from drone.sensors.imu import IMU
from drone.sensors.magnetometer import Magnetometer
from experiments.square import fly
from rotation import angles_from_rotation, turn

GPS_LOST = (15, 20)  # s, no satellites between these times


def measure(states, seed=1):
    """Let all the sensors look at a flight.

    Args:
        states: The true state at every time step.
        seed: The same seed gives the same noise.

    Returns:
        Four lists of (time, value): GPS x, barometer height, magnetometer yaw, and yaw from adding up the gyroscope.
    """
    rng = np.random.default_rng(seed)
    gps, barometer, magnetometer, imu = GPS(rng), Barometer(rng), Magnetometer(rng), IMU(rng)
    gps_x, heights, compass, gyro_yaw = [], [], [], []

    rotation = states[0].rotation  # where the gyroscope thinks we are facing
    for i, state in enumerate(states):
        t = i * DT
        fix = gps.read(state, signal=not GPS_LOST[0] <= t < GPS_LOST[1])
        if fix is not None:
            position, _ = fix
            gps_x.append((t, position[0]))

        height = barometer.read(state)
        if height is not None:
            heights.append((t, height))

        yaw = magnetometer.read(state)
        if yaw is not None:
            compass.append((t, yaw))

        gyro, _ = imu.read(state)
        rotation = turn(rotation, gyro, DT)
        gyro_yaw.append((t, angles_from_rotation(rotation)[2]))
    return gps_x, heights, compass, gyro_yaw


def to_degrees(readings):
    """Turn (time, rad) into times and degrees, without jumps from 180 to -180."""
    times, angles = zip(*readings, strict=True)
    return times, np.degrees(np.unwrap(angles))


def main():
    """Print how wrong the sensors are and plot them next to the truth."""
    states = fly()
    times = [i * DT for i in range(len(states))]
    gps_x, heights, compass, gyro_yaw = measure(states)
    true_yaw = to_degrees([(t, angles_from_rotation(s.rotation)[2]) for t, s in zip(times, states, strict=True)])

    height_errors = [height - states[round(t / DT)].position[2] for t, height in heights]
    print(f"barometer: typical error {np.std(height_errors):.2f} m, average error {np.mean(height_errors):.2f} m")
    drift = to_degrees(gyro_yaw)[1][-1] - true_yaw[1][-1]
    print(f"gyroscope: after {times[-1]:.0f} s the yaw is wrong by {drift:.0f}°")

    titles = ("Position x: GPS", "Height: barometer", "Yaw: magnetometer and gyroscope")
    fig = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.08, subplot_titles=titles)
    dots, truth = {"mode": "markers", "marker_size": 4}, {"mode": "lines", "line_color": "black"}
    fig.add_scatter(x=[t for t, _ in gps_x], y=[x for _, x in gps_x], name="GPS", row=1, col=1, **dots)
    fig.add_scatter(x=times, y=[s.position[0] for s in states], name="truth", row=1, col=1, **truth)
    fig.add_vrect(*GPS_LOST, fillcolor="gray", opacity=0.2, line_width=0, row=1, col=1)

    fig.add_scatter(x=[t for t, _ in heights], y=[h for _, h in heights], name="barometer", row=2, col=1, **dots)
    fig.add_scatter(x=times, y=[s.position[2] for s in states], showlegend=False, row=2, col=1, **truth)

    for name, (x, y) in {"magnetometer": to_degrees(compass), "gyroscope, added up": to_degrees(gyro_yaw)}.items():
        fig.add_scatter(x=x, y=y, name=name, row=3, col=1, **dots)
    fig.add_scatter(x=true_yaw[0], y=true_yaw[1], showlegend=False, row=3, col=1, **truth)

    fig.update_yaxes(title="x (m)", row=1, col=1)
    fig.update_yaxes(title="height (m)", row=2, col=1)
    fig.update_yaxes(title="yaw (°)", row=3, col=1)
    fig.update_xaxes(title="time (s)", row=3, col=1)
    fig.show()


if __name__ == "__main__":
    main()
