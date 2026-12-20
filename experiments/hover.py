import plotly.graph_objects as go

from config import DRONE_MASS, DT, HEIGHT_KD, HEIGHT_KI, HEIGHT_KP, HOVER_THRUST, MAX_THRUST
from drone.flight.pid import HeightPID
from simulation.vertical import step

TARGET = 10.0  # m
DURATION = 30.0  # s
EXTRA_LOAD = 0.2  # kg, the controller does not know about it

CONTROLLERS = {
    "P": (HEIGHT_KP, 0.0, 0.0),
    "PD": (HEIGHT_KP, 0.0, HEIGHT_KD),
    "PID": (HEIGHT_KP, HEIGHT_KI, HEIGHT_KD),
}


def fly(kp, ki, kd, real_mass):
    """Fly from the ground to the target. Returns the times and heights."""
    pid = HeightPID(kp, ki, kd, HOVER_THRUST, MAX_THRUST)
    z, v = 0.0, 0.0
    times, heights = [0.0], [z]
    for i in range(round(DURATION / DT)):
        thrust = pid.update(TARGET, z, v, DT)
        z, v = step(z, v, thrust, real_mass, DT)
        times.append((i + 1) * DT)
        heights.append(z)
    return times, heights


def main():
    fig = go.Figure()
    for real_mass in (DRONE_MASS, DRONE_MASS + EXTRA_LOAD):
        for name, gains in CONTROLLERS.items():
            times, heights = fly(*gains, real_mass)
            overshoot = max(heights) - TARGET
            print(f"{name:3}  mass {real_mass} kg  overshoot {overshoot:5.2f} m  final height {heights[-1]:5.2f} m")
            fig.add_scatter(x=times, y=heights, name=f"{name}, {real_mass} kg")
    fig.add_hline(y=TARGET, line_dash="dash")
    fig.update_layout(title="Climbing to 10 m", xaxis_title="time (s)", yaxis_title="height (m)")
    fig.show()


if __name__ == "__main__":
    main()
