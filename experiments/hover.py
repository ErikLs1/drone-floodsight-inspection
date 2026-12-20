import plotly.graph_objects as go

from config import DRONE_MASS, DT, HOVER_THRUST, THRUST_KD, THRUST_KI, THRUST_KP
from drone.flight.pid import PID
from simulation.vertical import step

TARGET = 10.0  # m
DURATION = 30.0  # s
EXTRA_LOAD = 0.2  # kg, the controller does not know about it

# name: (kp, ki, kd)
CONTROLLERS = {
    "P": (THRUST_KP, 0.0, 0.0),
    "PD": (THRUST_KP, 0.0, THRUST_KD),
    "PID": (THRUST_KP, THRUST_KI, THRUST_KD),
}


def fly(kp, ki, kd, real_mass):
    """Fly from the ground to the target height.

    Args:
        kp, ki, kd: Gains of the thrust controller.
        real_mass: What the drone really weighs, in kg. The controller always expects DRONE_MASS.

    Returns:
        A list of times (s) and a list of heights (m), one value per time step.
    """
    thrust_pid = PID(kp, ki, kd, -HOVER_THRUST, HOVER_THRUST)
    z, v = 0.0, 0.0
    times, heights = [0.0], [z]
    for i in range(round(DURATION / DT)):
        thrust = HOVER_THRUST + thrust_pid.update(TARGET - z, v, DT)
        z, v = step(z, v, thrust, real_mass, DT)
        times.append((i + 1) * DT)
        heights.append(z)
    return times, heights


def main():
    """Fly every controller with and without the extra load, print the results and plot them."""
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
