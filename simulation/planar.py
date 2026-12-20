"""The physics of a drone that can lean and fly sideways, seen from behind (part 2)."""

import math
from dataclasses import dataclass

from config import ARM, GRAVITY, INERTIA


@dataclass
class State:
    """Where the drone is and how it moves at one moment."""

    x: float = 0.0  # m, sideways position, positive = right
    z: float = 0.0  # m, height
    roll: float = 0.0  # rad, positive = leaning right
    vx: float = 0.0  # m/s, sideways speed, positive = right
    vz: float = 0.0  # m/s, vertical speed, positive = up
    roll_rate: float = 0.0  # rad/s, how fast the roll changes


def step(state, left, right, mass, dt):
    """Work out the state of the drone one small time step later.

    Args:
        state: The state now. It is not changed.
        left: Thrust of the left motor, in N.
        right: Thrust of the right motor, in N.
        mass: Real mass of the drone, in kg.
        dt: Length of the time step, in seconds.

    Returns:
        A new State.
    """
    thrust = left + right
    torque = (left - right) * ARM  # the left motor pushing harder rolls the drone to the right

    # Newton's second law, a = F / m. Leaning splits the thrust into a sideways and an upward part.
    ax = thrust * math.sin(state.roll) / mass
    az = thrust * math.cos(state.roll) / mass - GRAVITY
    roll_acceleration = torque / INERTIA  # the same law for turning

    # Acceleration changes the speed, then the speed changes the position.
    vx = state.vx + ax * dt
    vz = state.vz + az * dt
    roll_rate = state.roll_rate + roll_acceleration * dt

    return State(
        x=state.x + vx * dt,
        z=state.z + vz * dt,
        roll=state.roll + roll_rate * dt,
        vx=vx,
        vz=vz,
        roll_rate=roll_rate,
    )
