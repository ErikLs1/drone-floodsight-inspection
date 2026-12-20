"""The physics of the full 3D drone with four motors."""

from dataclasses import dataclass, field

import numpy as np

from config import GRAVITY, INERTIA, INERTIA_YAW, MOTOR_OFFSET, YAW_PER_THRUST
from rotation import turn

INERTIAS = np.array([INERTIA, INERTIA, INERTIA_YAW])  # around the body's x, y and z axis


@dataclass
class State:
    """Where the drone is and how it moves at one moment."""

    position: np.ndarray = field(default_factory=lambda: np.zeros(3))  # m, world x, y, z
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # m/s, world
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))  # m/s², world
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))  # body to world, see rotation.py
    spin: np.ndarray = field(default_factory=lambda: np.zeros(3))  # rad/s, around the body's x, y, z


def step(state, motors, mass, dt):
    """Work out the state of the drone one small time step later.

    Args:
        state: The state now. It is not changed.
        motors: Thrust of the front left, front right, back right and back left motor, in N.
        mass: Real mass of the drone, in kg.
        dt: Length of the time step, in seconds.

    Returns:
        A new State.
    """
    front_left, front_right, back_right, back_left = motors
    thrust = np.array([0.0, 0.0, sum(motors)])  # in the body: always along the drone's own "up"
    torque = np.array(
        [
            (front_left + back_left - front_right - back_right) * MOTOR_OFFSET,  # roll: left against right
            (back_left + back_right - front_left - front_right) * MOTOR_OFFSET,  # pitch: back against front
            (front_left + back_right - front_right - back_left) * YAW_PER_THRUST,  # yaw: the diagonal pairs
        ]
    )

    # Moving: a = F / m. The rotation matrix tells where the drone's "up" points in the world.
    acceleration = state.rotation @ thrust / mass - np.array([0.0, 0.0, GRAVITY])
    # Turning: the same law (Euler's equation). The cross product appears because the axes turn with the drone.
    spin_change = (torque - np.cross(state.spin, INERTIAS * state.spin)) / INERTIAS

    velocity = state.velocity + acceleration * dt
    spin = state.spin + spin_change * dt
    return State(
        position=state.position + velocity * dt,
        velocity=velocity,
        acceleration=acceleration,
        rotation=turn(state.rotation, spin, dt),
        spin=spin,
    )
