"""The physics of a drone that can only go up and down"""

from config import GRAVITY


def step(z, v, thrust, mass, dt):
    """Work out where the drone is one small time step later.

    Args:
        z: Height, in m.
        v: Vertical speed, in m/s, positive = up.
        thrust: Push of the motors, in N.
        mass: Real mass of the drone, in kg.
        dt: Length of the time step, in seconds.

    Returns:
        The new height and the new speed.
    """
    force = thrust - mass * GRAVITY
    acceleration = force / mass
    v = v + acceleration * dt
    z = z + v * dt
    return z, v
