from config import GRAVITY


def step(z, v, thrust, mass, dt):
    """Move the drone forward by one small time step. Returns the new height and speed."""
    force = thrust - mass * GRAVITY
    acceleration = force / mass
    v = v + acceleration * dt
    z = z + v * dt
    return z, v