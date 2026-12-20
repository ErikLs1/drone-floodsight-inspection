"""The mixer (motor mixing algorithm, MMA): turns what the drone wants into what each motor must do."""

from config import ARM, MAX_THRUST

MAX_MOTOR_THRUST = MAX_THRUST / 2  # N, two motors share the work


def mix(thrust, torque):
    """Split the wanted thrust and torque over the left and right motor.

    Both motors share the thrust. The difference between them makes the torque. If a motor reaches its limit,
    the drone gets less thrust or torque than it asked for.

    Args:
        thrust: Total push along the drone's own "up", in N.
        torque: Turning force in N·m, positive = roll to the right.

    Returns:
        The thrust of the left and the right motor, in N.
    """
    left = (thrust + torque / ARM) / 2
    right = (thrust - torque / ARM) / 2
    left = min(max(left, 0.0), MAX_MOTOR_THRUST)
    right = min(max(right, 0.0), MAX_MOTOR_THRUST)
    return left, right
