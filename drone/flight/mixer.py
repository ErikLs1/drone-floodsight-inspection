"""The mixer (motor mixing algorithm, MMA): turns what the drone wants into what each motor must do."""

from config import MAX_THRUST, MOTOR_OFFSET, YAW_PER_THRUST


def mix(thrust, roll_torque, pitch_torque, yaw_torque):
    """Split the wanted thrust and torques over the four motors.

    Args:
        thrust: Total push along the drone's own "up", in N.
        roll_torque: Turning force in N·m, positive = lean right.
        pitch_torque: Turning force in N·m, positive = lean forward.
        yaw_torque: Turning force in N·m, positive = turn the nose left.

    Returns:
        The thrust of the front left, front right, back right and back left motor, in N.
    """
    roll = roll_torque / MOTOR_OFFSET
    pitch = pitch_torque / MOTOR_OFFSET
    yaw = yaw_torque / YAW_PER_THRUST
    motors = (
        (thrust + roll - pitch + yaw) / 4,  # front left
        (thrust - roll - pitch - yaw) / 4,  # front right
        (thrust - roll + pitch + yaw) / 4,  # back right
        (thrust + roll + pitch - yaw) / 4,  # back left
    )
    return tuple(min(max(motor, 0.0), MAX_THRUST / 4) for motor in motors)
