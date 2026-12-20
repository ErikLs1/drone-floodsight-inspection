import math

from config import (
    HOVER_THRUST,
    MAX_ROLL,
    MAX_TORQUE,
    MAX_YAW_TORQUE,
    POSITION_KD,
    POSITION_KP,
    ROLL_KD,
    ROLL_KP,
    THRUST_KD,
    THRUST_KI,
    THRUST_KP,
    YAW_KD,
    YAW_KP,
)
from drone.flight.mixer import mix
from drone.flight.pid import PID
from rotation import angles_from_rotation


def world_to_body(vector, yaw):
    """Translate a world direction (east, north) into what it means for the drone: (forward, right)."""
    forward = vector[0] * math.cos(yaw) + vector[1] * math.sin(yaw)
    right = vector[0] * math.sin(yaw) - vector[1] * math.cos(yaw)
    return forward, right


class Drone:
    """Looks at the state and decides how hard each of the four motors pushes.

    It holds six controllers:
        thrust_pid: height error -> thrust on top of the hover thrust
        forward_pid, right_pid: distance to the target -> wanted pitch and roll angle
        pitch_pid, roll_pid, yaw_pid: angle error -> torque
    """

    def __init__(self):
        """Create the controllers"""
        self.thrust_pid = PID(THRUST_KP, THRUST_KI, THRUST_KD, -HOVER_THRUST, HOVER_THRUST)
        self.forward_pid = PID(POSITION_KP, 0.0, POSITION_KD, -MAX_ROLL, MAX_ROLL)
        self.right_pid = PID(POSITION_KP, 0.0, POSITION_KD, -MAX_ROLL, MAX_ROLL)
        self.pitch_pid = PID(ROLL_KP, 0.0, ROLL_KD, -MAX_TORQUE, MAX_TORQUE)
        self.roll_pid = PID(ROLL_KP, 0.0, ROLL_KD, -MAX_TORQUE, MAX_TORQUE)
        self.yaw_pid = PID(YAW_KP, 0.0, YAW_KD, -MAX_YAW_TORQUE, MAX_YAW_TORQUE)

    def control(self, state, target, target_yaw, dt):
        """Decide what the motors do now.

        Args:
            state: Where the drone is and how it moves.
            target: Wanted position (x, y, z) in the world, in m.
            target_yaw: Where the nose should point, in rad.
            dt: Time since the last step, in seconds.

        Returns:
            The thrust of the front left, front right, back right and back left motor, in N.
        """
        roll, pitch, yaw = angles_from_rotation(state.rotation)
        roll_rate, pitch_rate, yaw_rate = state.spin
        error = target - state.position

        thrust = HOVER_THRUST + self.thrust_pid.update(error[2], state.velocity[2], dt)
        thrust = thrust / (math.cos(roll) * math.cos(pitch))

        forward, right = world_to_body(error, yaw)
        forward_speed, right_speed = world_to_body(state.velocity, yaw)
        target_pitch = self.forward_pid.update(forward, forward_speed, dt)
        target_roll = self.right_pid.update(right, right_speed, dt)

        roll_torque = self.roll_pid.update(target_roll - roll, roll_rate, dt)
        pitch_torque = self.pitch_pid.update(target_pitch - pitch, pitch_rate, dt)
        yaw_error = math.remainder(target_yaw - yaw, 2 * math.pi)  # the short way around
        yaw_torque = self.yaw_pid.update(yaw_error, yaw_rate, dt)

        return mix(thrust, roll_torque, pitch_torque, yaw_torque)
