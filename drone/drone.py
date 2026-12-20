import math

from config import (
    HOVER_THRUST,
    MAX_ROLL,
    MAX_TORQUE,
    POSITION_KD,
    POSITION_KP,
    ROLL_KD,
    ROLL_KP,
    THRUST_KD,
    THRUST_KI,
    THRUST_KP,
)
from drone.flight.mixer import mix
from drone.flight.pid import PID


class Drone:
    """Looks at the state and decides how hard each motor pushes.

    It holds three controllers:
        thrust_pid: height error -> thrust on top of the hover thrust
        position_pid: sideways error -> wanted roll angle
        roll_pid: roll error -> torque
    """

    def __init__(self, roll_kp=ROLL_KP, roll_kd=ROLL_KD):
        """Create the controllers"""
        self.thrust_pid = PID(THRUST_KP, THRUST_KI, THRUST_KD, -HOVER_THRUST, HOVER_THRUST)
        self.position_pid = PID(POSITION_KP, 0.0, POSITION_KD, -MAX_ROLL, MAX_ROLL)
        self.roll_pid = PID(roll_kp, 0.0, roll_kd, -MAX_TORQUE, MAX_TORQUE)

    def control(self, state, target_x, target_z, dt):
        """Decide what the motors do now.

        Args:
            state: Where the drone is and how it moves.
            target_x: Wanted sideways position, in m.
            target_z: Wanted height, in m.
            dt: Time since the last step, in seconds.

        Returns:
            The thrust of the left and the right motor, in N.
        """
        thrust = HOVER_THRUST + self.thrust_pid.update(target_z - state.z, state.vz, dt)
        thrust = thrust / math.cos(state.roll)

        target_roll = self.position_pid.update(target_x - state.x, state.vx, dt)
        torque = self.roll_pid.update(target_roll - state.roll, state.roll_rate, dt)

        return mix(thrust, torque)
