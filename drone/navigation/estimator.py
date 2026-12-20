import math
from dataclasses import dataclass

import numpy as np

from config import (
    ACCELERATION_UNCERTAINTY,
    BAROMETER_NOISE,
    GPS_POSITION_NOISE,
    GPS_VELOCITY_NOISE,
    GRAVITY,
    TILT_GAIN,
    YAW_GAIN,
)
from drone.navigation.kalman import KalmanFilter
from rotation import angles_from_rotation, rotation_from_angles, turn


@dataclass
class Estimate:
    """Where the drone thinks it is and how it thinks it moves."""

    position: np.ndarray  # m, world
    velocity: np.ndarray  # m/s, world
    rotation: np.ndarray  # body to world
    spin: np.ndarray  # rad/s, around the body's x, y, z
    uncertainty: np.ndarray  # m, how wrong the position probably is


class Estimator:
    """Combines all the sensors into one good guess of the state."""

    def __init__(self, gyro_readings):
        """Set up the estimator while the drone stands still at the start point, level, with its nose east.

        Args:
            gyro_readings: Gyroscope readings from standing still. Their average is the bias.
        """
        self.gyro_bias = np.mean(gyro_readings, axis=0)
        self.rotation = np.eye(3)
        self.axes = [KalmanFilter(), KalmanFilter(), KalmanFilter()]  # x, y, z

    def update(self, readings, dt):
        """Use the newest readings to improve the guess.

        Args:
            readings: What the sensors say now.
            dt: Time since the last step, in seconds.

        Returns:
            The new Estimate.
        """
        spin = readings.gyro - self.gyro_bias
        self.update_rotation(spin, readings, dt)
        self.update_position(readings, dt)
        return Estimate(
            position=np.array([axis.x[0] for axis in self.axes]),
            velocity=np.array([axis.x[1] for axis in self.axes]),
            rotation=self.rotation,
            spin=spin,
            uncertainty=np.array([math.sqrt(axis.p[0, 0]) for axis in self.axes]),
        )

    def update_rotation(self, spin, readings, dt):
        """Complementary filter: follow the gyroscope, and let the slower sensors pull back its drift."""
        self.rotation = turn(self.rotation, spin, dt)

        strength = np.linalg.norm(readings.accelerometer)
        if abs(strength - GRAVITY) < 0.2:  # not speeding up, so the accelerometer shows which way is up
            measured_up = readings.accelerometer / strength
            expected_up = self.rotation.T @ [0, 0, 1]
            self.rotation = turn(self.rotation, np.cross(measured_up, expected_up), TILT_GAIN)

        if readings.yaw is not None:
            _, _, yaw = angles_from_rotation(self.rotation)
            error = math.remainder(readings.yaw - yaw, 2 * math.pi)
            self.rotation = rotation_from_angles(0, 0, YAW_GAIN * error) @ self.rotation

    def update_position(self, readings, dt):
        """Kalman filters: follow the accelerometer, and let GPS and the barometer correct it."""
        acceleration = self.rotation @ readings.accelerometer - [0, 0, GRAVITY]
        for axis, a in zip(self.axes, acceleration, strict=True):
            axis.predict(a, ACCELERATION_UNCERTAINTY, dt)

        if readings.gps is not None:
            position, velocity = readings.gps
            for i, axis in enumerate(self.axes):
                axis.correct(0, position[i], GPS_POSITION_NOISE[i])
                axis.correct(1, velocity[i], GPS_VELOCITY_NOISE)

        if readings.height is not None:
            self.axes[2].correct(0, readings.height, BAROMETER_NOISE)