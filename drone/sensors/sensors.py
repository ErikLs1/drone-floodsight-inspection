from dataclasses import dataclass

import numpy as np

from drone.sensors.barometer import Barometer
from drone.sensors.gps import GPS
from drone.sensors.imu import IMU
from drone.sensors.magnetometer import Magnetometer


@dataclass
class Readings:
    """What all the sensors say at one moment. None means there is no new reading."""
    gyro: np.ndarray  # rad/s
    accelerometer: np.ndarray  # m/s²
    gps: tuple | None  # position (m) and velocity (m/s)
    height: float | None  # m
    yaw: float | None  # rad


class Sensors:
    """All the sensors of the drone."""

    def __init__(self, seed):
        """Create the sensors"""
        rng = np.random.default_rng(seed)
        self.imu = IMU(rng)
        self.gps = GPS(rng)
        self.barometer = Barometer(rng)
        self.magnetometer = Magnetometer(rng)

    def read(self, state, gps_signal=True):
        """Read all the sensors.

        Args:
            state: The true state of the drone.
            gps_signal: False if the satellites can't be received.

        Returns:
            The Readings.
        """
        gyro, accelerometer = self.imu.read(state)
        return Readings(
            gyro=gyro,
            accelerometer=accelerometer,
            gps=self.gps.read(state, gps_signal),
            height=self.barometer.read(state),
            yaw=self.magnetometer.read(state),
        )

