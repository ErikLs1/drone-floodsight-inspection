import numpy as np

from config import ACCELEROMETER_NOISE, GRAVITY, GYRO_BIAS, GYRO_NOISE


class IMU:
    """Gyroscope and accelerometer. Very fast, but the gyroscope is always a little wrong in the same direction."""

    def __init__(self, rng):
        """Set up the sensor.

        Args:
            rng: Random number generator for the noise and the bias.
        """
        self.rng = rng
        self.gyro_bias = rng.normal(0, GYRO_BIAS, 3)  # different for every IMU, but it stays the same

    def read(self, state):
        """Measure the movement. Gives a new reading at every time step.

        Args:
            state: The true state of the drone.

        Returns:
            Spin (rad/s) and acceleration (m/s²) around and along the drone's own axes. The acceleration includes
            the push against gravity: standing still, it reads 9.81 upwards.
        """
        gyro = state.spin + self.gyro_bias + self.rng.normal(0, GYRO_NOISE, 3)

        push = state.acceleration + np.array([0.0, 0.0, GRAVITY])
        accelerometer = state.rotation.T @ push + self.rng.normal(0, ACCELEROMETER_NOISE, 3)
        return gyro, accelerometer

