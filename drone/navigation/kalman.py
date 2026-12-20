import numpy as np


class KalmanFilter:
    """Estimates the position and speed along one axis, and how sure it is of them."""

    def __init__(self):
        """Start at position 0, standing still, and sure of it."""
        self.x = np.zeros(2)  # position (m) and speed (m/s)
        self.p = np.zeros((2, 2))  # uncertainty: the larger, the less sure

    def predict(self, acceleration, uncertainty, dt):
        """Move the estimate forward in time. This makes it less sure.

        Args:
            acceleration: Measured acceleration along this axis, in m/s².
            uncertainty: How wrong that acceleration can be, in m/s².
            dt: Time since the last step, in seconds.
        """
        move = np.array([[1, dt], [0, 1]])
        push = np.array([dt ** 2 / 2, dt])
        self.x = move @ self.x + push * acceleration
        self.p = move @ self.p @ move.T + np.outer(push, push) * uncertainty ** 2

    def correct(self, index, reading, noise):
        """Pull the estimate towards a sensor reading. This makes it more sure.

        Args:
            index: What the sensor measures: 0 = position, 1 = speed.
            reading: What the sensor says.
            noise: Typical error of the sensor.
        """
        gain = self.p[:, index] / (self.p[index, index] + noise ** 2)  # 0 = ignore the sensor, 1 = believe it fully
        self.x = self.x + gain * (reading - self.x[index])
        self.p = self.p - np.outer(gain, self.p[index])

