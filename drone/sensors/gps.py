from config import GPS_POSITION_NOISE, GPS_RATE, GPS_VELOCITY_NOISE
from drone.sensors.timer import Timer


class GPS:
    """Measures position and velocity. Never drifts, but it is slow, noisy and can lose its signal."""

    def __init__(self, rng):
        """Set up the sensor.

        Args:
            rng: Random number generator for the noise.
        """
        self.rng = rng
        self.timer = Timer(GPS_RATE)

    def read(self, state, signal=True):
        """Measure the state.

        Args:
            state: The true state of the drone.
            signal: False if the satellites can't be received.

        Returns:
            Position (m) and velocity (m/s), or None if there is no new reading.
        """
        if not self.timer.ready() or not signal:
            return None
        position = state.position + self.rng.normal(0, GPS_POSITION_NOISE, 3)
        velocity = state.velocity + self.rng.normal(0, GPS_VELOCITY_NOISE, 3)
        return position, velocity
