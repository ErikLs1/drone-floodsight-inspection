from config import BAROMETER_NOISE, BAROMETER_RATE
from drone.sensors.timer import Timer


class Barometer:
    """Measures the height above the take-off point from the air pressure."""

    def __init__(self, rng):
        """Set up the sensor.

        Args:
            rng: Random number generator for the noise.
        """
        self.rng = rng
        self.timer = Timer(BAROMETER_RATE)

    def read(self, state):
        """Measure the height in m. Returns None if there is no new reading."""
        if not self.timer.ready():
            return None
        return state.position[2] + self.rng.normal(0, BAROMETER_NOISE)
