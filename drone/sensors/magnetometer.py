from config import MAGNETOMETER_NOISE, MAGNETOMETER_RATE
from drone.sensors.timer import Timer
from rotation import angles_from_rotation


class Magnetometer:
    """Measures where the nose points, like a compass."""

    def __init__(self, rng):
        """Set up the sensor.

        Args:
            rng: Random number generator for the noise.
        """
        self.rng = rng
        self.timer = Timer(MAGNETOMETER_RATE)

    def read(self, state):
        """Measure the yaw in rad. Returns None if there is no new reading."""
        if not self.timer.ready():
            return None
        _, _, yaw = angles_from_rotation(state.rotation)
        return yaw + self.rng.normal(0, MAGNETOMETER_NOISE)
