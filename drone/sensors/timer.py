from config import DT


class Timer:
    """Tells a sensor when it is time for a new reading."""

    def __init__(self, rate):
        """Set up the timer.

        Args:
            rate: Readings per second.
        """
        self.steps_between = round(1 / (rate * DT))
        self.steps = 0

    def ready(self):
        """Count one time step. Returns True if the sensor gives a reading now."""
        ready = self.steps % self.steps_between == 0
        self.steps += 1
        return ready
