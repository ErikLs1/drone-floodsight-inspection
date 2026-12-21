import numpy as np

from config import CRUISE_SPEED

CLOSE_ENOUGH = 2.0  # m, a photo may be a bit beside its place, because we store where it was taken
SLOW_ENOUGH = 0.5  # m/s, for a sharp photo


class Mission:
    """Leads the drone along a route and back above its home, and says when to take a photo."""

    def __init__(self, route, home):
        """Start at home.

        Args:
            route: The places to take a photo, in m.
            home: Where the drone starts, in m.
        """
        above_home = np.array([home[0], home[1], route[0][2]])
        self.waypoints = [above_home, *route, above_home]
        self.current = 0  # which waypoint we are flying to
        self.target = home  # where the drone should be now

    @property
    def finished(self):
        """True when the drone is back above its home."""
        return self.current == len(self.waypoints)

    def update(self, estimate, dt):
        """Move the target a little further, or on to the next waypoint if the drone has arrived.

        Args:
            estimate: Where the drone thinks it is.
            dt: Time since the last step, in seconds.

        Returns:
            True if this is a place to take a photo.
        """
        waypoint = self.waypoints[self.current]
        way = waypoint - self.target
        distance, step = np.linalg.norm(way), CRUISE_SPEED * dt
        self.target = waypoint if distance <= step else self.target + way / distance * step

        close = np.linalg.norm(waypoint - estimate.position) < CLOSE_ENOUGH
        slow = np.linalg.norm(estimate.velocity) < SLOW_ENOUGH
        if not (close and slow):
            return False
        on_route = 0 < self.current < len(self.waypoints) - 1
        self.current += 1
        return on_route
