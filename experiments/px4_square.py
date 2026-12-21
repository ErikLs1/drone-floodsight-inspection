"""Experiment, part 13: PX4 flies the square that our own drone flew in part 3, and our code tells it where to go.

Run inside the PX4 container, from /workspace: python3 -m experiments.px4_square
"""

import math
import time
from functools import partial

import numpy as np

from drone.flight.px4 import start

# (x, y, z) in m, z = -5 is 5 m up, and where the nose points in degrees, 0 = north, 90 = east
WAYPOINTS = [
    ((0, 0, -5), 0),
    ((10, 0, -5), 0),
    ((10, 10, -5), 90),
    ((0, 10, -5), 180),
    ((0, 0, -5), 270),
]
CLOSE_ENOUGH = 0.3  # m
SLOW_ENOUGH = 0.5  # m/s
PATIENCE = 30.0  # s, give up if a step takes longer


def wait_until(condition, what):
    """Wait until condition() is true, or stop with an error after PATIENCE seconds."""
    start_time = time.monotonic()
    while not condition():
        if time.monotonic() - start_time > PATIENCE:
            raise TimeoutError(f"PX4 did not {what} within {PATIENCE:.0f} s")
        time.sleep(0.1)


def arrived(px4, target):
    """True if the drone is at the target and almost standing still."""
    close = np.linalg.norm(px4.position - target) < CLOSE_ENOUGH
    return close and np.linalg.norm(px4.velocity) < SLOW_ENOUGH


def main():
    """Connect to PX4, fly the square, and always leave ROS 2 cleanly, also after an error."""
    px4 = start()
    try:
        fly_square(px4)
    finally:
        px4.stop()


def fly_square(px4):
    """Take off, fly to every waypoint and land, printing where the drone is at each one."""
    wait_until(lambda: px4.position is not None, "say where the drone is")
    start_time = time.monotonic()

    px4.go_to(WAYPOINTS[0][0])
    time.sleep(1)  # PX4 only switches to offboard mode after it has had targets for a moment
    px4.take_control()
    wait_until(lambda: px4.armed and px4.in_offboard_mode, "start the motors in offboard mode")

    for target, yaw in WAYPOINTS:
        px4.go_to(target, math.radians(yaw))
        wait_until(partial(arrived, px4, np.array(target)), f"reach {target}")
        print(f"{time.monotonic() - start_time:5.1f} s  at {np.round(px4.position, 2)}")

    px4.land()
    wait_until(lambda: not px4.armed, "land")
    print(f"{time.monotonic() - start_time:5.1f} s  landed at {np.round(px4.position, 2)}")


if __name__ == "__main__":
    main()
