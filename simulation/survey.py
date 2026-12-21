import time

from drone.mission.mission import Mission
from simulation.photo import take_photo

STEP = 0.1  # s between two looks at the drone. The mission counts it as exactly this, also when a photo takes longer.
PATIENCE = 30.0  # s, give up if PX4 does not start or land within this time


def fly_survey(world, route, drone):
    """Let PX4 fly a route, take the photos, and land again. It flies in real time, so this takes minutes.

    Args:
        world: The World to photograph.
        route: The places to take a photo, in m.
        drone: The drone as PX4 flies it.

    Yields:
        The time since take-off in s, where the drone is (m), its rotation, and the photo taken there or None.
    """
    wait_until(lambda: drone.position is not None and drone.rotation is not None, "say where the drone is")
    mission = Mission(route, drone.position.copy())
    drone.go_to(mission.target)
    time.sleep(1)  # PX4 only switches to offboard mode after it has had targets for a moment
    start = time.monotonic()
    try:
        drone.take_control()
        wait_until(lambda: drone.armed and drone.in_offboard_mode, "start the motors in offboard mode")
        while not mission.finished:
            position, rotation = drone.position, drone.rotation  # PX4 keeps updating these, so keep this moment's
            photo = take_photo(world, position, rotation) if mission.update(drone, STEP) else None
            drone.go_to(mission.target)
            yield time.monotonic() - start, position, rotation, photo
            time.sleep(STEP)
    finally:
        drone.land()  # also when the flight is stopped early

    landing = time.monotonic()
    while drone.armed and time.monotonic() - landing < PATIENCE:
        yield time.monotonic() - start, drone.position, drone.rotation, None
        time.sleep(STEP)


def wait_until(condition, what):
    """Wait until condition() is true, or stop with an error after PATIENCE seconds."""
    start = time.monotonic()
    while not condition():
        if time.monotonic() - start > PATIENCE:
            raise TimeoutError(f"PX4 did not {what} within {PATIENCE:.0f} s")
        time.sleep(STEP)
