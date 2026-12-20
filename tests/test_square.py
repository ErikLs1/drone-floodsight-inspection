import math

import pytest

from config import DRONE_MASS, DT, HOVER_THRUST, INERTIA, INERTIA_YAW
from drone.flight.mixer import mix
from experiments.square import fly
from rotation import angles_from_rotation
from simulation.quad import State, step


def test_mixer_and_physics_agree():
    after = step(State(), mix(HOVER_THRUST, 0.1, 0.2, 0.03), DRONE_MASS, DT)
    assert after.velocity == pytest.approx([0, 0, 0], abs=1e-9)
    assert after.spin == pytest.approx([0.1 / INERTIA * DT, 0.2 / INERTIA * DT, 0.03 / INERTIA_YAW * DT])


def test_flies_the_square():
    states = fly()
    for corner in [(10, 0, 5), (10, 10, 5), (0, 10, 5)]:
        assert min(math.dist(corner, s.position) for s in states) < 0.3
    assert states[-1].position == pytest.approx([0, 0, 1], abs=0.05)
    roll, pitch, yaw = angles_from_rotation(states[-1].rotation)
    assert (roll, pitch, yaw) == pytest.approx((0, 0, math.radians(-90)), abs=0.01)
