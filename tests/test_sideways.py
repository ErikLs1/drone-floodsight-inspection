import math

import pytest

from config import ARM, HOVER_THRUST, ROLL_KD, ROLL_KP
from drone.flight.mixer import mix
from experiments.sideways import fly
from simulation.planar import State, step


def test_leaning_moves_sideways_and_loses_height():
    leaning = State(z=10.0, roll=math.radians(30))
    after = step(leaning, HOVER_THRUST / 2, HOVER_THRUST / 2, mass=1.0, dt=0.01)
    assert after.vx > 0
    assert after.vz < 0


def test_mixer_gives_the_wanted_thrust_and_torque():
    left, right = mix(thrust=10.0, torque=0.4)
    assert left + right == pytest.approx(10.0)
    assert (left - right) * ARM == pytest.approx(0.4)


def test_reaches_the_last_waypoint():
    end = fly(ROLL_KP, ROLL_KD)[-1]
    assert end.x == pytest.approx(10.0, abs=0.05)
    assert end.z == pytest.approx(2.0, abs=0.05)
