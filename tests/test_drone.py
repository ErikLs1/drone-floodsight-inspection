import pytest

from config import DT, HOVER_THRUST
from drone.drone import Drone
from simulation.planar import State


def test_hovers_evenly_at_the_target():
    left, right = Drone().control(State(x=3.0, z=5.0), target_x=3.0, target_z=5.0, dt=DT)
    assert left == pytest.approx(HOVER_THRUST / 2)
    assert right == pytest.approx(HOVER_THRUST / 2)


def test_left_motor_pushes_harder_to_go_right():
    left, right = Drone().control(State(x=0.0, z=5.0), target_x=10.0, target_z=5.0, dt=DT)
    assert left > right
