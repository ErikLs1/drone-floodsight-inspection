import numpy as np
import pytest

from config import DRONE_MASS, DT, HOVER_THRUST
from drone.drone import Drone
from simulation.quad import State, step

TARGET = np.array([0.0, 0.0, 5.0])


def test_hovers_evenly_at_the_target():
    motors = Drone().control(State(position=TARGET), TARGET, target_yaw=0, dt=DT)
    assert motors == pytest.approx([HOVER_THRUST / 4] * 4)


def test_back_motors_push_harder_to_go_forward():
    motors = Drone().control(State(), np.array([10.0, 0.0, 0.0]), target_yaw=0, dt=DT)
    front_left, front_right, back_right, back_left = motors
    assert back_left > front_left
    assert back_right > front_right


def test_holds_height_with_extra_weight():
    drone, state = Drone(), State()
    for _ in range(3000):
        motors = drone.control(state, TARGET, target_yaw=0, dt=DT)
        state = step(state, motors, DRONE_MASS + 0.2, DT)
    assert state.position == pytest.approx(TARGET, abs=0.05)
