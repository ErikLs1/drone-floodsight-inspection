import pytest

from config import GRAVITY
from experiments.hover import CONTROLLERS, fly
from simulation.vertical import step


def test_falls_without_thrust():
    z, v = 10.0, 0.0
    for _ in range(100):
        z, v = step(z, v, thrust=0.0, mass=1.0, dt=0.01)
    assert v == pytest.approx(-9.81)
    assert z == pytest.approx(5.05, abs=0.01)


def test_hover_thrust_keeps_the_speed():
    _, v = step(z=10.0, v=2.0, thrust=GRAVITY, mass=1.0, dt=0.01)
    assert v == pytest.approx(2.0)


def test_pid_holds_height_with_extra_weight():
    _, heights = fly(*CONTROLLERS["PID"], real_mass=1.2)
    assert heights[-1] == pytest.approx(10.0, abs=0.05)
