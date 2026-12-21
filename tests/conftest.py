import numpy as np
import pytest


class FakeDrone:
    """Stands in for PX4: it is at every target right away, so tests need neither ROS 2 nor minutes of flying."""

    def __init__(self):
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.rotation = np.eye(3)
        self.armed = False
        self.in_offboard_mode = False

    def go_to(self, target, yaw=0.0):
        self.position = np.array(target, dtype=float)

    def take_control(self):
        self.armed = self.in_offboard_mode = True

    def land(self):
        self.armed = self.in_offboard_mode = False


@pytest.fixture
def drone(monkeypatch):
    """A fake drone, and no waiting between the steps of a flight."""
    monkeypatch.setattr("simulation.survey.time.sleep", lambda seconds: None)
    return FakeDrone()
