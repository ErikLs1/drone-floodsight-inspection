import math

import numpy as np
import pytest

from config import DT
from drone.navigation.estimator import Estimator
from drone.navigation.kalman import KalmanFilter
from drone.sensors.sensors import Sensors
from experiments.estimator import fly
from simulation.quad import State


def position_errors(states, estimates):
    return np.array([math.dist(s.position, e.position) for s, e in zip(states, estimates, strict=True)])


def test_predicting_makes_it_less_sure_and_correcting_more_sure():
    kalman = KalmanFilter()
    for _ in range(100):
        kalman.predict(acceleration=0, uncertainty=1, dt=DT)
    before = kalman.p[0, 0]
    assert before > 0
    kalman.correct(0, reading=0, noise=0.5)
    assert kalman.p[0, 0] < before


def test_correcting_believes_the_more_certain_side():
    kalman = KalmanFilter()
    kalman.p = np.diag([1.0, 1.0])
    kalman.correct(0, reading=10, noise=1)  # equally sure: meet in the middle
    assert kalman.x[0] == pytest.approx(5)


def test_calibration_finds_the_gyro_bias():
    sensors = Sensors(seed=0)
    estimator = Estimator([sensors.read(State()).gyro for _ in range(300)])
    assert estimator.gyro_bias == pytest.approx(sensors.imu.gyro_bias, abs=0.002)


def test_flies_the_square_on_sensors_with_a_gps_gap():
    states, estimates = fly(gps_lost=(15, 20))
    errors = position_errors(states, estimates)
    assert np.median(errors) < 0.3
    assert errors[-500:].max() < 0.6
    assert states[-1].position == pytest.approx([0, 0, 1], abs=0.8)


def test_the_error_keeps_growing_without_gps():
    errors = position_errors(*fly(gps_lost=(15, math.inf)))
    assert errors[-1] > 10 * errors[:1500].max()
