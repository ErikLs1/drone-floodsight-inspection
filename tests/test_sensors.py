import numpy as np
import pytest

from config import BAROMETER_NOISE, DRONE_MASS, DT, GPS_POSITION_NOISE, GRAVITY
from drone.sensors.barometer import Barometer
from drone.sensors.gps import GPS
from drone.sensors.imu import IMU
from drone.sensors.magnetometer import Magnetometer
from rotation import rotation_from_angles
from simulation.quad import State, step


@pytest.fixture
def rng():
    return np.random.default_rng(0)


def test_gps_gives_five_readings_per_second(rng):
    gps = GPS(rng)
    readings = [gps.read(State()) for _ in range(100)]
    assert sum(r is not None for r in readings) == 5


def test_gps_is_silent_without_signal(rng):
    gps = GPS(rng)
    assert all(gps.read(State(), signal=False) is None for _ in range(100))


def test_gps_noise_has_the_right_size(rng):
    gps = GPS(rng)
    readings = [gps.read(State()) for _ in range(40_000)]
    positions = np.array([r[0] for r in readings if r is not None])
    assert positions.std(axis=0) == pytest.approx(GPS_POSITION_NOISE, rel=0.1)


def test_barometer_noise_averages_out(rng):
    barometer = Barometer(rng)
    readings = [barometer.read(State(position=np.array([0.0, 0.0, 5.0]))) for _ in range(20_000)]
    heights = [r for r in readings if r is not None]
    assert np.std(heights) == pytest.approx(BAROMETER_NOISE, rel=0.1)
    assert np.mean(heights) == pytest.approx(5.0, abs=0.02)


def test_magnetometer_sees_where_the_nose_points(rng):
    yaw = Magnetometer(rng).read(State(rotation=rotation_from_angles(0, 0, 1.5)))
    assert yaw == pytest.approx(1.5, abs=0.2)


def test_gyro_bias_does_not_average_out(rng):
    imu = IMU(rng)
    average = np.mean([imu.read(State())[0] for _ in range(20_000)], axis=0)
    assert average == pytest.approx(imu.gyro_bias, abs=0.001)


def test_accelerometer_standing_still_and_falling(rng):
    imu = IMU(rng)
    still = np.mean([imu.read(State())[1] for _ in range(5_000)], axis=0)
    assert still == pytest.approx([0, 0, GRAVITY], abs=0.02)

    falling = step(State(), (0, 0, 0, 0), DRONE_MASS, DT)
    weightless = np.mean([imu.read(falling)[1] for _ in range(5_000)], axis=0)
    assert weightless == pytest.approx([0, 0, 0], abs=0.02)