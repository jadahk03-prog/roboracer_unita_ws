"""wheelbase_front / wheelbase_rear, and the way back to the old 52/48."""
import math

import numpy as np
import pytest

from controller.combined.src.Controller import Controller

L = 0.324


def predict(front, rear, speed=5.0, steer=0.2, T=0.05):
    controller = Controller.__new__(Controller)
    controller.position_in_map = np.array([[1.0, 2.0, 0.3]])
    controller.speed_now = speed
    controller.current_steer_command = steer
    controller.yaw_rate = 0.0
    controller.wheelbase_front, controller.wheelbase_rear = front, rear
    return controller.calc_future_position(T)[0]


def old_formula(speed=5.0, steer=0.2, T=0.05):
    """What calc_future_position computed while 0.52/0.48 was hardcoded."""
    beta = np.arctan(0.48 * np.tan(steer))
    return np.array([1.0 + speed * np.cos(0.3 + beta) * T,
                     2.0 + speed * np.sin(0.3 + beta) * T,
                     0.3 + speed / L * np.sin(beta) * T])


def test_the_legacy_split_reproduces_the_old_prediction():
    front, rear = Controller.resolve_axle_split(L, None, None)
    assert predict(front, rear) == pytest.approx(old_formula())
    assert predict(0.16848, 0.15552) == pytest.approx(old_formula())


def test_measured_values_are_used_when_they_add_up():
    assert Controller.resolve_axle_split(L, 0.1786, 0.1454) == (0.1786, 0.1454)


@pytest.mark.parametrize('front, rear', [
    (0.1786, 0.16), (0.0, 0.324), (-0.1, 0.424), (0.1786, None)])
def test_values_that_cannot_be_right_fall_back(front, rear):
    assert Controller.resolve_axle_split(L, front, rear) == pytest.approx(
        (0.52 * L, 0.48 * L))


def test_a_mismatch_is_reported():
    said = []
    Controller.resolve_axle_split(L, 0.1786, 0.16, said.append)
    assert len(said) == 1


def test_the_new_split_moves_the_point_by_millimetres():
    """The change is real but small: under 3 mm at 5 m/s and full lock."""
    full_lock = 0.2954
    moved = math.dist(predict(0.1786, 0.1454, steer=full_lock)[:2],
                      predict(0.16848, 0.15552, steer=full_lock)[:2])
    assert 0.001 < moved < 0.003
