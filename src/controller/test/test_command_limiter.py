"""The limiter may hold the car back from going faster, never from stopping."""
import math

import pytest

from controller.command_limiter import CommandLimiter

DT = 0.02


def drive(limiter, targets, measured=None, dt=DT, t0=10.0):
    """Feed one target per tick; `measured` is a value or a list."""
    out = []
    for i, target in enumerate(targets):
        m = measured[i] if isinstance(measured, list) else measured
        out.append(limiter.update(target, t0 + i * dt, m))
    return out


def steps(speeds, dt=DT):
    return [(b - a) / dt for a, b in zip(speeds, speeds[1:])]


def test_disabled_changes_nothing():
    targets = [0.0, 5.0, 2.0, -1.0, 7.5]
    assert drive(CommandLimiter(False, 1.0, 1.0, 1.0), targets, 0.0) == targets


def test_enabled_without_limits_changes_nothing():
    targets = [0.0, 5.0, 2.0, 7.5]
    assert drive(CommandLimiter(True), targets, 0.0) == targets


def test_acceleration_stays_under_the_limit_and_arrives():
    out = drive(CommandLimiter(True, max_accel=3.0), [5.0] * 120, 0.0)
    assert max(steps(out)) <= 3.0 + 1e-9
    assert out[-1] == pytest.approx(5.0)


def test_jerk_stays_under_the_limit_and_never_overshoots():
    out = drive(CommandLimiter(True, max_accel=4.0, max_jerk=10.0), [4.0] * 200, 0.0)
    accel = [0.0] + steps(out)
    # Building up is the strict half; easing off near the target is allowed the
    # discretisation error of one tick.
    assert max(steps(accel)) <= 10.0 + 1e-6
    assert max(accel) <= 4.0 + 1e-9
    assert max(out) <= 4.0
    assert out[-1] == pytest.approx(4.0, abs=0.01)


def test_jerk_limit_works_without_an_acceleration_limit():
    out = drive(CommandLimiter(True, max_jerk=10.0), [4.0] * 200, 0.0)
    assert max(steps([0.0] + steps(out))) <= 10.0 + 1e-6
    assert out[-1] == pytest.approx(4.0, abs=0.01)


def test_the_ramp_follows_real_time_not_ticks():
    fast = drive(CommandLimiter(True, 3.0), [9.0] * 101, 0.0, dt=0.01)
    slow = drive(CommandLimiter(True, 3.0), [9.0] * 26, 0.0, dt=0.04)
    assert fast[-1] == pytest.approx(3.0) == slow[-1]


def test_a_stall_does_not_release_the_missed_acceleration_at_once():
    limiter = CommandLimiter(True, 3.0)
    limiter.update(9.0, 10.0, 0.0)
    assert limiter.update(9.0, 15.0, 0.0) <= 3.0 * CommandLimiter.MAX_DT + 1e-9


def test_a_clock_that_jumps_back_is_harmless():
    limiter = CommandLimiter(True, 3.0)
    before = drive(limiter, [5.0] * 10, 0.0)[-1]
    assert limiter.update(5.0, 1.0, 0.0) == pytest.approx(before)


# --------------------------------------------------------------- stopping
@pytest.mark.parametrize('stop', [0.0, -0.0, 0.05, float('nan'), float('inf')])
def test_a_stop_is_passed_on_in_the_same_tick(stop):
    limiter = CommandLimiter(True, max_accel=1.0, max_jerk=1.0, max_decel=0.1)
    drive(limiter, [5.0] * 50, 5.0)
    assert limiter.update(stop, 11.0, 5.0) <= CommandLimiter.STOP_SPEED


def test_slowing_down_is_immediate_by_default():
    limiter = CommandLimiter(True, max_accel=1.0, max_jerk=1.0)
    drive(limiter, [5.0] * 5, 5.0)
    assert limiter.update(2.0, 10.1, 5.0) == 2.0


def test_normal_slowing_can_be_limited_but_a_stop_still_is_not():
    limiter = CommandLimiter(True, max_decel=2.0)
    drive(limiter, [5.0] * 5, 5.0)
    assert limiter.update(2.0, 10.1, 5.0) == pytest.approx(5.0 - 2.0 * DT)
    assert limiter.update(0.0, 10.12, 5.0) == 0.0


def test_reverse_is_passed_through():
    assert CommandLimiter(True, 1.0, 1.0).update(-1.0, 10.0, 0.0) == -1.0


# ------------------------------------------------------- where a ramp starts
def test_it_starts_from_the_measured_speed():
    limiter = CommandLimiter(True, max_accel=3.0)
    assert limiter.update(6.0, 10.0, 4.0) == pytest.approx(4.0)


def test_without_a_measurement_it_starts_from_zero():
    limiter = CommandLimiter(True, max_accel=3.0)
    assert limiter.update(6.0, 10.0, None) == 0.0
    assert limiter.update(6.0, 10.02, float('nan')) == pytest.approx(0.06)


def test_reset_forgets_the_old_ramp():
    limiter = CommandLimiter(True, max_accel=3.0)
    drive(limiter, [5.0] * 200, 5.0)
    limiter.reset()
    assert limiter.update(5.0, 20.0, 1.0) == pytest.approx(1.0)


def test_a_one_tick_dip_does_not_brake_a_moving_car():
    limiter = CommandLimiter(True, max_accel=3.0)
    drive(limiter, [5.0] * 5, 5.0)
    assert limiter.update(3.0, 10.1, 5.0) == 3.0
    assert limiter.update(5.0, 10.12, 4.98) >= 4.98


def test_wheels_running_ahead_of_the_command_do_not_ratchet_it():
    """Overshoot fed back every tick would defeat the limit."""
    limiter = CommandLimiter(True, max_accel=2.0)
    speed, out = 0.0, []
    for i in range(100):
        speed = limiter.update(9.0, 10.0 + i * DT, speed + 0.3)
        out.append(speed)
    assert max(steps(out)) <= 2.0 + 1e-9
    assert math.isfinite(out[-1])
