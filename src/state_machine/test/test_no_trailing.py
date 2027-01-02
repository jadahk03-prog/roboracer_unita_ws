"""Time trials has nothing to trail: raceline, avoidance path, or FTG."""

from types import SimpleNamespace

import pytest

from state_machine import state_transitions as T
from state_machine.state_machine_node import StateMachine
from state_machine.states_types import StateType as S


def machine(gap=None, v=0.0, trailing=False, path=False, ftg_active=True):
    """`gap` is the distance to what blocks the raceline, None when it is free."""
    m = StateMachine.__new__(StateMachine)
    m.trailing_enabled = trailing
    m.ftg_disabled = not ftg_active
    m.ftg_enter_gap_m, m.ftg_brake_mps2, m.ftg_exit_margin_m = 1.2, 2.5, 0.8
    m.cur_vs = v
    m.cur_obstacles_in_interest = [object()]
    m.cur_gb_wpnts = SimpleNamespace(closest_gap=gap)
    m.cur_recovery_wpnts = SimpleNamespace(is_init=False)
    m.recovery_wpnts = None
    m.local_wpnts_src = S.RACELINE
    m._check_free_frenet = lambda w: w is m.cur_gb_wpnts and gap is None
    m._check_latest_wpnts = lambda *a: False
    m._check_overtaking_mode = lambda: False
    m._check_static_overtaking_mode = lambda: path
    m._check_close_to_raceline = lambda *a: True
    m._check_close_to_raceline_heading = lambda *a: True
    return m


@pytest.mark.parametrize("close", [True, False])
@pytest.mark.parametrize("gap,v,expected", [
    (5.0, 2.0, S.RACELINE),   # far: keep driving, the planner has time
    (1.0, 1.0, S.FTGONLY),    # near and no path
    (3.0, 4.5, S.FTGONLY),    # the same 3 m is near at speed...
    (3.0, 1.5, S.RACELINE),   # ...and far when slow
    (None, 3.0, S.RACELINE),  # raceline free
])
def test_blocked_raceline_without_a_path(close, gap, v, expected):
    assert T.ObstacleTransition(machine(gap, v), close)[0] == expected


def test_a_path_still_wins():
    assert T.ObstacleTransition(machine(1.0, 1.0, path=True), True)[0] == S.OVERTAKE


def test_ftg_hands_back_only_past_the_margin():
    assert T.FTGOnlyTransition(machine(1.5, 1.0))[0] == S.FTGONLY
    assert T.FTGOnlyTransition(machine(2.5, 1.0))[0] == S.RACELINE
    assert T.FTGOnlyTransition(machine(1.0, 1.0, path=True))[0] == S.OVERTAKE


@pytest.mark.parametrize("kw", [{"trailing": True}, {"ftg_active": False}])
def test_trailing_is_kept_for_head_to_head_and_without_ftg(kw):
    assert T.ObstacleTransition(machine(1.0, 1.0, **kw), True)[0] == S.TRAILING


def test_head_to_head_ftg_does_not_leave_early():
    assert T.FTGOnlyTransition(machine(5.0, 1.0, trailing=True))[0] == S.FTGONLY


def test_trailing_is_the_default():
    assert StateMachine.trailing_enabled is True
