"""A simulated corridor whose far wall disappears when the car pitches up."""
import numpy as np
import pytest
from vdyn import compare, lidar
from vdyn.bag import Bag
from vdyn.run import Run


def test_geometry():
    assert np.degrees(lidar.critical_pitch(5.0, 0.1314, 0.20)) == pytest.approx(0.79, abs=0.01)


def room(size=12.0, res=0.05):
    n = int(size / res)
    grid = np.zeros((n, n), dtype=np.int8)
    grid[[0, -1], :] = grid[:, [0, -1]] = 100
    return dict(grid=grid, resolution=res, x0=0.0, y0=0.0)


def test_expected_ranges_match_the_room():
    angle = np.array([0.0, np.pi / 2, np.pi, -np.pi / 2])
    got = lidar.expected_ranges(room(), np.full(4, 4.0), np.full(4, 3.0), angle, 15.0)
    np.testing.assert_allclose(got, [8.0, 9.0, 4.0, 3.0], atol=0.12)


def simulate(pitch_gain_deg, rng=np.random.default_rng(1)):
    """Parked on the map (pose fixed) while the signals say it accelerates."""
    n, hz = 1600, 40.0
    t = 10 + np.arange(n) / hz
    accel = np.where((np.arange(n) // 80) % 2, 1.0 + 1.5 * ((np.arange(n) // 160) % 3) / 2, 0.0)
    beam = np.radians(np.arange(-135, 135.01, 0.5))
    grid = room()
    flat = lidar.expected_ranges(grid, np.full(len(beam), 7.0 + 0.277), np.full(len(beam), 6.0),
                                 beam, 15.0)
    pitch = np.radians(pitch_gain_deg) * accel
    over = pitch[:, None] * np.cos(beam)[None, :] > lidar.critical_pitch(flat, 0.1314, 0.2)
    ranges = np.where(over, flat + 3.0, flat) + rng.normal(0, 0.01, (n, len(beam)))
    one = np.ones(n)
    bag = Bag('sim', dict(
        map=grid,
        scan=dict(t=t, rx=t, ranges=ranges, angle_min=one * beam[0],
                  angle_inc=one * (beam[1] - beam[0]), range_min=one * 0.02, range_max=one * 30),
        pf=dict(t=t, rx=t, x=one * 7.0, y=one * 6.0, yaw=one * 0.0)))
    zero = np.zeros(n)
    run = Run('sim', 1 / hz, t, one * 2.0, accel, one * 3, zero, zero, zero, zero, zero, zero,
              accel, zero, pitch, np.gradient(pitch, t), zero, 0.324, 4425.0,
              slip=np.zeros(n, bool), impact=np.zeros(n, bool))
    return bag, run


def test_pitch_shows_in_front_and_not_at_the_sides(cfg):
    bag, run = simulate(0.4)
    got, reason = lidar.analyse_lidar(bag, run, cfg)
    assert reason is None
    assert got['onset_detection']['found'] is not None
    assert got['onset_side']['found'] is None
    assert got['correlations']['front15']['accel'] > 0.5


def test_no_pitch_no_finding(cfg):
    got, _ = lidar.analyse_lidar(*simulate(0.0), cfg)
    assert got['onset_detection']['found'] is None
    assert '까지' in got['onset_detection']['reason']


def test_open_space_and_inf_are_not_called_lost(cfg):
    bag, run = simulate(0.0)
    bag['map']['grid'][:, -1] = 0                   # no wall ahead in the map
    bag['scan']['ranges'][:, 250:291] = np.inf      # and nothing measured there
    got, _ = lidar.analyse_lidar(bag, run, cfg)
    front = got['sectors']['front15']
    assert front['open'].mean() > 0.9
    assert not np.nanmax(np.nan_to_num(front['lost'])) > 0


def test_missing_topics_are_named(cfg):
    bag, run = simulate(0.0)
    del bag.topics['map']
    got, reason = lidar.analyse_lidar(bag, run, cfg)
    assert got is None and 'map' in reason


def test_commands_are_paired_by_stamp():
    t = 5 + 0.02 * np.arange(100)
    raw = np.where(t < 6, 1.0, 4.0)
    out = np.minimum(raw, 1.0 + np.clip(t - 6, 0, None) * 2.0)
    bag = Bag('x', dict(cmd_raw=dict(t=t, speed=raw), cmd=dict(t=t, speed=out)))
    got = compare.commands(bag)
    assert got['pairs'] == 100 and got['unpaired'] == 0
    assert got['max_held_back'] == pytest.approx(3.0, abs=0.05)
    assert got['max_rise_raw'] > 100 and got['max_rise_out'] < 2.5
