"""The tool must find the numbers the synthetic car was built with."""
import numpy as np
import pytest
from synthetic import drive, make_bag
from vdyn import csvio, pipeline


def good(table):
    return [r for r in table if r['confidence'] != 'low']


@pytest.fixture(scope='module')
def result(cfg, vehicle):
    return pipeline.analyse([], cfg, False, vehicle, [drive()])


def test_vehicle_numbers_come_from_the_car_files(vehicle):
    assert (vehicle.mass, vehicle.drag, vehicle.v_max) == (3.95, 0.0136, 40.0)
    assert (vehicle.gain, vehicle.offset, vehicle.wheelbase) == (4425.0, 0.0, 0.324)


def test_planners_still_apply_drag_as_assumed(vehicle):
    assert csvio.check_drag_convention(vehicle)


def test_acceleration_is_recovered_with_drag_added_once(result, vehicle):
    rows = good(result['accel']['table'])
    assert len(rows) > 10
    for r in rows:
        truth = 4.0 + vehicle.drag / vehicle.mass * r['v'] ** 2
        assert r['value'] < truth + 0.1
        # The last speeds before the brakes go on read low: see events_of.
        if r['v'] < 4.5:
            assert r['value'] == pytest.approx(truth, abs=0.1)


def test_braking_is_positive_and_recovered(result):
    rows = good(result['brake']['table'])
    assert len(rows) > 10
    for r in rows:
        assert r['value'] == pytest.approx(3.0, abs=0.25)


def test_one_event_is_never_enough(cfg, vehicle):
    r = pipeline.analyse([], cfg, False, vehicle, [drive(laps=1)])
    assert r['accel']['table'] and not good(r['accel']['table'])
    assert pipeline.candidate_rows(r, cfg)['ax_max_machines.csv'] == []


def test_one_wild_event_does_not_set_the_value(cfg, vehicle):
    r = pipeline.analyse([], cfg, False, vehicle, [drive(), drive(accel=9.0, laps=1)])
    for row in good(r['accel']['table']):
        assert row['value'] < 4.5


def test_wheelspin_is_left_out(cfg, vehicle):
    bag = drive()
    for key in ('ax', 'ay'):          # the wheels say 4 m/s2, the body feels none
        bag.topics['imu'][key] = np.zeros_like(bag['imu'][key])
    r = pipeline.analyse([], cfg, False, vehicle, [bag])
    assert not good(r['accel']['table'])


@pytest.mark.parametrize('turn', [0.0, 0.3])
@pytest.mark.parametrize('real,extra', [(-90.0, 0), (90.0, 180)])
def test_imu_mounted_the_other_way_is_noticed(cfg, vehicle, real, extra, turn):
    bag = drive(mounting_deg=real, turn=turn)
    run = pipeline.analyse([], cfg, False, vehicle, [bag])['runs'][0]
    assert run.mounting['used_extra'] == extra
    ok = run.usable & (run.v > 1)
    assert np.corrcoef(run.a[ok], run.ax_body[ok])[0, 1] > 0.95


def test_without_an_imu_the_rest_still_works(cfg, vehicle):
    bag = drive()
    del bag.topics['imu']
    r = pipeline.analyse([], cfg, False, vehicle, [bag])
    assert good(r['accel']['table'])


def test_without_commands_nothing_is_claimed(cfg, vehicle):
    bag = drive()
    del bag.topics['cmd']
    r = pipeline.analyse([], cfg, False, vehicle, [bag])
    assert r['accel']['table'] == [] and r['brake']['table'] == []


def test_a_bag_without_motor_data_is_named(cfg, vehicle):
    bag = drive()
    del bag.topics['core']
    with pytest.raises(SystemExit, match='sensors/core'):
        pipeline.analyse([], cfg, False, vehicle, [bag])


def test_cornering_far_below_the_limit_gives_no_ggv(cfg, vehicle):
    t = 50 + 0.01 * np.arange(3000)
    v = np.where(t < 52, 0.0, 3.0)
    steer = np.where((t > 53) & (np.sin(t) > 0), 0.11, 0.0)
    wz = v * np.tan(steer) / 0.324
    bag = make_bag(t, v, np.zeros(len(t)), wz, v, steer)
    r = pipeline.analyse([], cfg, False, vehicle, [bag])
    assert r['lateral']['used'] == []
    assert pipeline.candidate_rows(r, cfg)['ggv.csv'] == []


def test_understeer_is_a_limit_and_an_observation_is_not(cfg, vehicle):
    t = 50 + 0.01 * np.arange(6000)
    v = np.where(t < 52, 0.0, 3.0)
    wave = (t % 4) < 2
    # 0.055 rad is below min_steer, so gentle turns use 0.11 at 2 m/s.
    slow = (t > 53) & (t < 80)
    v[slow] = 2.0
    steer = np.where((t > 53) & wave, np.where(slow, 0.11, 0.28), 0.0)
    ideal = v * np.tan(steer) / 0.324
    wz = np.where(v > 2.5, np.minimum(ideal, 4.5 / 3.0), ideal)
    bag = make_bag(t, v, np.gradient(v, t) * 0, wz, v, steer)
    r = pipeline.analyse([], cfg, False, vehicle, [bag])
    by_speed = {row['v']: row for row in r['ggv']}
    assert by_speed[3.0]['ay_source'] == 'limit'
    assert by_speed[3.0]['ay'] == pytest.approx(4.5, abs=0.2)
    assert by_speed[2.0]['ay_source'] == 'observed'
    # No braking was measured at 3 m/s, so there is no complete ggv row yet.
    assert np.isnan(by_speed[3.0]['ax'])
    assert pipeline.candidate_rows(r, cfg)['ggv.csv'] == []
