"""Reading bags from disk, and the csvs that come out."""
import json
import subprocess
import sys

import numpy as np
import pytest
from synthetic import drive, write_rosbag
from vdyn import csvio, pipeline
from vdyn.bag import read_bag
from vdyn.vehicle import WORKSPACE

TOOL = WORKSPACE / 'tools' / 'vehicle_dynamics'
LIVE = WORKSPACE / 'src/stack_master/config/car/veh_dyn_info'


@pytest.fixture(scope='module', params=['mcap', 'sqlite3'])
def on_disk(request, tmp_path_factory):
    folder = tmp_path_factory.mktemp('bags') / request.param
    bag = drive(laps=4)
    write_rosbag(bag, folder, request.param)
    return folder, bag


def test_both_storage_formats_give_the_same_data(on_disk):
    folder, bag = on_disk
    got = read_bag(folder)
    np.testing.assert_allclose(got['core']['erpm'], bag['core']['erpm'], rtol=1e-6)
    np.testing.assert_allclose(got['core']['t'], bag['core']['t'], atol=1e-6)
    assert '/scan' in got.missing and '/tf_static' in got.missing


def test_a_single_file_works_too(on_disk):
    folder, bag = on_disk
    file = next(f for f in folder.iterdir() if f.suffix in ('.mcap', '.db3'))
    assert len(read_bag(file)['core']['t']) == len(bag['core']['t'])


def test_command_line_end_to_end(on_disk, tmp_path):
    before = {f.name: f.read_bytes() for f in LIVE.iterdir()}
    out = tmp_path / 'out'
    done = subprocess.run(
        [sys.executable, TOOL / 'analyze_vehicle_dynamics.py', on_disk[0], '-o', out,
         '--fill-from-existing'], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    text = (out / 'report.md').read_text()
    assert 'LiDAR 분석 제외' in text and 'ggv.csv: 만들지 않음' in text
    json.loads((out / 'summary.json').read_text())
    assert (out / 'longitudinal.png').stat().st_size > 1000
    assert csvio.check_loads(out / 'filled/ax_max_machines.csv', 40.0) == []
    assert {f.name: f.read_bytes() for f in LIVE.iterdir()} == before


@pytest.mark.parametrize('script', ['analyze_vehicle_dynamics', 'generate_vehicle_csv'])
def test_the_live_csv_folder_is_refused(script):
    done = subprocess.run(
        [sys.executable, TOOL / f'{script}.py', 'no_such_bag', '-o', LIVE],
        capture_output=True, text=True)
    assert done.returncode != 0 and 'refusing' in done.stderr


@pytest.mark.parametrize('name', list(csvio.FILES))
def test_headers_match_the_csvs_in_use(name):
    first = (LIVE / name).read_text().splitlines()[0]
    assert csvio.FILES[name] == first


def test_candidate_marks_gaps_and_reports_v_max(tmp_path):
    path = tmp_path / 'ax_max_machines.csv'
    csvio.write_candidate(path, [(1.0, 4.0), (1.25, 4.1), (3.0, 4.2)], [], 0.25)
    text = path.read_text()
    assert 'NOT MEASURED: 1.25 - 3.00' in text and 'above 3.00' in text
    assert any('RuntimeError' in p for p in csvio.check_loads(path, 40.0))
    assert csvio.check_loads(path, 3.0) == []


def test_the_v_max_warning_is_true(tmp_path):
    """The planner really does refuse a table that ends early."""
    import trajectory_planning_helpers as tph
    args = dict(kappa=np.zeros(20), el_lengths=np.ones(20), closed=True,
                drag_coeff=0.0136, m_veh=3.95, v_max=40.0,
                ggv=np.array([[0.0, 5, 5], [40.0, 5, 5]]))
    with pytest.raises(RuntimeError, match='entire velocity range'):
        tph.calc_vel_profile.calc_vel_profile(
            ax_max_machines=np.array([[0.0, 4.0], [3.0, 4.0]]), **args)


def test_filling_never_goes_above_the_nearest_measured_value(tmp_path):
    path = tmp_path / 'ggv.csv'
    live = np.array([[0.0, 12, 12], [2.0, 12, 12], [40.0, 12, 1]])
    csvio.write_filled(path, [(1.0, 3.0, 5.0), (3.0, 3.5, 4.0)], live, [])
    table = csvio.load(path)
    np.testing.assert_allclose(
        table, [[0, 3, 5], [1, 3, 5], [3, 3.5, 4], [40, 3.5, 1]])
    assert csvio.check_loads(path, 40.0) == []
