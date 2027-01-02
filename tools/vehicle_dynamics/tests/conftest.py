import sys
from pathlib import Path

import pytest

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).parent)]


@pytest.fixture(scope='session')
def cfg():
    from vdyn.pipeline import load_config
    return load_config()


@pytest.fixture(scope='session')
def vehicle(cfg):
    from vdyn.vehicle import load_vehicle
    return load_vehicle(cfg['vehicle_files'])
