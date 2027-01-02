"""The car's own numbers, read from the files it drives on."""
import configparser
import json
from dataclasses import dataclass
from pathlib import Path

import yaml

WORKSPACE = Path(__file__).resolve().parents[3]


@dataclass
class Vehicle:
    mass: float
    drag: float
    v_max: float
    gain: float
    offset: float
    wheelbase: float
    steer_max: float
    csv_dir: Path


def load_vehicle(files, root=WORKSPACE):
    ini = configparser.ConfigParser()
    if not ini.read(root / files['ini']):
        raise FileNotFoundError(root / files['ini'])
    params = json.loads(ini.get('GENERAL_OPTIONS', 'veh_params'))
    vesc = yaml.safe_load((root / files['vesc']).read_text())
    shared = vesc['/**']['ros__parameters']
    odom = vesc['/**/vesc_to_odom_node']['ros__parameters']
    # What the servo limits leave, the same way controller.yaml's steer_max is made.
    zero, slope = (shared[f'steering_angle_to_servo_{k}'] for k in ('offset', 'gain'))
    steer_max = min(abs((shared[k] - zero) / slope) for k in ('servo_min', 'servo_max'))
    return Vehicle(
        mass=params['mass'], drag=params['dragcoeff'], v_max=params['v_max'],
        gain=shared['speed_to_erpm_gain'], offset=shared['speed_to_erpm_offset'],
        wheelbase=odom['wheelbase'], steer_max=steer_max, csv_dir=root / files['csv_dir'])
