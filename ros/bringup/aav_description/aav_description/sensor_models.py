"""
Sensor model files: one sensor type's noise, `config/sensors/<name>.yaml`.

No ROS (only config_path() asks ament_index where the installed files are). The design:
docs/designs/2026-12-06_physics-and-sensor-parts.md, sections 5 and 6.

    config/sensors/imu_yahboom.yaml ──▶ load ──▶ imu_numbers() ──▶ {'gyro_white': 0.0003, ...}
                                                       │ + the component's noise: overrides
                                                       │ + imu_model.<key>:= typed by hand
                                                       ▼
                    car_file.sensor_params ──▶ simulator's imu_model.* parameters
                    imu_variances ──▶ sim_imu's covariances (model_file)

Units: densities, as a datasheet or an Allan deviation gives them (rad/s/sqrt(Hz) for a
gyro's white noise). A reading at `rate` Hz spreads by white * sqrt(rate).
"""

from __future__ import annotations

import math
import os
import re
from typing import Dict, Mapping, Optional

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE_DIR = os.path.join(HERE, '..', 'config', 'sensors')
NAME = re.compile(r'[a-z][a-z0-9_]*')
# An IMU model file's numbers, flat: what simulator's imu_model.<key> parameters take.
IMU_KEYS = ('gyro_white', 'gyro_bias_walk', 'gyro_bias_start', 'gyro_bias_gm_sigma',
            'gyro_bias_gm_tau', 'accel_white', 'accel_bias_walk', 'accel_bias_start',
            'accel_bias_gm_sigma', 'accel_bias_gm_tau')
# The most any number may be (sim-core node.rs MOST_IMU_NOISE): more is a typo.
MOST_IMU_NOISE = 10.0


def config_path(name: str) -> str:
    """Return config/sensors/<name>.yaml: installed (ament_index), else the source tree's."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('aav_description'), 'config',
                            'sensors', f'{name}.yaml')
    except (ImportError, LookupError):
        return os.path.normpath(os.path.join(SOURCE_DIR, f'{name}.yaml'))


def check_name(name) -> str:
    """Return a model's name checked: lower case, digits and _ (imu_yahboom)."""
    if not isinstance(name, str) or not NAME.fullmatch(name.strip()):
        raise ValueError(f"model '{name}': a sensor model's name (imu_yahboom), "
                         'its file config/sensors/<name>.yaml')
    return name.strip()


def load(name_or_path: str) -> Dict:
    """Return a sensor model file as a dict: by its name, or by its path."""
    path = name_or_path if name_or_path.endswith('.yaml') else config_path(
        check_name(name_or_path))
    if not os.path.isfile(path):
        raise ValueError(f'sensor model {name_or_path}: no file {path}')
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict) or 'kind' not in data:
        raise ValueError(f'{path}: a sensor model is a map with kind: (imu, gps...)')
    return data


def _number(value, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{what}: a number, not {value!r}')
    value = float(value)
    if not (0.0 <= value <= MOST_IMU_NOISE):
        raise ValueError(f'{what}: {value} is not between 0 and {MOST_IMU_NOISE}')
    return value


def imu_numbers(model: Mapping, overrides: Optional[Mapping] = None,
                where: str = 'the IMU model') -> Dict[str, float]:
    """
    Return an IMU model's numbers, flat (IMU_KEYS), each checked; `overrides` win.

    The file writes a Gauss-Markov bias as `gyro_bias_gm: {sigma, tau}`; flat, that is
    gyro_bias_gm_sigma and gyro_bias_gm_tau. An override may use either form.
    """
    if model.get('kind') != 'imu':
        raise ValueError(f"{where}: kind {model.get('kind')!r}, not imu")
    flat = {}
    for source in (model, overrides or {}):
        for key, value in source.items():
            if key in ('kind', 'source'):
                continue
            if key in ('gyro_bias_gm', 'accel_bias_gm'):
                if not isinstance(value, dict) or set(value) - {'sigma', 'tau'}:
                    raise ValueError(f'{where}: {key} is {{sigma, tau}}')
                for part, v in value.items():
                    flat[f'{key}_{part}'] = v
                continue
            if key not in IMU_KEYS:
                raise ValueError(f'{where}: unknown {key} (use {", ".join(IMU_KEYS)})')
            flat[key] = value
    return {key: _number(flat.get(key, 0.0), f'{where}: {key}') for key in IMU_KEYS}


def imu_variances(numbers: Mapping[str, float], rate: float) -> Dict[str, float]:
    """
    Return the gyro's and accelerometer's variance a reading at `rate` Hz.

    White noise a reading (white² × rate), plus the bias drawn at the start and the
    Gauss-Markov bias's settled spread: what the EKF should expect. The walk grows with
    time, so it is left out.
    """
    if not rate > 0.0:
        raise ValueError(f'rate {rate}: above 0 Hz')

    def variance(kind):
        return (numbers[f'{kind}_white'] ** 2 * rate + numbers[f'{kind}_bias_start'] ** 2
                + numbers[f'{kind}_bias_gm_sigma'] ** 2)
    return {'gyro': variance('gyro'), 'accel': variance('accel')}


def per_reading(density: float, rate: float) -> float:
    """Return a white noise density's spread a reading at `rate` Hz (density × sqrt(rate))."""
    return density * math.sqrt(rate)
