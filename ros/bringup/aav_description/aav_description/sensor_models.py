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

An IMU file may also hold `measured:`, the record behind its numbers (each axis's noise
density, bias instability and walk from Betsi's Allan tool, T6.5, now car-fit allan): read
by people and tests, never passed to the simulator.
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
            if key in ('kind', 'source', 'measured'):
                continue                    # measured: the record behind the numbers (T6.5)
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


# A GPS model file's numbers, flat: what simulator's gps_model.<key> parameters take, and
# the most each may be (sim-core node.rs GPS_MODEL_KEYS). sky_elevations (rad) is a list.
GPS_KEYS = {
    'white': 50.0, 'vertical_white': 100.0, 'drift_sigma': 50.0, 'drift_tau': 100000.0,
    'sky_azimuths': 64.0, 'sky_length': 2000.0,
    'multipath_enter': 2.0, 'multipath_leave': 2.0, 'multipath_rate': 10.0,
    'multipath_size_min': 100.0, 'multipath_size_max': 100.0,
    'multipath_hold_min': 600.0, 'multipath_hold_max': 600.0, 'multipath_settle': 60.0,
    'dropout_enter': 2.0, 'dropout_leave': 2.0, 'cov_gain': 100.0,
}
# The file's nested form -> the flat keys: {section: {its key: flat key (or a pair)}}.
GPS_SECTIONS = {
    'drift': {'sigma': 'drift_sigma', 'tau': 'drift_tau'},
    'sky': {'rays_az': 'sky_azimuths', 'length': 'sky_length',
            'elevations_deg': 'sky_elevations'},
    'multipath': {'enter': 'multipath_enter', 'leave': 'multipath_leave',
                  'rate': 'multipath_rate', 'settle': 'multipath_settle',
                  'size': ('multipath_size_min', 'multipath_size_max'),
                  'hold': ('multipath_hold_min', 'multipath_hold_max')},
    'dropout': {'enter': 'dropout_enter', 'leave': 'dropout_leave'},
}


def _gps_flat(source: Mapping, where: str) -> Dict:
    """Return a GPS model's numbers (nested as in the file, or already flat), flat."""
    flat = {}
    for key, value in source.items():
        if key in ('kind', 'source'):
            continue
        if key in GPS_SECTIONS:
            parts = GPS_SECTIONS[key]
            if not isinstance(value, dict) or set(value) - set(parts):
                raise ValueError(f'{where}: {key} is {{{", ".join(parts)}}}')
            for part, v in value.items():
                target = parts[part]
                if isinstance(target, tuple):
                    if not isinstance(v, list) or len(v) != 2:
                        raise ValueError(f'{where}: {key}.{part} is [min, max]')
                    flat.update(zip(target, v))
                else:
                    flat[target] = v
            continue
        if key not in GPS_KEYS:
            raise ValueError(f'{where}: unknown {key} (use {", ".join(GPS_KEYS)}, or the '
                             f'sections {", ".join(GPS_SECTIONS)})')
        flat[key] = value
    return flat


def gps_numbers(model: Mapping, overrides: Optional[Mapping] = None,
                where: str = 'the GPS model') -> Dict:
    """
    Return a GPS model's numbers, flat (GPS_KEYS and sky_elevations), checked; `overrides` win.

    The file nests them (drift: {sigma, tau}, sky: {rays_az, elevations_deg, length},
    multipath: {enter, leave, rate, size: [min, max], hold: [min, max], settle},
    dropout: {enter, leave}); an override may nest, or use the flat names. The sky's
    elevations come in degrees and go out in radians. A key not given is a perfect GPS's:
    0, or 2.0 for a fraction of the sky (never).
    """
    if model.get('kind') != 'gps':
        raise ValueError(f"{where}: kind {model.get('kind')!r}, not gps")
    flat = {**_gps_flat(model, where), **_gps_flat(overrides or {}, where)}
    numbers = {}
    for key, most in GPS_KEYS.items():
        default = 2.0 if key.endswith(('_enter', '_leave')) else 0.0
        value = flat.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{where}: {key}: a number, not {value!r}')
        if not 0.0 <= float(value) <= most:
            raise ValueError(f'{where}: {key}: {value} is not between 0 and {most}')
        numbers[key] = float(value)
    if numbers['sky_azimuths'] != int(numbers['sky_azimuths']):
        raise ValueError(f'{where}: sky rays_az: a whole number')
    for low, high in (('multipath_leave', 'multipath_enter'),
                      ('dropout_leave', 'dropout_enter'),
                      ('multipath_size_min', 'multipath_size_max'),
                      ('multipath_hold_min', 'multipath_hold_max')):
        if numbers[low] > numbers[high]:
            raise ValueError(f'{where}: {low} above {high}')
    elevations = flat.get('sky_elevations', [])
    if (not isinstance(elevations, list)
            or not all(isinstance(e, (int, float)) and not isinstance(e, bool)
                       and 0.0 <= e <= 90.0 for e in elevations)):
        raise ValueError(f'{where}: sky elevations_deg: a list of degrees, 0 to 90')
    numbers['sky_elevations'] = [math.radians(float(e)) for e in elevations]
    return numbers


# A lidar's or the radar's model file (RavenBody step 4; physics and sensor parts, step 3):
# its numbers, flat, as simulator's lidar_model.<key> and radar_model.<key> take them, and
# the most each may be (sim-core node.rs RAY_MODEL_KEYS). The file nests the dropout and
# gives its angle in degrees; flat, it is in radians.
RAY_KEYS = {'range_white': 1.0, 'dropout_base': 1.0, 'dropout_range_k': 1.0,
            'dropout_glancing': 1.0, 'dropout_glancing_angle': math.pi / 2}
RAY_KINDS = ('lidar', 'radar')
DROPOUT_PARTS = {'base': 'dropout_base', 'range_k': 'dropout_range_k',
                 'glancing': 'dropout_glancing', 'glancing_angle_deg': 'dropout_glancing_angle'}


def _flat_rays(source: Mapping, where: str) -> Dict:
    flat = {}
    for key, value in source.items():
        if key in ('kind', 'source'):
            continue
        if key == 'dropout':
            if not isinstance(value, dict) or set(value) - set(DROPOUT_PARTS):
                raise ValueError(f'{where}: dropout is {{{", ".join(DROPOUT_PARTS)}}}')
            for part, v in value.items():
                if part == 'glancing_angle_deg':
                    if isinstance(v, bool) or not isinstance(v, (int, float)):
                        raise ValueError(f'{where}: dropout.glancing_angle_deg: a number')
                    v = math.radians(float(v))
                flat[DROPOUT_PARTS[part]] = v
            continue
        if key not in RAY_KEYS:
            raise ValueError(f'{where}: unknown {key} (use {", ".join(RAY_KEYS)}, or dropout)')
        flat[key] = value
    return flat


def ray_numbers(model: Mapping, overrides: Optional[Mapping] = None,
                where: str = 'the lidar model') -> Dict[str, float]:
    """
    Return a lidar's or the radar's numbers, flat (RAY_KEYS), checked; `overrides` win.

    The file: `range_white` (m, a ray) and `dropout: {base, range_k, glancing,
    glancing_angle_deg}`; an override may nest the same way or use the flat names. A key
    not given is 0: no noise, no ray lost.
    """
    if model.get('kind') not in RAY_KINDS:
        raise ValueError(f"{where}: kind {model.get('kind')!r}, not lidar or radar")
    flat = {**_flat_rays(model, where), **_flat_rays(overrides or {}, where)}
    numbers = {}
    for key, most in RAY_KEYS.items():
        value = flat.get(key, 0.0)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{where}: {key}: a number, not {value!r}')
        if not 0.0 <= float(value) <= most:
            raise ValueError(f'{where}: {key}: {value} is not between 0 and {most:g}')
        numbers[key] = float(value)
    return numbers


# The wheels' encoder model file: what simulator's wheels_model.<key> take (sim-core node.rs
# WHEEL_MODEL_KEYS), but the count, which is vehicle.yaml's encoder_counts_per_rev.
WHEEL_KEYS = {'window': 1.0, 'speed_white': 1.0, 'slip': 0.5, 'slip_per_accel': 0.5}


def wheels_numbers(model: Mapping, overrides: Optional[Mapping] = None,
                   where: str = 'the wheels model') -> Dict[str, float]:
    """Return a wheel encoder's numbers (WHEEL_KEYS), checked; `overrides` win; window > 0."""
    if model.get('kind') != 'wheels':
        raise ValueError(f"{where}: kind {model.get('kind')!r}, not wheels")
    flat = {k: v for k, v in {**model, **(overrides or {})}.items()
            if k not in ('kind', 'source')}
    unknown = sorted(set(flat) - set(WHEEL_KEYS))
    if unknown:
        raise ValueError(f'{where}: unknown {", ".join(unknown)} (use {", ".join(WHEEL_KEYS)})')
    numbers = {}
    for key, most in WHEEL_KEYS.items():
        value = flat.get(key, 0.0)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{where}: {key}: a number, not {value!r}')
        if not 0.0 <= float(value) <= most:
            raise ValueError(f'{where}: {key}: {value} is not between 0 and {most:g}')
        numbers[key] = float(value)
    if numbers['window'] <= 0.0:
        raise ValueError(f'{where}: window: above 0 s (how long the wheel node counts)')
    return numbers
