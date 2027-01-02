"""Read-only prediction profiles. All quantities use SI and angles in rad."""

import json
import math
from configparser import ConfigParser
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Vehicle:
    """Store a resolved parameter set and the origin of each prediction value."""

    profile: str
    lf: float
    lr: float
    wheelbase: float
    m: float
    iz: float
    mu: float
    bf: float
    br: float
    cf: float
    cr: float
    df: float
    dr: float
    length: float
    width: float
    steer_max: float
    rate_max: float
    a_max: float
    v_min: float
    v_max: float
    v_switch: float
    low: float
    high: float
    battery: str
    sources: dict[str, str]

    @property
    def body_offset(self):
        """Body center ahead of the CG [m]. Gym centers its body on the CG.

        The CAR outline is assumed centered between the axles, because the
        overhangs are not measured.
        """
        return 0. if self.profile == 'sim' else .5*(self.lf-self.lr)

    @property
    def envelope_length(self):
        """Length of the CG-centered box that encloses the offset body [m]."""
        return self.length+2*abs(self.body_offset)


# Ranges reject common unit mistakes for this 1/10 scale platform. They do
# not constitute validated physical limits. Calibration keys include units.
_CALIBRATION = {
    'mass_kg': ('m', 0.2, 20),
    'iz_kg_m2': ('iz', 0.001, 2),
    'lf_m': ('lf', 0.02, 0.4),
    'lr_m': ('lr', 0.02, 0.4),
    'wheelbase_m': ('wheelbase', 0.1, 0.5),
    'mu': ('mu', 0.05, 3),
    'bf_per_rad': ('bf', 0.01, 100),
    'br_per_rad': ('br', 0.01, 100),
    'cf': ('cf', 0.01, 2),
    'cr': ('cr', 0.01, 2),
    'df_n': ('df', 0.01, 600),
    'dr_n': ('dr', 0.01, 600),
    'drive_accel_max_mps2': ('a_max', 0.01, 50),
    'steering_rate_max_radps': ('rate_max', 0.01, 50),
    'steering_max_rad': ('steer_max', 0.01, 1.2),
}


def _mapping(path):
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'Expected YAML mapping in {path}')
    return data


def _number(key, value, lo, hi):
    if (type(value) not in (int, float) or not lo <= value <= hi
            or not math.isfinite(value)):
        raise ValueError(f'{key} must be a finite SI number in [{lo}, {hi}]')
    return float(value)


def vesc_forward_limit(config):
    """Convert the driver's configured forward eRPM ceiling to m/s."""
    params = _mapping(Path(config))['vesc/**']['ros__parameters']
    gain = params['speed_to_erpm_gain']
    offset = params['speed_to_erpm_offset']
    maximum = params['speed_max']
    if (not all(type(v) in (float, int) and math.isfinite(v) for v in (gain, offset, maximum))
            or gain <= 0 or maximum <= 0 or maximum <= offset):
        raise ValueError('Invalid VESC forward speed calibration')
    limit = (maximum - offset) / gain
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError('Invalid VESC forward speed limit')
    return limit


def load_vehicle(profile='sim', calibration_file='', stack_config=None,
                 config_dir=None):
    """Read installed config directories or use the source tree in offline tests."""
    if profile not in ('sim', 'jsnd_car'):
        raise ValueError(f'Unknown vehicle_profile: {profile}')
    package = Path(__file__).resolve().parents[1]
    profiles_path = Path(config_dir or package / 'config') / 'vehicles.yaml'
    profiles = _mapping(profiles_path)
    cfg = profiles[profile]
    root = Path(stack_config or package.parent / 'stack_master' / 'config')
    directory = cfg['directory']
    if directory != {'sim': 'SIM', 'jsnd_car': 'CAR'}[profile]:
        raise ValueError(f'Wrong dynamics directory for {profile}')
    dynamics_path = root / directory / 'dynamics.yaml'
    dyn = _mapping(dynamics_path)
    ini_path = root / directory / 'racecar_f110.ini'
    parser = ConfigParser(interpolation=None)
    parser.read(ini_path, encoding='utf-8')
    # Read only the tire record. CAR's vehicle_params_mintime includes inline
    # comments inside its JSON object and is not a source for these parameters.
    tires = json.loads(parser.get('OPTIMIZATION_OPTIONS', 'tire_params_mintime'))

    values = {}
    sources = {}

    def put(name, value, origin):
        values[name] = value
        sources[name] = origin

    for name, key in (('lf', 'lf'), ('lr', 'lr'), ('m', 'm'), ('iz', 'I'),
                      ('mu', 'mu'), ('a_max', 'a_max'), ('v_min', 'v_min'),
                      ('v_max', 'v_max'), ('v_switch', 'v_switch')):
        put(name, dyn[key], f'{dynamics_path}:{key}')
    for name, key in (('steer_max', 's'), ('rate_max', 'sv')):
        negative = _number(key + '_min', dyn[key + '_min'], -50, -0.01)
        positive = _number(key + '_max', dyn[key + '_max'], 0.01, 50)
        put(name, min(positive, -negative), f'{dynamics_path}:{key}_min,{key}_max')
    for name, key in (('bf', 'B_front'), ('br', 'B_rear'),
                      ('cf', 'C_front'), ('cr', 'C_rear')):
        put(name, tires[key], f'{ini_path}:tire_params_mintime.{key}')
    for name in ('length', 'width'):
        if profile == 'sim':
            put(name, dyn[name], f'{dynamics_path}:{name}')
        else:
            put(name, cfg['measured'][name + '_m'],
                f'{profiles_path}:{profile}.measured.{name}_m (team Notion)')
    put('low', profiles['low_mps'], f'{profiles_path}:low_mps')
    put('high', profiles['high_mps'], f'{profiles_path}:high_mps')
    put('wheelbase', cfg['wheelbase_m'], f'{profiles_path}:{profile}.wheelbase_m')
    if calibration_file:
        path = Path(calibration_file).expanduser()
        calibration = _mapping(path)
        if set(calibration) - {'sim', 'jsnd_car'}:
            raise ValueError('Calibration must be keyed by sim or jsnd_car')
        overrides = calibration.get(profile)
        if overrides is not None:
            if not isinstance(overrides, dict) or set(overrides) - _CALIBRATION.keys():
                raise ValueError('Unknown calibration key or unit')
            for key, value in overrides.items():
                if value is not None and value != '':
                    name = _CALIBRATION[key][0]
                    put(name, value, f'{path}:{profile}.{key}')

    for key, (name, low, high) in _CALIBRATION.items():
        if name in values:
            values[name] = _number(key, values[name], low, high)
    for name, low, high in (('v_min', -50, -0.01), ('v_max', 0.01, 100),
                            ('v_switch', 0.01, 100), ('low', 0.05, 1),
                            ('high', 0.1, 2), ('length', 0.1, 1), ('width', 0.05, 1)):
        values[name] = _number(name, values[name], low, high)
    if not values['low'] < values['high'] <= values['v_max']:
        raise ValueError('Expected low < high <= v_max')
    wheelbase = values['lf'] + values['lr']
    if (not math.isclose(values['wheelbase'], wheelbase, abs_tol=1e-6)
            or wheelbase > values['length']):
        raise ValueError('Expected lf_m + lr_m = wheelbase_m <= length_m')
    put('wheelbase', wheelbase, f"lf + lr, checked with {sources['wheelbase']}")
    for name, opposite in (('df', 'lr'), ('dr', 'lf')):
        if name not in values:
            put(name, values['mu'] * values['m'] * 9.81 * values[opposite] / wheelbase,
                f'static axle load: mu * m * 9.81 * {opposite} / (lf + lr)')
    return Vehicle(profile=profile, battery=cfg.get('battery', 'simulation'),
                   sources=sources, **values)
