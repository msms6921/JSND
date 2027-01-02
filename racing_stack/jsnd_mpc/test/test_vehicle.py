"""Vehicle profile tests intentionally run without ROS and without changing Gym."""

import json
from dataclasses import asdict
from pathlib import Path
from shutil import copytree

from jsnd_mpc.control import Control
from jsnd_mpc.vehicle import load_vehicle

import pytest

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
STACK = PACKAGE.parent / 'stack_master' / 'config'


def calibration(tmp_path, overrides):
    """Write a temporary CAR calibration without modifying repository files."""
    path = tmp_path / 'measured.yaml'
    path.write_text(yaml.safe_dump({'jsnd_car': overrides}))
    return path


@pytest.mark.parametrize('profile,expected,mass', [
    ('sim', (0.15875, 0.17145, 0.33020, 0.58, 0.2032), 3.47),
    ('jsnd_car', (0.180, 0.144, 0.324, 0.530, 0.290), 4.05),
])
def test_profiles(profile, expected, mass):
    """Check nominal dimensions, static axle loads, and recorded provenance."""
    p = load_vehicle(profile)
    assert (p.lf, p.lr, p.wheelbase, p.length, p.width) == pytest.approx(expected)
    assert (p.m, p.iz, p.mu) == pytest.approx((mass, 0.04712, 1.0489))
    assert (p.bf, p.br, p.cf, p.cr) == pytest.approx((7.4, 7.4, 1.2, 1.2))
    assert (p.df + p.dr) / p.mu == pytest.approx(p.m * 9.81)
    assert p.df * p.lf == pytest.approx(p.dr * p.lr)
    assert ('measured' in p.sources['length']) == (profile == 'jsnd_car')
    assert 'racecar_f110.ini' in p.sources['bf']
    assert 'dynamics.yaml' in p.sources['m']
    assert json.loads(json.dumps(asdict(p), allow_nan=False)) == asdict(p)
    assert load_vehicle(profile, PACKAGE / 'config/calibration.example.yaml') == p


def test_body_envelope_covers_offset_body():
    """The checked box is centered on the CG and must reach the real bumper."""
    p = load_vehicle('jsnd_car')
    assert p.body_offset == pytest.approx(.018)
    assert p.envelope_length/2 == pytest.approx(p.length/2+.018)
    assert Control(p, hardware=True).body_length == p.envelope_length
    sim = load_vehicle('sim')
    assert (sim.body_offset, sim.envelope_length) == (0., sim.length)


def test_override_isolation(tmp_path):
    """Apply only selected, non-empty fields and recompute the remaining D."""
    overrides = {
        'mass_kg': 4.0, 'iz_kg_m2': 0.05, 'lf_m': 0.158, 'lr_m': 0.170,
        'wheelbase_m': 0.328, 'bf_per_rad': 8.0, 'df_n': 15.0, 'cf': None,
        'br_per_rad': '', 'drive_accel_max_mps2': 1.4,
        'steering_rate_max_radps': 2.1, 'steering_max_rad': 0.29,
    }
    path = calibration(tmp_path, overrides)
    p = load_vehicle('jsnd_car', path)
    assert (p.m, p.iz, p.lf, p.lr, p.wheelbase) == pytest.approx((4, 0.05, 0.158, 0.17, 0.328))
    assert (p.a_max, p.rate_max, p.steer_max) == (1.4, 2.1, 0.29)
    assert (p.bf, p.br, p.cf, p.df) == (8.0, 7.4, 1.2, 15.0)
    assert p.dr == pytest.approx(p.m * 9.81 * p.mu * p.lf / p.wheelbase)
    assert str(path) in p.sources['bf']
    assert p.sources['cf'] == load_vehicle('jsnd_car').sources['cf']
    assert load_vehicle('sim', path) == load_vehicle('sim')
    assert load_vehicle('jsnd_car').m == 4.05


def test_reads_selected_gym_config_and_ini(tmp_path):
    """Verify parameters follow the selected source files and remain read-only."""
    source = tmp_path / 'SIM'
    copytree(STACK / 'SIM', source)
    dyn = source / 'dynamics.yaml'
    original = yaml.safe_load(dyn.read_text())
    original.update(m=3.88, width=0.31, sv_min=-1.6)
    dyn.write_text(yaml.safe_dump(original))
    ini = source / 'racecar_f110.ini'
    ini.write_text(ini.read_text().replace('"B_front": 7.4', '"B_front": 8.2'))
    p = load_vehicle(stack_config=tmp_path)
    assert (p.m, p.width, p.rate_max, p.bf, p.br) == (3.88, 0.31, 1.6, 8.2, 7.4)
    assert yaml.safe_load(dyn.read_text()) == original


@pytest.mark.parametrize('bad', [
    {'mass_kg': 0}, {'iz_kg_m2': -0.3}, {'mu': float('nan')},
    {'bf_per_rad': float('inf')}, {'cf': True}, {'mass_g': 3470},
    {'mass_kg': 3470}, {'lf_m': 0.13}, {'wheelbase_m': 0.33},
    {'steering_max_rad': 20}, {'drive_accel_max_mps2': '1.2 m/s²'},
])
def test_bad_calibration(tmp_path, bad):
    """Reject incorrect units, invalid numbers, and inconsistent dimensions."""
    with pytest.raises(ValueError):
        load_vehicle('jsnd_car', calibration(tmp_path, bad))


def test_invalid_profile():
    """Reject unknown modes before reading any files."""
    with pytest.raises(ValueError):
        load_vehicle('car')
