"""Shared set-up for the scenario suite.

The suite runs the offline harness (analysis/scripts/sim_realism.py) with
the tracker settings that ship in radar_bringup's param files, so it
scores what a launch would run. ECHO_PIGEON_SRC points it at another
checkout's ros2_ws/src (for example main) to score that tracker instead.
"""

import inspect
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import sim_realism  # noqa: E402

SEEDS = int(os.environ.get('SCENARIO_SEEDS', '5'))
DURATION = float(os.environ.get('SCENARIO_DURATION', '30'))
SIGMA_KEYS = ('sigma_range_m', 'sigma_azimuth_rad', 'sigma_elevation_rad',
              'sigma_doppler_mps')


def shipped_tracker(which):
    """TrackManager settings from <which>_params.yaml ('sim' or 'hardware')."""
    path = os.path.join(sim_realism.SRC, 'radar_bringup', 'config',
                        f'{which}_params.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['tracker_node']['ros__parameters']
    accepted = inspect.signature(sim_realism.TrackManager).parameters
    trk = {k: v for k, v in params.items() if k in accepted}
    trk['measurement_noise_diag'] = tuple(params[k] for k in SIGMA_KEYS)
    return trk


_cache = {}


def evaluate(name):
    """Mean metrics for one scenario with the shipped tracker settings.

    Scenarios that model the AWR6843ISK's limits use hardware_params.yaml;
    the rest use sim_params.yaml.
    """
    if name not in _cache:
        _, scen = sim_realism.scenario(name)
        hw = scen.get('model', {}).get('hw_limits', False)
        sim_realism.TRK_EXTRA.clear()
        sim_realism.TRK_EXTRA.update(
            shipped_tracker('hardware' if hw else 'sim'))
        try:
            _cache[name] = sim_realism.evaluate(name, SEEDS, DURATION)
        finally:
            sim_realism.TRK_EXTRA.clear()
    return _cache[name]


@pytest.fixture
def metrics():
    return evaluate
