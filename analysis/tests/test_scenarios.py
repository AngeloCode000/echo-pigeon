"""Scenario suite: the harness's simulated runs with pass thresholds.

Each test runs one harness scenario over SCENARIO_SEEDS seeds of
SCENARIO_DURATION seconds (defaults 5 and 30) with the shipped tracker
settings and checks the mean metrics. Limits are set from what the tracker
should do, with room for seed noise, not from today's numbers alone.

xfail tests are known gaps: they record the target and pass (as XPASS,
which fails the run because they are strict) once the gap is closed, so
the limit can be promoted to a normal test.

    python3 -m pytest analysis/tests -q
    ECHO_PIGEON_SRC=<other checkout>/ros2_ws/src python3 -m pytest ...
"""

import math

import pytest

# Single drone, ideal-ish data: one track, no duplicates, honest NEES.
CLEAN = dict(coverage=0.95, id_switches_per_min=0.5, dup_frac=0.0,
             false_tracks_per_min=0.5, nees=(2.0, 4.5))

LIMITS = {
    'A0': CLEAN,                                    # repo simulator
    'A1': CLEAN,                                    # harness replica of A0
    'D': CLEAN,                                     # 5% outliers
    'E5': dict(CLEAN, dup_frac=0.01, false_tracks_per_min=1.0),  # clutter
    'E10': dict(CLEAN, dup_frac=0.02, false_tracks_per_min=6.0),
    # Multipath ghost: the drone's own track must stay clean (the ghost's
    # persistent false track is a known gap, see the xfail below).
    'F': dict(coverage=0.95, id_switches_per_min=0.5, dup_frac=0.0,
              nees=(2.0, 4.5)),
    # Multi-point returns with clustering: no duplicate storm.
    'H2': dict(coverage=0.95, id_switches_per_min=10.0, dup_frac=0.1),
    # Fast circle: the filter must beat raw detections and stay honest.
    'J1': dict(coverage=0.95, id_switches_per_min=0.5, dup_frac=0.0,
               nees=(2.0, 6.0)),
}


def check(m, limits):
    failures = []
    for key, limit in limits.items():
        value = m[key]
        if isinstance(limit, tuple):
            ok = limit[0] <= value <= limit[1]
        elif key == 'coverage':
            ok = value >= limit
        else:
            ok = value <= limit
        if not ok or (isinstance(value, float) and math.isnan(value)):
            failures.append(f'{key}={value:.3f} (limit {limit})')
    return failures


@pytest.mark.parametrize('name', sorted(LIMITS))
def test_scenario_limits(metrics, name):
    failures = check(metrics(name), LIMITS[name])
    assert not failures, f'{name}: ' + ', '.join(failures)


def test_fast_target_beats_raw_detections(metrics):
    m = metrics('J1')
    assert m['rmse'] < m['base_rmse'], (m['rmse'], m['base_rmse'])


def test_aliasing_costs_no_coverage(metrics):
    # J2 and J3 differ only in doppler aliasing (hardware chirp limits).
    aliased, clean = metrics('J2'), metrics('J3')
    assert aliased['coverage'] >= clean['coverage'] - 0.10, (
        aliased['coverage'], clean['coverage'])


@pytest.mark.xfail(strict=True, reason='multipath ghost keeps a confirmed '
                   'false track; needs ghost rejection')
def test_multipath_ghost_is_rejected(metrics):
    assert metrics('F')['false_tracks_per_min'] <= 0.5


@pytest.mark.xfail(strict=True, reason='multi-point returns still split '
                   'into extra track IDs and overconfident NEES')
def test_multi_point_returns_hold_one_track(metrics):
    assert not check(metrics('H2'), dict(id_switches_per_min=1.0,
                                         nees=(2.0, 4.5)))
