"""Regression tests for duplicate and stray tracks on a single noisy target.

The original lifecycle (greedy association in one pass, every unmatched
detection spawning a track, tentative tracks living as long as confirmed
ones) gave one simulated drone dozens of track IDs a minute. These tests
pin the fixed behaviour; LEGACY reproduces the old settings.
"""

import numpy as np

from target_tracker.coordinates import cartesian_to_spherical, radial_velocity
from target_tracker.track_manager import TrackManager, TrackState

SIGMAS = (0.1, 0.02, 0.02, 0.1)
LEGACY = dict(confirmed_first=False, extended_gate_chi2=0.0,
              tentative_max_misses=8, merge_chi2=0.0)


def figure_eight(t, centre=(8.0, 0.0, 3.0), size=3.0, period=20.0):
    w = 2 * np.pi / period
    pos = np.array([centre[0] + size * np.sin(w * t) * np.cos(w * t),
                    centre[1] + size * np.sin(w * t),
                    centre[2]])
    vel = np.array([size * w * np.cos(2 * w * t), size * w * np.cos(w * t), 0.0])
    return pos, vel


def noisy_detection(rng, pos, vel):
    r, az, el = cartesian_to_spherical(*pos)
    true = np.array([r, az, el, radial_velocity(pos, vel)])
    return tuple(true + rng.normal(0.0, SIGMAS))


def clutter(rng, n):
    out = []
    for _ in range(n):
        r = rng.uniform(2.0, 12.0)
        az = rng.uniform(-1.0, 1.0)
        el = rng.uniform(-0.3, 0.6)
        out.append((r, az, el, rng.normal(0.0, 0.05)))
    return out


def run(seed, seconds=60.0, rate=10.0, pd=0.9, clutter_mean=1.0, **overrides):
    rng = np.random.default_rng(seed)
    kwargs = dict(sigma_accel=3.0, measurement_noise_diag=SIGMAS,
                  confirm_hits=3, max_misses=8)
    kwargs.update(overrides)
    manager = TrackManager(**kwargs)
    near_counts, ids = [], []
    for i in range(int(seconds * rate)):
        t = i / rate
        pos, vel = figure_eight(t)
        dets = clutter(rng, rng.poisson(clutter_mean))
        if rng.random() < pd:
            dets.append(noisy_detection(rng, pos, vel))
        tracks = manager.process_scan(t, dets)
        if t < 1.0:
            continue
        near = [tr for tr in tracks if tr.state is TrackState.CONFIRMED
                and np.linalg.norm(tr.ekf.x[:3] - pos) < 2.0]
        near_counts.append(len(near))
        if near:
            best = min(near, key=lambda tr: np.linalg.norm(tr.ekf.x[:3] - pos))
            ids.append(best.track_id)
    switches = sum(1 for a, b in zip(ids, ids[1:]) if a != b)
    dup_frac = float(np.mean(np.array(near_counts) > 1))
    coverage = float(np.mean(np.array(near_counts) > 0))
    return coverage, dup_frac, switches


def test_one_target_one_track():
    for seed in range(5):
        coverage, dup_frac, switches = run(seed)
        assert coverage > 0.97, (seed, coverage)
        assert dup_frac < 0.02, (seed, dup_frac)
        assert switches <= 2, (seed, switches)


def test_legacy_settings_reproduce_the_duplicates():
    # Guards the test itself: the old lifecycle must still fail it.
    dups = [run(seed, **LEGACY)[1] for seed in range(5)]
    assert max(dups) > 0.1


def test_tentative_track_dies_after_two_misses():
    manager = TrackManager(tentative_max_misses=2, max_misses=8)
    manager.process_scan(0.0, [(6.0, 0.3, 0.1, 0.0)])
    manager.process_scan(0.1, [])
    assert len(manager.tracks) == 1
    manager.process_scan(0.2, [])
    assert manager.tracks == []


def test_no_spawn_next_to_confirmed_track():
    manager = TrackManager(sigma_accel=3.0, measurement_noise_diag=SIGMAS)
    pos, vel = np.array([8.0, 0.0, 3.0]), np.array([1.0, 0.0, 0.0])
    for i in range(10):
        p = pos + vel * i * 0.1
        r, az, el = cartesian_to_spherical(*p)
        manager.process_scan(i * 0.1, [(r, az, el, radial_velocity(p, vel))])
    assert [t.state for t in manager.tracks] == [TrackState.CONFIRMED]
    # Two points off the same drone in one frame: one updates the track,
    # the other must not start a second track beside it.
    p = pos + vel * 1.0
    r, az, el = cartesian_to_spherical(*p)
    vr = radial_velocity(p, vel)
    manager.process_scan(1.0, [(r, az, el, vr), (r + 0.15, az + 0.01, el, vr)])
    assert len(manager.tracks) == 1
