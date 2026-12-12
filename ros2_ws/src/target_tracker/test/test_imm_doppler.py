"""Tests for the IMM motion model and aliased-doppler handling."""

import numpy as np

from target_tracker.coordinates import cartesian_to_spherical, radial_velocity
from target_tracker.ekf import ConstantVelocityEKF
from target_tracker.imm import IMMFilter
from target_tracker.track_manager import TrackManager, TrackState

SIGMAS = (0.1, 0.02, 0.02, 0.1)
VMAX = 0.966


def measure(position, velocity, rng=None, vmax=0.0):
    r, az, el = cartesian_to_spherical(*position)
    z = np.array([r, az, el, radial_velocity(position, velocity)])
    if rng is not None:
        z += rng.normal(0.0, SIGMAS)
    if vmax > 0.0:
        z[3] = (z[3] + vmax) % (2.0 * vmax) - vmax
    return z


def straight_then_turn(t):
    """5 m/s straight leg for 4 s, then a 2 m radius turn (12.5 m/s^2)."""
    start = np.array([4.0, -6.0, 2.0])
    v0 = np.array([0.0, 5.0, 0.0])
    if t <= 4.0:
        return start + v0 * t, v0
    centre = start + v0 * 4.0 + np.array([2.0, 0.0, 0.0])
    w = 5.0 / 2.0
    a = np.pi - w * (t - 4.0)
    pos = centre + 2.0 * np.array([np.cos(a), np.sin(a), 0.0])
    vel = 5.0 * np.array([np.sin(a), -np.cos(a), 0.0])
    return pos, vel


def run_filter(make, seed, dt=0.1, duration=8.0):
    rng = np.random.default_rng(seed)
    pos, vel = straight_then_turn(0.0)
    f = make(np.concatenate([pos, vel]))
    errors = []
    for k in range(1, int(duration / dt) + 1):
        pos, vel = straight_then_turn(k * dt)
        f.predict(dt)
        f.update(measure(pos, vel, rng))
        if k * dt > 4.0:
            errors.append(np.linalg.norm(f.x[:3] - pos))
    return float(np.sqrt(np.mean(np.square(errors)))), f


def test_imm_beats_single_quiet_model_through_a_turn():
    cov = np.diag([0.1] * 3 + [1.0] * 3)

    def cv(x):
        return ConstantVelocityEKF(x, cov, 1.0, SIGMAS)

    def imm(x):
        return IMMFilter(x, cov, (1.0, 8.0), SIGMAS)

    cv_rmse = np.mean([run_filter(cv, s)[0] for s in range(5)])
    imm_rmse = np.mean([run_filter(imm, s)[0] for s in range(5)])
    assert imm_rmse < 0.8 * cv_rmse


def test_imm_mode_probabilities_follow_the_manoeuvre():
    cov = np.diag([0.1] * 3 + [1.0] * 3)
    _, f = run_filter(lambda x: IMMFilter(x, cov, (1.0, 8.0), SIGMAS), 0)
    mu = f.mode_probabilities
    assert abs(mu.sum() - 1.0) < 1e-9
    assert mu[1] > mu[0]


def test_aliased_doppler_innovation_uses_nearest_alias():
    pos = np.array([5.0, 0.0, 0.0])
    vel = np.array([1.5, 0.0, 0.0])        # radial 1.5 m/s, beyond vmax
    cov = np.diag([0.01] * 3 + [0.01] * 3)
    f = ConstantVelocityEKF(np.concatenate([pos, vel]), cov, 1.0, SIGMAS,
                            doppler_vmax=VMAX)
    z = measure(pos, vel, vmax=VMAX)
    assert abs(z[3]) < VMAX
    assert abs(f.innovation(z)[3]) < 1e-9


def test_doppler_ignored_while_its_alias_is_ambiguous():
    pos = np.array([5.0, 0.0, 0.0])
    cov = np.diag([0.01] * 3 + [25.0] * 3)  # new track: velocity unknown
    f = ConstantVelocityEKF(np.concatenate([pos, np.zeros(3)]), cov, 1.0,
                            SIGMAS, doppler_vmax=VMAX)
    z_a = measure(pos, np.zeros(3))
    z_b = z_a.copy()
    z_b[3] = 0.9
    assert f.mahalanobis(z_a) == f.mahalanobis(z_b)


def test_track_manager_follows_target_faster_than_vmax():
    rng = np.random.default_rng(1)
    manager = TrackManager(measurement_noise_diag=SIGMAS,
                           imm_sigma_accels=(1.0, 8.0), doppler_vmax=VMAX)
    vel = np.array([2.5, 0.5, 0.0])        # radial speed ~2.5 m/s
    start = np.array([3.0, -1.0, 1.0])
    ids = set()
    for k in range(80):
        t = 0.1 * k
        pos = start + vel * t
        tracks = manager.process_scan(t, [measure(pos, vel, rng, vmax=VMAX)])
        ids |= {tr.track_id for tr in tracks
                if tr.state is TrackState.CONFIRMED}
    confirmed = [tr for tr in manager.tracks
                 if tr.state is TrackState.CONFIRMED]
    assert len(ids) == 1
    assert len(confirmed) == 1
    assert np.linalg.norm(confirmed[0].ekf.x[3:] - vel) < 0.5
