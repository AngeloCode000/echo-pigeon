"""Interacting multiple model (IMM) filter over constant-velocity EKFs.

Each model is a ConstantVelocityEKF with its own process noise: a quiet
model for steady flight and a manoeuvre model for turns and speed
changes. The IMM mixes them every frame by how well each explains the
measurements, so the track's covariance grows during a turn instead of
the filter staying confident in a straight-line prediction.

Exposes the same x, P, predict, mahalanobis and update interface as
ConstantVelocityEKF so TrackManager can use either.
Pure numpy module — must not import rclpy so tests run without ROS.
"""

import numpy as np

from target_tracker.ekf import ConstantVelocityEKF


class IMMFilter:

    def __init__(self, initial_state, initial_covariance, sigma_accels,
                 measurement_noise_diag, p_stay=0.95, doppler_vmax=0.0,
                 doppler_gate_frac=0.5):
        self.models = [
            ConstantVelocityEKF(initial_state, initial_covariance, q,
                                measurement_noise_diag, doppler_vmax,
                                doppler_gate_frac)
            for q in sigma_accels]
        n = len(self.models)
        if n < 2:
            raise ValueError('IMM needs at least two models')
        self.transition = np.full((n, n), (1.0 - p_stay) / (n - 1))
        np.fill_diagonal(self.transition, p_stay)
        self.mu = np.full(n, 1.0 / n)
        self._combine()

    @property
    def mode_probabilities(self):
        return self.mu.copy()

    def _combine(self):
        self.x = sum(m * f.x for m, f in zip(self.mu, self.models))
        self.P = sum(m * (f.P + np.outer(f.x - self.x, f.x - self.x))
                     for m, f in zip(self.mu, self.models))

    def predict(self, dt):
        # Mixing: each model starts from a blend of all models' estimates.
        c = self.transition.T @ self.mu
        mix = (self.transition * self.mu[:, None]) / np.maximum(c, 1e-300)
        xs = [f.x.copy() for f in self.models]
        Ps = [f.P.copy() for f in self.models]
        for j, f in enumerate(self.models):
            x0 = sum(mix[i, j] * xs[i] for i in range(len(xs)))
            P0 = sum(mix[i, j] * (Ps[i] + np.outer(xs[i] - x0, xs[i] - x0))
                     for i in range(len(xs)))
            f.x, f.P = x0, P0
            f.predict(dt)
        self.mu = c
        self._combine()

    def mahalanobis(self, z):
        # Gate on the combined estimate, the same one that is published.
        f = self.models[0]
        probe = ConstantVelocityEKF(self.x, self.P, f.sigma_accel,
                                    np.sqrt(np.diag(f.R)), f.doppler_vmax,
                                    f.doppler_gate_frac)
        return probe.mahalanobis(z)

    def update(self, z):
        loglik = np.array([f.update(z) for f in self.models])
        prior = self.mu
        w = np.log(np.maximum(prior, 1e-300)) + loglik
        w -= w.max()
        mu = np.exp(w)
        self.mu = mu / mu.sum()
        self._combine()
        m = loglik.max()
        return float(m + np.log(np.exp(loglik - m) @ prior))
