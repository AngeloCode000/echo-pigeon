"""Track lifecycle management: initiation, association, confirmation, deletion.

Single-target focused but structured as a track list so multi-target
association (project_plan.md Phase 3+) drops in without rework.
Pure numpy module — must not import rclpy so tests run without ROS.
"""

from enum import Enum

import numpy as np

from target_tracker.coordinates import (
    spherical_covariance_to_cartesian,
    spherical_to_cartesian,
)
from target_tracker.ekf import ConstantVelocityEKF
from target_tracker.imm import IMMFilter


class TrackState(Enum):
    TENTATIVE = 'tentative'
    CONFIRMED = 'confirmed'


class Track:
    """One tracked target: an EKF plus hit/miss bookkeeping."""

    def __init__(self, track_id, ekf, start_time):
        self.track_id = track_id
        self.ekf = ekf
        self.state = TrackState.TENTATIVE
        self.hits = 1
        self.misses = 0
        self.consecutive_misses = 0
        self.start_time = start_time

    @property
    def confidence(self):
        return self.hits / (self.hits + self.misses)

    def age(self, now):
        return now - self.start_time


class TrackManager:
    """Turns per-frame detection lists into persistent tracks.

    Detections are (range_m, azimuth_rad, elevation_rad, radial_velocity_mps)
    tuples. Call process_scan once per radar frame — including empty frames,
    which count as misses for every live track. A gap longer than
    max_coast_dt_s (or a backward clock jump) expires all tracks before
    processing the next scan; IDs are never reused.

    Duplicate-track controls (all on by default; set to the old values to
    reproduce the original behaviour):

    * confirmed_first: confirmed tracks pick their detections before
      tentative ones, so a fresh track with a wide covariance cannot steal
      the target's detection from the track that has been following it.
    * extended_gate_chi2: a confirmed track that found nothing inside
      gate_chi2 may take an unclaimed detection inside this wider gate
      (target manoeuvred), and no new track is spawned from a detection
      inside this gate of a confirmed track. 0 disables both.
    * tentative_max_misses: tentative tracks die after this many
      consecutive misses instead of max_misses.
    * merge_chi2: two confirmed tracks whose 6-D states agree within this
      chi-square value (combined covariance) are one target seen twice; the
      one with fewer hits is dropped. Real radar returns several points per
      drone, which otherwise keeps two or more tracks alive on it. 0 disables.

    Motion model and doppler:

    * imm_sigma_accels: two or more process-noise levels (m/s^2) run as an
      IMM of constant-velocity filters (quiet + manoeuvre). Empty keeps the
      single constant-velocity EKF with sigma_accel.
    * doppler_vmax: the chirp's unambiguous radial velocity (m/s). When
      set, doppler innovations are wrapped to the alias nearest the
      prediction, and new tracks are seeded with zero velocity because a
      single aliased doppler says nothing reliable. 0 = no aliasing.
    """

    def __init__(self, sigma_accel=2.0,
                 measurement_noise_diag=(0.1, 0.02, 0.02, 0.1),
                 gate_chi2=9.488, confirm_hits=3, max_misses=5,
                 initial_velocity_sigma=5.0, max_coast_dt_s=1.0,
                 confirmed_first=True, extended_gate_chi2=4 * 9.488,
                 tentative_max_misses=2, merge_chi2=16.81,
                 imm_sigma_accels=(), imm_p_stay=0.95, doppler_vmax=0.0,
                 doppler_gate_frac=0.5):
        self.sigma_accel = sigma_accel
        self.measurement_noise_diag = np.asarray(measurement_noise_diag, dtype=float)
        self.gate_chi2 = gate_chi2
        self.confirm_hits = confirm_hits
        self.max_misses = max_misses
        self.initial_velocity_sigma = initial_velocity_sigma
        self.max_coast_dt_s = max_coast_dt_s
        self.confirmed_first = confirmed_first
        self.extended_gate_chi2 = extended_gate_chi2
        self.tentative_max_misses = tentative_max_misses
        self.merge_chi2 = merge_chi2
        self.imm_sigma_accels = tuple(imm_sigma_accels or ())
        self.imm_p_stay = imm_p_stay
        self.doppler_vmax = doppler_vmax
        self.doppler_gate_frac = doppler_gate_frac
        self.tracks = []
        self._next_id = 1
        self._last_time = None

    def process_scan(self, stamp_s, detections):
        """Advance all tracks to stamp_s and fuse one frame of detections."""
        dt = 0.0
        if self._last_time is not None:
            dt = stamp_s - self._last_time
            if dt < 0.0 or dt > self.max_coast_dt_s:
                # A capped prediction would label an old state as current.
                # Reacquire instead when the clock or stream is discontinuous.
                self.tracks = []
                dt = 0.0
        self._last_time = stamp_s

        for track in self.tracks:
            if dt > 0.0:
                track.ekf.predict(dt)

        measurements = [np.asarray(d, dtype=float) for d in detections]
        unmatched = self._associate(measurements)
        self._merge_duplicates()

        for measurement in unmatched:
            if self._near_confirmed_track(measurement):
                continue
            self._spawn_track(measurement, stamp_s)

        self.tracks = [t for t in self.tracks if not self._expired(t)]
        return self.tracks

    def _merge_duplicates(self):
        if self.merge_chi2 <= 0:
            return
        confirmed = sorted(
            (t for t in self.tracks if t.state is TrackState.CONFIRMED),
            key=lambda t: (-t.hits, t.track_id))
        dropped = set()
        for i, keep in enumerate(confirmed):
            if keep.track_id in dropped:
                continue
            for other in confirmed[i + 1:]:
                if other.track_id in dropped:
                    continue
                diff = keep.ekf.x - other.ekf.x
                combined = keep.ekf.P + other.ekf.P
                if diff @ np.linalg.solve(combined, diff) <= self.merge_chi2:
                    dropped.add(other.track_id)
        if dropped:
            self.tracks = [t for t in self.tracks if t.track_id not in dropped]

    def _expired(self, track):
        if track.state is TrackState.TENTATIVE:
            return track.consecutive_misses >= min(self.tentative_max_misses,
                                                   self.max_misses)
        return track.consecutive_misses >= self.max_misses

    def _near_confirmed_track(self, z):
        if self.extended_gate_chi2 <= 0:
            return False
        return any(t.state is TrackState.CONFIRMED
                   and t.ekf.mahalanobis(z) <= self.extended_gate_chi2
                   for t in self.tracks)

    def _associate(self, measurements):
        """Greedy nearest-Mahalanobis association. Returns unmatched measurements."""
        # Snapshot states first: a track updated this frame must not change
        # the distances used for the remaining tracks' passes.
        d2 = [[track.ekf.mahalanobis(z) for z in measurements]
              for track in self.tracks]
        confirmed = [ti for ti, t in enumerate(self.tracks)
                     if t.state is TrackState.CONFIRMED]
        tentative = [ti for ti, t in enumerate(self.tracks)
                     if t.state is not TrackState.CONFIRMED]
        if self.confirmed_first:
            passes = [(confirmed, self.gate_chi2), (tentative, self.gate_chi2)]
        else:
            passes = [(confirmed + tentative, self.gate_chi2)]
        if self.extended_gate_chi2 > self.gate_chi2:
            passes.append((confirmed, self.extended_gate_chi2))

        used_tracks, used_meas = set(), set()
        for track_ids, gate in passes:
            pairs = sorted((d2[ti][mi], ti, mi)
                           for ti in track_ids if ti not in used_tracks
                           for mi in range(len(measurements))
                           if mi not in used_meas and d2[ti][mi] <= gate)
            for _, ti, mi in pairs:
                if ti in used_tracks or mi in used_meas:
                    continue
                used_tracks.add(ti)
                used_meas.add(mi)
                track = self.tracks[ti]
                track.ekf.update(measurements[mi])
                track.hits += 1
                track.consecutive_misses = 0
                if (track.state is TrackState.TENTATIVE
                        and track.hits >= self.confirm_hits):
                    track.state = TrackState.CONFIRMED

        for ti, track in enumerate(self.tracks):
            if ti not in used_tracks:
                track.misses += 1
                track.consecutive_misses += 1

        return [z for mi, z in enumerate(measurements) if mi not in used_meas]

    def _spawn_track(self, measurement, stamp_s):
        range_m, azimuth, elevation, v_radial = measurement
        position = spherical_to_cartesian(range_m, azimuth, elevation)
        # Seed velocity along the line of sight from the measured doppler;
        # the cross-range components are unknown, so inflate their covariance.
        los = position / max(np.linalg.norm(position), 1e-9)
        velocity = v_radial * los if self.doppler_vmax <= 0.0 else 0.0 * los

        covariance = np.zeros((6, 6))
        covariance[:3, :3] = spherical_covariance_to_cartesian(
            range_m, azimuth, elevation,
            self.measurement_noise_diag[0],
            self.measurement_noise_diag[1],
            self.measurement_noise_diag[2])
        covariance[3:, 3:] = self.initial_velocity_sigma ** 2 * np.eye(3)

        state = np.concatenate([position, velocity])
        if len(self.imm_sigma_accels) >= 2:
            ekf = IMMFilter(state, covariance, self.imm_sigma_accels,
                            self.measurement_noise_diag,
                            p_stay=self.imm_p_stay,
                            doppler_vmax=self.doppler_vmax,
                            doppler_gate_frac=self.doppler_gate_frac)
        else:
            ekf = ConstantVelocityEKF(
                initial_state=state,
                initial_covariance=covariance,
                sigma_accel=self.sigma_accel,
                measurement_noise_diag=self.measurement_noise_diag,
                doppler_vmax=self.doppler_vmax,
                doppler_gate_frac=self.doppler_gate_frac)
        self.tracks.append(Track(self._next_id, ekf, stamp_s))
        self._next_id += 1
