"""Stress the Echo Pigeon tracker with less idealized simulated radar data.

Drives the repo's own pure-numpy modules (filters, DBSCAN, TrackManager)
frame by frame, the same chain the ROS nodes run, without ROS. The
measurement model below extends radar_simulator.MeasurementModel with
effects the Phase 0 simulator leaves out: noise mismatch, heavy tails,
moving clutter, ground multipath, SNR-driven and bursty misses, multi-point
returns with rotor micro-Doppler, the AWR6843ISK cfg's FOV/range/velocity
limits (aliasing, quantization), radar tilt and host-timestamp jitter.

Usage:  python3 analysis/scripts/sim_realism.py [--seeds 20] [--duration 60]
"""

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# ECHO_PIGEON_SRC points the harness at another checkout's ros2_ws/src,
# e.g. to score main against the same scenarios.
SRC = os.environ.get('ECHO_PIGEON_SRC',
                     os.path.join(HERE, '..', '..', 'ros2_ws', 'src'))
for pkg in ('target_tracker', 'radar_preprocessor', 'radar_simulator'):
    sys.path.insert(0, os.path.join(SRC, pkg))
# The scorer always comes from this checkout, so both sides are scored alike;
# so does the driver's frame clock (--frame-clock).
for pkg in ('data_logger', 'ti_radar_driver'):
    sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2_ws', 'src', pkg))

from data_logger.scoring import score_frames  # noqa: E402

from radar_preprocessor.clustering import dbscan, reduce_clusters  # noqa: E402
from radar_preprocessor.filters import (  # noqa: E402
    range_filter, snr_filter, static_clutter_filter)
from radar_simulator.measurement_model import (  # noqa: E402
    Measurement, MeasurementModel)
from radar_simulator.trajectories import Circle, FigureEight  # noqa: E402
from target_tracker.coordinates import (  # noqa: E402
    cartesian_to_spherical, radial_velocity, spherical_to_cartesian)
from target_tracker.track_manager import TrackManager, TrackState  # noqa: E402
from ti_radar_driver.frame_timing import FrameClock  # noqa: E402

# Limits implied by config/awr6843isk_default.cfg (see report for derivation).
HW_VMAX = 0.966          # m/s, unambiguous radial velocity (3 TX TDM)
HW_VRES = 0.121          # m/s, 16 doppler bins
HW_RRES = 0.0436         # m, 3.44 GHz bandwidth
HW_RMAX_CFAR = 8.92      # m, cfarFovCfg range window
HW_AZ_FOV = np.radians(60.0)
HW_EL_FOV = np.radians(20.0)

SIM_SIGMAS = (0.1, 0.02, 0.02, 0.1)       # sim_params.yaml (sim + tracker)
HW_SIGMAS = (0.1, 0.05, 0.1, 0.15)        # hardware_params.yaml tracker guess

SIM_PRE = dict(min_snr_db=5.0, min_range_m=0.3, max_range_m=30.0,
               static=True, min_abs_v=0.05, cluster=False,
               eps=0.5, min_samples=2, keep_noise=True)
SIM_TRK = dict(sigma_accel=3.0, measurement_noise_diag=SIM_SIGMAS,
               gate_chi2=9.488, confirm_hits=3, max_misses=8,
               initial_velocity_sigma=5.0, max_coast_dt_s=1.0)


def rot_tilt(tilt_deg):
    """World -> radar rotation for a radar pitched up by tilt_deg."""
    t = np.radians(tilt_deg)
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class Hover:
    """Wraps a trajectory and freezes it for [t0, t1) (hover segment)."""

    def __init__(self, base, t0, t1):
        self.base, self.t0, self.t1 = base, t0, t1

    def _tt(self, t):
        if t < self.t0:
            return t
        if t < self.t1:
            return self.t0
        return t - (self.t1 - self.t0)

    def position(self, t):
        return self.base.position(self._tt(t))

    def velocity(self, t):
        if self.t0 <= t < self.t1:
            return np.zeros(3)
        return self.base.velocity(self._tt(t))


class RealismModel:
    """Truth (radar frame) -> list of Measurement, with optional realism."""

    def __init__(self, rng, sigmas=SIM_SIGMAS, pd=0.9, pd_mode='const',
                 burst_len=None, base_snr_db=25.0, snr_law=20.0,
                 outlier_p=0.0, outlier_scale=10.0,
                 clutter_mean=0.5, clutter_v_sigma=0.05,
                 ghost_p=0.0, radar_height=1.0, tilt_deg=0.0,
                 pts_mean=0.0, pt_spread=0.15, micro_p=0.0, micro_v=3.0,
                 hw_limits=False, alias=True):
        self.rng = rng
        self.sigmas = np.asarray(sigmas, float)
        self.pd, self.pd_mode, self.burst_len = pd, pd_mode, burst_len
        self.base_snr_db, self.snr_law = base_snr_db, snr_law
        self.outlier_p, self.outlier_scale = outlier_p, outlier_scale
        self.clutter_mean, self.clutter_v_sigma = clutter_mean, clutter_v_sigma
        self.ghost_p, self.radar_height = ghost_p, radar_height
        self.R = rot_tilt(tilt_deg)
        self.pts_mean, self.pt_spread = pts_mean, pt_spread
        self.micro_p, self.micro_v = micro_p, micro_v
        self.hw = hw_limits
        self.alias = alias
        self._bad = False

    # -- detection probability -------------------------------------------
    def _mean_snr(self, r):
        return (self.base_snr_db
                - self.snr_law * np.log10(max(r, 0.1) / 5.0))

    def _detected(self, r):
        if self.pd_mode == 'swerling1':
            snr_lin = 10 ** (self._mean_snr(r) / 10)
            pd = np.exp(np.log(1e-6) / (1 + snr_lin))
            return self.rng.random() < pd
        if self.burst_len:
            # Gilbert-Elliott: mean miss-burst length burst_len frames,
            # long-run detection probability self.pd.
            p_bg = 1.0 / self.burst_len
            p_gb = p_bg * (1 - self.pd) / self.pd
            if self._bad:
                self._bad = self.rng.random() > p_bg
            else:
                self._bad = self.rng.random() < p_gb
            return not self._bad
        return self.rng.random() < self.pd

    # -- one point --------------------------------------------------------
    def _point(self, p, v, snr):
        r, az, el = cartesian_to_spherical(*p)
        z = np.array([r, az, el, radial_velocity(p, v)])
        noise = self.rng.normal(0.0, self.sigmas)
        if self.outlier_p and self.rng.random() < self.outlier_p:
            noise *= self.outlier_scale
        z = z + noise
        z[0] = max(z[0], 0.01)
        return self._hw(Measurement(*z, snr))

    def _hw(self, m):
        if not self.hw:
            return m
        if (abs(m.azimuth_rad) > HW_AZ_FOV or abs(m.elevation_rad) > HW_EL_FOV
                or m.range_m > HW_RMAX_CFAR):
            return None
        v = m.radial_velocity_mps
        if self.alias:
            v = ((v + HW_VMAX) % (2 * HW_VMAX)) - HW_VMAX
        m.radial_velocity_mps = round(v / HW_VRES) * HW_VRES
        m.range_m = round(m.range_m / HW_RRES) * HW_RRES
        return m

    def frame(self, p_world, v_world):
        p, v = self.R @ p_world, self.R @ v_world
        out = []
        r = np.linalg.norm(p)
        if self._detected(r):
            snr = self._mean_snr(r) + self.rng.normal(0, 2.0)
            n = 1 + (self.rng.poisson(self.pts_mean) if self.pts_mean else 0)
            for i in range(n):
                pi, vi = p, v
                if i > 0:
                    pi = p + self.rng.normal(0, self.pt_spread, 3)
                    if self.rng.random() < self.micro_p:
                        # Rotor return: doppler unrelated to body motion.
                        los = pi / np.linalg.norm(pi)
                        vi = v + los * (self.rng.uniform(-self.micro_v,
                                                          self.micro_v)
                                        - radial_velocity(pi, v))
                m = self._point(pi, vi, snr - 3.0 * (i > 0))
                if m is not None:
                    out.append(m)
            if self.ghost_p and self.rng.random() < self.ghost_p:
                # Specular ground bounce: mirror image below the ground plane.
                h = self.radar_height
                pg_w = np.array([p_world[0], p_world[1], -2 * h - p_world[2]])
                vg_w = np.array([v_world[0], v_world[1], -v_world[2]])
                m = self._point(self.R @ pg_w, self.R @ vg_w, snr - 6.0)
                if m is not None:
                    out.append(m)
        for _ in range(self.rng.poisson(self.clutter_mean)):
            m = Measurement(self.rng.uniform(1.0, 15.0),
                            self.rng.uniform(-1.0, 1.0),
                            self.rng.uniform(-0.3, 0.8),
                            self.rng.normal(0.0, self.clutter_v_sigma),
                            8.0 + self.rng.normal(0.0, 2.0))
            m = self._hw(m)
            if m is not None:
                out.append(m)
        return out


def preprocess(dets, pre):
    dets = snr_filter(dets, pre['min_snr_db'])
    dets = range_filter(dets, pre['min_range_m'], pre['max_range_m'])
    if pre['static']:
        dets = static_clutter_filter(dets, pre['min_abs_v'])
    if dets and pre['cluster']:
        pts = np.array([spherical_to_cartesian(d.range_m, d.azimuth_rad,
                                               d.elevation_rad) for d in dets])
        labels = dbscan(pts, pre['eps'], pre['min_samples'])
        out = []
        for c, dop, _ in reduce_clusters(dets, pts, labels, pre['keep_noise']):
            r, az, el = cartesian_to_spherical(*c)
            out.append((float(r), float(az), float(el), dop))
        return out
    return [(d.range_m, d.azimuth_rad, d.elevation_rad,
             d.radial_velocity_mps) for d in dets]


def run_once(seed, scen, duration):
    rng = np.random.default_rng(seed)
    traj = scen['traj']()
    rate = scen.get('rate', 10.0)
    dt = 1.0 / rate
    R = rot_tilt(scen.get('model', {}).get('tilt_deg', 0.0))
    if scen.get('repo_model'):
        model = MeasurementModel(*SIM_SIGMAS, detection_probability=0.9,
                                 clutter_mean_count=0.5, seed=seed)
    else:
        model = RealismModel(rng, **scen.get('model', {}))
    pre = dict(SIM_PRE, **scen.get('pre', {}))
    trk = dict(SIM_TRK, **scen.get('trk', {}))
    trk.update(TRK_EXTRA)
    m = scen.get('model', {})
    if HW_VMAX_TO_TRACKER and m.get('hw_limits') and m.get('alias', True):
        # The tracker is told the chirp's unambiguous velocity, as
        # hardware_params.yaml does.
        trk['doppler_vmax'] = HW_VMAX
    mgr = TrackManager(**trk)
    timing = scen.get('timing', {})
    lat = timing.get('latency', 0.0)
    jit = timing.get('jitter_mean', 0.0)
    stall_p = timing.get('stall_p', 0.0)
    drop_p = timing.get('drop_p', 0.0)

    n = int(duration * rate)
    last_stamp = -1e9
    clock = (FrameClock(dt, latency_s=max(lat + LATENCY_ERROR, 0.0),
                        data_baud=0)
             if FRAME_CLOCK and timing else None)
    rows = []
    target_kept = target_total = 0
    for k in range(n):
        t = k * dt
        p_w, v_w = traj.position(t), traj.velocity(t)
        meas = model.frame(p_w, v_w)
        if drop_p and rng.random() < drop_p:
            continue                         # frame lost on the wire
        stamp = t + lat
        if jit:
            stamp += rng.exponential(jit)
        if stall_p and rng.random() < stall_p:
            stamp += rng.uniform(0.1, 0.3)   # OS/USB buffering stall
        stamp = max(stamp, last_stamp + 0.001)  # receipt order is kept
        last_stamp = stamp
        if clock is not None:
            # Frame number k survives dropped frames, as on the wire.
            stamp = clock.update(k, stamp).acquisition_s
        # Count true-target detections removed by preprocessing (oracle use
        # of truth is only for this diagnostic, never fed to the tracker).
        z = preprocess(meas, pre)
        p_eval = R @ traj.position(stamp) if timing else R @ p_w
        if meas:
            near = [m for m in meas if np.linalg.norm(
                spherical_to_cartesian(m.range_m, m.azimuth_rad,
                                       m.elevation_rad) - (R @ p_w)) < 1.0]
            target_total += bool(near)
            target_kept += bool(near) and any(
                np.linalg.norm(spherical_to_cartesian(*d[:3]) - (R @ p_w)) < 1.0
                for d in z)
        tracks = mgr.process_scan(stamp, z)
        conf = [(tr.track_id, tr.ekf.x[:3].copy(), tr.ekf.P[:3, :3].copy())
                for tr in tracks if tr.state is TrackState.CONFIRMED]
        rows.append((t, p_eval, conf, z))

    return score(rows, duration, rate, target_kept, target_total)


def score(rows, duration, rate, kept, total, assoc_m=2.0, warm_s=1.0):
    """Shared scorer (data_logger.scoring) plus the no-filter baseline."""
    frames = [(t, [p], [(tid, x, P) for tid, x, P in conf])
              for t, p, conf, _ in rows]
    s = score_frames(frames, assoc_m=assoc_m, warm_s=warm_s,
                     duration_s=duration)
    base_err, base_cov, frames_n = [], 0, 0
    base_pos = None
    for t, p, conf, z in rows:
        if t < warm_s:
            continue
        frames_n += 1
        # Baseline: no filter; take the detection closest to the previous
        # baseline output (first frame: largest |doppler|), hold if none.
        if z:
            pts = [spherical_to_cartesian(*d[:3]) for d in z]
            if base_pos is None:
                base_pos = pts[int(np.argmax([abs(d[3]) for d in z]))]
            else:
                base_pos = min(pts, key=lambda q: np.linalg.norm(q - base_pos))
        if base_pos is not None:
            d = np.linalg.norm(base_pos - p)
            if d < assoc_m:
                base_cov += 1
                base_err.append(d)
    return dict(
        coverage=s['coverage'],
        rmse=s['rmse_m'],
        nees=s['nees'],
        id_switches_per_min=s['id_switches_per_min'],
        dup_frac=s['dup_frame_frac'],
        false_tracks_per_min=s['false_tracks_per_min'],
        false_track_frac=s['false_track_frame_frac'],
        gospa=s['gospa'],
        target_kept=kept / max(total, 1),
        base_coverage=base_cov / max(frames_n, 1),
        base_rmse=float(np.sqrt(np.mean(np.square(base_err))))
        if base_err else np.nan,
    )


def fig8(**kw):
    return lambda: FigureEight(**kw)


def circle(**kw):
    return lambda: Circle(**kw)


HW_TRK = dict(measurement_noise_diag=HW_SIGMAS)
REAL = dict(sigmas=HW_SIGMAS, pd=0.85, burst_len=5, clutter_mean=2.0,
            clutter_v_sigma=0.5, pts_mean=2.0, micro_p=0.3, micro_v=0.966,
            hw_limits=True, tilt_deg=15.0)
REAL_PRE = dict(cluster=True, min_abs_v=0.1)
CLOSE = fig8(center=(6.0, 0.0, 1.8), amplitude=2.0)   # inside hw envelope

SCENARIOS = [
    ('A0 repo simulator, as configured', dict(traj=fig8(), repo_model=True)),
    ('A1 harness replica of A0', dict(traj=fig8())),
    ('B1 true noise = hw guess, tracker = sim sigmas',
     dict(traj=fig8(), model=dict(sigmas=HW_SIGMAS))),
    ('B2 true noise = hw guess, tracker = hw sigmas',
     dict(traj=fig8(), model=dict(sigmas=HW_SIGMAS), trk=HW_TRK)),
    ('C2 angle noise x2 (tracker unchanged)',
     dict(traj=fig8(), model=dict(sigmas=(0.1, 0.04, 0.04, 0.1)))),
    ('C3 angle noise x3', dict(traj=fig8(),
                               model=dict(sigmas=(0.1, 0.06, 0.06, 0.1)))),
    ('C5 angle noise x5', dict(traj=fig8(),
                               model=dict(sigmas=(0.1, 0.1, 0.1, 0.1)))),
    ('D 5% outliers at 10 sigma', dict(traj=fig8(), model=dict(outlier_p=0.05))),
    ('E2 moving clutter 2/frame (v sigma 0.5)',
     dict(traj=fig8(), model=dict(clutter_mean=2, clutter_v_sigma=0.5))),
    ('E5 moving clutter 5/frame',
     dict(traj=fig8(), model=dict(clutter_mean=5, clutter_v_sigma=0.5))),
    ('E10 moving clutter 10/frame',
     dict(traj=fig8(), model=dict(clutter_mean=10, clutter_v_sigma=0.5))),
    ('F ground multipath ghost p=0.5', dict(traj=fig8(), model=dict(ghost_p=0.5))),
    ('G1 Pd 0.7', dict(traj=fig8(), model=dict(pd=0.7))),
    ('G2 Pd 0.5', dict(traj=fig8(), model=dict(pd=0.5))),
    ('G3 Pd 0.9 in 1 s bursts', dict(traj=fig8(), model=dict(burst_len=10))),
    ('G4 Swerling-1, R^4 SNR, 18 dB @5 m',
     dict(traj=fig8(), model=dict(pd_mode='swerling1', snr_law=40.0,
                                  base_snr_db=18.0))),
    ('H1 multi-point + micro-Doppler, clustering off (sim cfg)',
     dict(traj=fig8(), model=dict(pts_mean=2.0, micro_p=0.3))),
    ('H2 multi-point + micro-Doppler, clustering on',
     dict(traj=fig8(), model=dict(pts_mean=2.0, micro_p=0.3),
          pre=dict(cluster=True))),
    ('I1 hw cfg limits, no tilt (sim trajectory)',
     dict(traj=fig8(), model=dict(hw_limits=True))),
    ('I2 hw cfg limits, 15 deg tilt',
     dict(traj=fig8(), model=dict(hw_limits=True, tilt_deg=15.0))),
    ('I3 hw cfg limits, trajectory moved inside envelope',
     dict(traj=CLOSE, model=dict(hw_limits=True))),
    ('J1 fast circle 4.7 m/s, no aliasing',
     dict(traj=circle(radius=3.0, period=4.0))),
    ('J2 fast circle 4.7 m/s, hw aliasing+FOV, 15 deg tilt',
     dict(traj=circle(radius=3.0, period=4.0),
          model=dict(hw_limits=True, tilt_deg=15.0))),
    ('J3 J2 without aliasing (FOV + tilt only)',
     dict(traj=circle(radius=3.0, period=4.0),
          model=dict(hw_limits=True, tilt_deg=15.0, alias=False))),
    ('K1 host-stamp latency 30 ms + jitter 10 ms + 5% stalls',
     dict(traj=fig8(), timing=dict(latency=0.03, jitter_mean=0.01,
                                   stall_p=0.05))),
    ('K2 K1 on fast circle', dict(traj=circle(radius=3.0, period=4.0),
                                  timing=dict(latency=0.03, jitter_mean=0.01,
                                              stall_p=0.05))),
    ('K3 5% frames lost on the wire', dict(traj=fig8(),
                                           timing=dict(drop_p=0.05))),
    ('L hover 5 s mid-run, static filter on',
     dict(traj=lambda: Hover(FigureEight(), 10.0, 15.0))),
    ('M1 plausible bench day, tracker = sim tuning',
     dict(traj=CLOSE, model=REAL, pre=REAL_PRE,
          timing=dict(latency=0.03, jitter_mean=0.01, stall_p=0.05))),
    ('M2 plausible bench day, tracker = hw yaml',
     dict(traj=CLOSE, model=REAL, pre=REAL_PRE, trk=HW_TRK,
          timing=dict(latency=0.03, jitter_mean=0.01, stall_p=0.05))),
]

TRK_EXTRA = {}            # --trk JSON: overrides for every scenario's tracker
HW_VMAX_TO_TRACKER = False  # --hw-vmax: tell the tracker the aliasing limit
# --frame-clock: stamp frames the way the driver now does (frame_timing.py),
# from the frame number and receipt time, with the clock's latency setting
# off from the true latency by --latency-error seconds.
FRAME_CLOCK = False
LATENCY_ERROR = 0.0

KEYS = ['coverage', 'rmse', 'nees', 'id_switches_per_min', 'dup_frac',
        'false_tracks_per_min', 'false_track_frac', 'gospa', 'target_kept',
        'base_coverage', 'base_rmse']


def scenario(name):
    """Look up a scenario by its name or its label prefix (e.g. 'A0')."""
    hits = [(n, sc) for n, sc in SCENARIOS
            if n == name or n.split(' ')[0] == name]
    if len(hits) != 1:
        raise KeyError(name)
    return hits[0]


def evaluate(name, seeds, duration):
    """Mean of each metric over seeds 0..seeds-1 for one scenario."""
    _, scen = scenario(name)
    runs = [run_once(s, scen, duration) for s in range(seeds)]
    return {k: float(np.nanmean([r[k] for r in runs])) for k in KEYS}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--only', default='')
    ap.add_argument('--json', default='')
    ap.add_argument('--trk', default='',
                    help='JSON dict of TrackManager overrides for all runs')
    ap.add_argument('--hw-vmax', action='store_true',
                    help='pass doppler_vmax to the tracker in aliased hw runs')
    ap.add_argument('--frame-clock', action='store_true',
                    help='stamp timing scenarios with the driver frame clock')
    ap.add_argument('--latency-error', type=float, default=0.0,
                    help='frame clock latency setting minus true latency, s')
    args = ap.parse_args()
    global HW_VMAX_TO_TRACKER, FRAME_CLOCK, LATENCY_ERROR
    FRAME_CLOCK = args.frame_clock
    LATENCY_ERROR = args.latency_error
    if args.trk:
        TRK_EXTRA.update(json.loads(args.trk))
    HW_VMAX_TO_TRACKER = args.hw_vmax
    results = {}
    hdr = ('scenario', 'cover', 'rmse', 'NEES', 'IDsw/min', 'dupFrac',
           'falseTrk/min', 'GOSPA',
           'tgtKept', 'base_cov', 'base_rmse')
    print('{:<58}'.format(hdr[0]) + ''.join(f'{h:>11}' for h in hdr[1:]))
    for name, scen in SCENARIOS:
        if args.only and not name.startswith(args.only):
            continue
        runs = [run_once(s, scen, args.duration) for s in range(args.seeds)]
        agg = {k: (float(np.nanmean([r[k] for r in runs])),
                   float(np.nanstd([r[k] for r in runs]))) for k in KEYS}
        results[name] = agg
        cells = [agg['coverage'][0], agg['rmse'][0], agg['nees'][0],
                 agg['id_switches_per_min'][0], agg['dup_frac'][0],
                 agg['false_tracks_per_min'][0], agg['gospa'][0],
                 agg['target_kept'][0], agg['base_coverage'][0],
                 agg['base_rmse'][0]]
        print(f'{name:<58}' + ''.join(f'{c:>11.3f}' for c in cells),
              flush=True)
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(results, f, indent=1)


if __name__ == '__main__':
    main()
