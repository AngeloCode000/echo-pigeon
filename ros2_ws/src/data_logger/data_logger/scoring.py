"""Offline scoring of a tracking run against ground truth.

One scorer for every source of runs: the logger's CSV run directories
(sim launches) and the offline harness (analysis/scripts/sim_realism.py).

A run is a list of frames ``(t, truths, tracks)``:

* ``t``: frame time in seconds.
* ``truths``: list of true target positions (3-vectors), in a fixed target
  order; empty when the frame has no ground truth.
* ``tracks``: list of ``(track_id, position, cov)`` for the tracks
  published in that frame; ``cov`` is the 3x3 position covariance or None.

Metrics (per run):

* coverage: share of (frame, target) pairs with a track within assoc_m.
* rmse_m: position RMSE of the nearest track over covered pairs.
* nees: mean position NEES of that track (3 DOF, so a consistent filter
  averages about 3; well above 3 means the filter is overconfident).
* id_switches_per_min: changes of the matched track ID per target.
* dup_frame_frac: frames where a target has more than one track within
  assoc_m.
* false_tracks_per_min / false_track_frame_frac: tracks further than
  assoc_m from every target (distinct IDs per minute / share of frames).
* gospa: mean GOSPA distance (alpha 2, cut-off c, order p), with its
  localisation, missed and false parts.

Pure module: no rclpy, so it runs in tests and outside ROS.
"""

import csv
import json
import math
from pathlib import Path

import numpy as np

SUMMARY_NAME = 'summary.json'


def _assignment(cost):
    """Minimum-cost assignment for a rectangular cost matrix.

    Returns (row, col) pairs, one per row when rows <= cols. Hungarian
    algorithm, O(n^3); sizes here are a few targets by a few tracks.
    """
    cost = np.asarray(cost, dtype=float)
    transposed = cost.shape[0] > cost.shape[1]
    if transposed:
        cost = cost.T
    n, m = cost.shape
    u = np.zeros(n + 1)
    v = np.zeros(m + 1)
    p = np.zeros(m + 1, dtype=int)
    way = np.zeros(m + 1, dtype=int)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(m + 1, np.inf)
        used = np.zeros(m + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = np.inf
            j1 = 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = cost[i0 - 1, j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = [(p[j] - 1, j - 1) for j in range(1, m + 1) if p[j] != 0]
    if transposed:
        pairs = [(c, r) for r, c in pairs]
    return sorted(pairs)


def gospa(truths, estimates, c=2.0, p=2):
    """GOSPA distance (alpha = 2) between two sets of 3-D positions.

    Returns (distance, localisation, missed, false), where the last three
    are the p-th power parts that add up to distance ** p.
    """
    truths = [np.asarray(x, dtype=float) for x in truths]
    estimates = [np.asarray(y, dtype=float) for y in estimates]
    half = c ** p / 2.0
    loc = 0.0
    n_assigned = 0
    if truths and estimates:
        d = np.array([[min(np.linalg.norm(x - y), c) ** p for y in estimates]
                      for x in truths])
        for i, j in _assignment(d):
            if d[i, j] < c ** p:
                loc += d[i, j]
                n_assigned += 1
    missed = half * (len(truths) - n_assigned)
    false = half * (len(estimates) - n_assigned)
    return (loc + missed + false) ** (1.0 / p), loc, missed, false


def score_frames(frames, assoc_m=2.0, warm_s=1.0, gospa_c=2.0, gospa_p=2,
                 duration_s=None):
    """Score a run; see the module docstring for the frame format.

    Rates per minute use duration_s when given (the harness passes its
    run length), else the span of the scored frames.
    """
    frames = sorted(frames, key=lambda f: f[0])
    if frames:
        t0 = frames[0][0]
        frames = [f for f in frames if f[0] - t0 >= warm_s]
    n_frames = len(frames)
    span = frames[-1][0] - frames[0][0] if n_frames > 1 else 0.0
    if duration_s is not None:
        span = float(duration_s)
    minutes = span / 60.0 if span > 0 else float('nan')

    pairs = covered = dup = false_frames = switches = 0
    errs, nees = [], []
    g_total, g_loc, g_missed, g_false = [], [], [], []
    last_id = {}
    track_ids, false_ids = set(), set()
    has_truth = any(f[1] for f in frames)

    for _, truths, tracks in frames:
        positions = [np.asarray(x, dtype=float) for _, x, _ in tracks]
        track_ids.update(tid for tid, _, _ in tracks)
        if not has_truth:
            continue
        near_any = [False] * len(tracks)
        for k, truth in enumerate(truths):
            truth = np.asarray(truth, dtype=float)
            pairs += 1
            dists = [np.linalg.norm(x - truth) for x in positions]
            close = [i for i, d in enumerate(dists) if d < assoc_m]
            for i in close:
                near_any[i] = True
            if len(close) > 1:
                dup += 1
            if not close:
                continue
            i = min(close, key=lambda i: dists[i])
            tid, x, cov = tracks[i]
            covered += 1
            errs.append(dists[i])
            if cov is not None:
                e = np.asarray(x, dtype=float) - truth
                nees.append(float(e @ np.linalg.solve(
                    np.asarray(cov, dtype=float), e)))
            if k in last_id and last_id[k] != tid:
                switches += 1
            last_id[k] = tid
        stray = [tracks[i][0] for i, near in enumerate(near_any) if not near]
        if stray:
            false_frames += 1
            false_ids.update(stray)
        g = gospa(truths, positions, gospa_c, gospa_p)
        g_total.append(g[0])
        g_loc.append(g[1])
        g_missed.append(g[2])
        g_false.append(g[3])

    def mean(values):
        return float(np.mean(values)) if len(values) else float('nan')

    summary = {
        'frames': n_frames,
        'span_s': span,
        'has_ground_truth': has_truth,
        'distinct_track_ids': len(track_ids),
        'mean_tracks_per_frame':
            sum(len(f[2]) for f in frames) / max(n_frames, 1),
        'assoc_m': assoc_m,
        'warm_s': warm_s,
    }
    if has_truth:
        summary.update({
            'coverage': covered / max(pairs, 1),
            'rmse_m': math.sqrt(mean(np.square(errs))) if errs
            else float('nan'),
            'nees': mean(nees),
            'id_switches_per_min': switches / minutes,
            'dup_frame_frac': dup / max(pairs, 1),
            'false_tracks_per_min': len(false_ids) / minutes,
            'false_track_frame_frac': false_frames / max(n_frames, 1),
            'gospa_c': gospa_c,
            'gospa_p': gospa_p,
            'gospa': mean(g_total),
            'gospa_localisation': mean(g_loc),
            'gospa_missed': mean(g_missed),
            'gospa_false': mean(g_false),
        })
    return summary


def _stamp_ns(row):
    return int(row['stamp_sec']) * 1_000_000_000 + int(row['stamp_nanosec'])


def _read_csv(path):
    if not path.exists():
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def load_run_dir(run_dir):
    """Frames from a logger run directory (ground_truth.csv + tracks.csv).

    Truth and tracks are matched by identical header stamps, which the
    simulator, preprocessor and tracker carry through unchanged. Without
    ground_truth.csv (hardware runs) frames come from the track stamps.
    """
    run_dir = Path(run_dir)
    truth = {}
    for row in _read_csv(run_dir / 'ground_truth.csv'):
        truth.setdefault(_stamp_ns(row), []).append(
            (float(row['x']), float(row['y']), float(row['z'])))
    tracks = {}
    for row in _read_csv(run_dir / 'tracks.csv'):
        pos = np.array([float(row['position_x']), float(row['position_y']),
                        float(row['position_z'])])
        cov = None
        if row.get('cov_pxy') not in (None, ''):
            cov = np.array([
                [row['cov_px'], row['cov_pxy'], row['cov_pxz']],
                [row['cov_pxy'], row['cov_py'], row['cov_pyz']],
                [row['cov_pxz'], row['cov_pyz'], row['cov_pz']]],
                dtype=float)
        tracks.setdefault(_stamp_ns(row), []).append(
            (int(row['track_id']), pos, cov))
    stamps = sorted(truth) if truth else sorted(tracks)
    return [(ns * 1e-9, truth.get(ns, []), tracks.get(ns, []))
            for ns in stamps]


def _clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, float):
        return round(value, 4)
    return value


def frame_timing_summary(run_dir):
    """Frame counts from frame_timing.csv, or {} when the run has none.

    receipt_delay is receipt time minus the frame's stamp; its spread above
    the minimum is the jitter that receipt stamps would have carried.
    """
    rows = _read_csv(Path(run_dir) / 'frame_timing.csv')
    if not rows:
        return {}
    delays = sorted(
        (int(r['receipt_sec']) - int(r['stamp_sec']))
        + (int(r['receipt_nanosec']) - int(r['stamp_nanosec'])) * 1e-9
        for r in rows)
    low = delays[0]

    def pct(q):
        return (delays[min(len(delays) - 1, int(round(q * (len(delays) - 1))))]
                - low) * 1000.0

    return {
        'radar_frames': len(rows),
        'radar_frames_missed': sum(int(r['frames_missed']) for r in rows),
        'radar_gap_events': sum(1 for r in rows if int(r['frames_missed'])),
        'radar_clock_reanchors': max(
            0, sum(1 for r in rows if int(r['clock_reset'])) - 1),
        'radar_cycle_mismatches': sum(int(r['cycle_mismatch']) for r in rows),
        'receipt_jitter_ms_p50': pct(0.5),
        'receipt_jitter_ms_p95': pct(0.95),
    }


def score_run_dir(run_dir, out_name=SUMMARY_NAME, **kwargs):
    """Score a logger run directory and write its summary file next to it."""
    run_dir = Path(run_dir)
    summary = score_frames(load_run_dir(run_dir), **kwargs)
    summary.update(frame_timing_summary(run_dir))
    summary = {k: _clean(v) for k, v in summary.items()}
    with open(run_dir / out_name, 'w') as f:
        json.dump(summary, f, indent=1)
    return summary


def main(argv=None):
    """Command line: score_run <run_dir> [--assoc-m M] [--warm-s S]."""
    import argparse
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument('run_dir')
    ap.add_argument('--assoc-m', type=float, default=2.0)
    ap.add_argument('--warm-s', type=float, default=1.0)
    ap.add_argument('--gospa-c', type=float, default=2.0)
    args = ap.parse_args(argv)
    summary = score_run_dir(args.run_dir, assoc_m=args.assoc_m,
                            warm_s=args.warm_s, gospa_c=args.gospa_c)
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
