"""Compare a driver run's frame stamps with fake_board.py's true times.

    python3 check_frame_timing.py <run_dir> <fake_board_truth.csv>
    python3 check_frame_timing.py <run_dir> <truth.csv> --replay <run_dir2>

Reads the logger's frame_timing.csv, matches frames by frame number, and
prints the error of the published stamps and of the host receipt times
against true acquisition, plus frames lost. With --replay, also checks that
a replayed run (stamp_mode recorded) logged the same detections and frame
stamps as the live run.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def seconds(row, prefix):
    return int(row[prefix + '_sec']) + int(row[prefix + '_nanosec']) * 1e-9


def stats(values):
    v = np.asarray(values) * 1000.0
    return {'mean_ms': round(float(v.mean()), 3),
            'std_ms': round(float(v.std()), 3),
            'p95_abs_ms': round(float(np.percentile(np.abs(v), 95)), 3),
            'max_abs_ms': round(float(np.abs(v).max()), 3)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run_dir')
    ap.add_argument('truth')
    ap.add_argument('--replay', default='')
    ap.add_argument('--warm-frames', type=int, default=20)
    args = ap.parse_args()

    run = Path(args.run_dir)
    timing = read(run / 'frame_timing.csv')
    truth = {int(r['frame_number']): r for r in read(args.truth)}
    stamp_err, receipt_err = [], []
    for row in timing[args.warm_frames:]:
        t = truth.get(int(row['frame_number']))
        if t is None:
            continue
        acq = float(t['acquisition_s'])
        stamp_err.append(seconds(row, 'stamp') - acq)
        receipt_err.append(seconds(row, 'receipt') - acq)
    report = {
        'frames_in_truth': len(truth),
        'frames_dropped_by_board': sum(int(r['dropped'])
                                       for r in truth.values()),
        'frames_logged': len(timing),
        'frames_missed_logged': sum(int(r['frames_missed']) for r in timing),
        'stamp_minus_acquisition': stats(stamp_err),
        'receipt_minus_acquisition': stats(receipt_err),
    }
    if args.replay:
        rep = Path(args.replay)
        same = {}
        for name in ('detections.csv', 'frame_timing.csv', 'tracks.csv'):
            a = (run / name).read_text().splitlines()
            b = (rep / name).read_text().splitlines()
            # Compare by stamp: rows in both runs for the same frames.
            stamps_b = {tuple(r.split(',')[:2]) for r in b[1:]}
            stamps_a = {tuple(r.split(',')[:2]) for r in a[1:]}
            common = stamps_a & stamps_b
            rows_a = {r for r in a[1:] if tuple(r.split(',')[:2]) in common}
            rows_b = {r for r in b[1:] if tuple(r.split(',')[:2]) in common}
            same[name] = {'live_rows': len(a) - 1, 'replay_rows': len(b) - 1,
                          'rows_in_common_frames': len(rows_a),
                          'identical_rows': len(rows_a & rows_b)}
        report['replay_vs_live'] = same
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
