import itertools
import json
from types import SimpleNamespace

import numpy as np
import pytest

from data_logger.csv_writer import CsvRunWriter
from data_logger.scoring import (
    _assignment,
    gospa,
    load_run_dir,
    score_frames,
    score_run_dir,
)


def run(track_lists, truth=(5.0, 0.0, 1.0), dt=0.1, cov=None):
    """Frames with one fixed target and the given (track_id, offset) lists."""
    truth = np.array(truth)
    frames = []
    for k, tracks in enumerate(track_lists):
        frames.append((k * dt, [truth],
                       [(tid, truth + np.array(off), cov)
                        for tid, off in tracks]))
    return frames


def test_assignment_matches_brute_force():
    rng = np.random.default_rng(0)
    for shape in [(1, 1), (2, 3), (3, 2), (3, 3), (4, 2)]:
        cost = rng.uniform(0, 10, size=shape)
        pairs = _assignment(cost)
        assert len(pairs) == min(shape)
        got = sum(cost[i, j] for i, j in pairs)
        n, m = shape
        if n <= m:
            best = min(sum(cost[i, p[i]] for i in range(n))
                       for p in itertools.permutations(range(m), n))
        else:
            best = min(sum(cost[p[j], j] for j in range(m))
                       for p in itertools.permutations(range(n), m))
        assert got == pytest.approx(best)


def test_gospa_parts():
    x = [np.zeros(3)]
    # One exact estimate: zero.
    assert gospa(x, [np.zeros(3)])[0] == pytest.approx(0.0)
    # Missed target and nothing else: (c^p / 2)^(1/p).
    d, loc, missed, false = gospa(x, [], c=2.0, p=2)
    assert (loc, missed, false) == (0.0, 2.0, 0.0)
    assert d == pytest.approx(np.sqrt(2.0))
    # A 0.5 m error plus a far-away false track.
    d, loc, missed, false = gospa(x, [np.array([0.5, 0, 0]),
                                      np.array([9.0, 0, 0])])
    assert loc == pytest.approx(0.25)
    assert false == pytest.approx(2.0)
    assert d == pytest.approx(np.sqrt(2.25))


def test_perfect_single_track():
    s = score_frames(run([[(1, (0.1, 0, 0))]] * 100), warm_s=0.0)
    assert s['coverage'] == 1.0
    assert s['rmse_m'] == pytest.approx(0.1)
    assert s['id_switches_per_min'] == 0.0
    assert s['dup_frame_frac'] == 0.0
    assert s['false_tracks_per_min'] == 0.0
    assert s['distinct_track_ids'] == 1


def test_switch_duplicate_and_false_track():
    frames = ([[(1, (0, 0, 0))]] * 50
              + [[(2, (0, 0, 0)), (3, (0.5, 0, 0)), (4, (5, 0, 0))]] * 50)
    s = score_frames(run(frames), warm_s=0.0, duration_s=60.0)
    assert s['id_switches_per_min'] == pytest.approx(1.0)
    assert s['dup_frame_frac'] == pytest.approx(0.5)
    assert s['false_tracks_per_min'] == pytest.approx(1.0)
    assert s['false_track_frame_frac'] == pytest.approx(0.5)


def test_nees_of_consistent_errors_is_about_three():
    rng = np.random.default_rng(1)
    cov = np.diag([0.04, 0.09, 0.01])
    errors = rng.multivariate_normal(np.zeros(3), cov, size=4000)
    s = score_frames(run([[(1, e)] for e in errors], cov=cov), warm_s=0.0)
    assert s['nees'] == pytest.approx(3.0, abs=0.15)


def test_warm_up_frames_are_skipped():
    frames = [[]] * 10 + [[(1, (0, 0, 0))]] * 90
    assert score_frames(run(frames), warm_s=1.0)['coverage'] == 1.0


def test_no_ground_truth_still_counts_tracks():
    frames = [(0.1 * k, [], [(7, np.zeros(3), None)]) for k in range(20)]
    s = score_frames(frames)
    assert not s['has_ground_truth']
    assert s['distinct_track_ids'] == 1
    assert 'coverage' not in s


def test_run_directory_round_trip(tmp_path):
    writer = CsvRunWriter(tmp_path, run_name='run')
    cov = np.zeros(36)
    cov[[0, 7, 14]] = 0.01
    for k in range(30):
        sec, nsec = divmod(k * 100_000_000, 1_000_000_000)
        writer.write_truth(sec, nsec, 5.0, 0.0, 1.0)
        writer.write_track(sec, nsec, SimpleNamespace(
            track_id=3, position_x=5.1, position_y=0.0, position_z=1.0,
            velocity_x=0.0, velocity_y=0.0, velocity_z=0.0,
            track_age=SimpleNamespace(sec=0, nanosec=0),
            detection_count=k, miss_count=0, confidence=1.0,
            covariance=list(cov)))
    writer.close()
    frames = load_run_dir(writer.run_dir)
    assert len(frames) == 30
    s = score_run_dir(writer.run_dir, warm_s=0.0)
    assert s['coverage'] == 1.0
    assert s['rmse_m'] == pytest.approx(0.1)
    assert s['nees'] == pytest.approx(1.0)
    with open(writer.run_dir / 'summary.json') as f:
        assert json.load(f)['frames'] == 30


def _frame_info(n, stamp_ns, receipt_ns, missed, total, reset=False):
    NS = SimpleNamespace
    return NS(
        header=NS(stamp=NS(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9)),
        frame_number=n,
        receipt_stamp=NS(sec=receipt_ns // 10**9,
                         nanosec=receipt_ns % 10**9),
        frames_missed=missed, frames_missed_total=total, clock_reset=reset,
        cycle_mismatch=False, num_detected_obj=2, packet_bytes=120)


def test_frame_timing_counted_in_summary(tmp_path):
    writer = CsvRunWriter(tmp_path, run_name='hw')
    numbers = [0, 1, 2, 5, 6, 8]
    total = 0
    for i, n in enumerate(numbers):
        missed = 0 if i == 0 else n - numbers[i - 1] - 1
        total += missed
        stamp = 10**9 + n * 10**8
        delay = 30_000_000 + (50_000_000 if n == 6 else 0)
        writer.write_frame_timing(
            _frame_info(n, stamp, stamp + delay, missed, total, i == 0))
    writer.close()
    summary = score_run_dir(tmp_path / 'hw')
    assert summary['radar_frames'] == 6
    assert summary['radar_frames_missed'] == 3
    assert summary['radar_gap_events'] == 2
    assert summary['radar_clock_reanchors'] == 0
    assert summary['receipt_jitter_ms_p50'] == 0.0
    assert (tmp_path / 'hw' / 'frame_timing.csv').exists()


def test_sim_run_has_no_frame_timing(tmp_path):
    writer = CsvRunWriter(tmp_path, run_name='sim')
    writer.close()
    assert not (tmp_path / 'sim' / 'frame_timing.csv').exists()
    assert 'radar_frames' not in score_run_dir(tmp_path / 'sim')
