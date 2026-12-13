from pathlib import Path

import numpy as np
import pytest

from ti_radar_driver.frame_timing import (
    CYCLE_COUNTER_MODULUS, FrameClock, frame_period_from_cfg)
from ti_radar_driver.tlv_parser import build_frame, DetectedPoint, TlvParser

CFG = Path(__file__).resolve().parents[1] / 'config' / 'awr6843isk_default.cfg'
T = 0.1
LATENCY = 0.03


def jittered_receipts(n, seed=0, jitter_mean=0.01, stall_p=0.05,
                      ppm=0.0, t0=1000.0):
    """Receipt times as the K scenarios model them: latency + jitter."""
    rng = np.random.default_rng(seed)
    out = []
    last = -1e9
    for k in range(n):
        t = t0 + k * T * (1 + ppm * 1e-6)
        h = t + LATENCY + rng.exponential(jitter_mean)
        if rng.random() < stall_p:
            h += rng.uniform(0.1, 0.3)
        h = max(h, last + 0.001)
        last = h
        out.append((k, t, h))
    return out


def test_period_from_repo_cfg():
    assert frame_period_from_cfg(CFG.read_text()) == pytest.approx(0.1)


def test_period_missing_or_zero():
    assert frame_period_from_cfg('sensorStop\nchannelCfg 15 7 0\n') is None
    assert frame_period_from_cfg('frameCfg 0 2 16 0 0 1 0') is None


def test_jitter_and_stalls_removed():
    clock = FrameClock(T, latency_s=LATENCY)
    errors = []
    raw = []
    for k, t, h in jittered_receipts(600):
        timing = clock.update(k, h)
        if k >= 50:
            errors.append(timing.acquisition_s - t)
            raw.append(h - LATENCY - t)
    errors = np.array(errors)
    # Receipt stamps carry ~10 ms mean jitter and 100-300 ms stalls.
    assert np.std(raw) > 0.02
    assert np.max(np.abs(errors)) < 0.002
    assert np.std(errors) < 0.0005


def test_stamps_increase_and_never_pass_receipt():
    clock = FrameClock(T, latency_s=LATENCY)
    last = -1e9
    for k, _t, h in jittered_receipts(300, seed=3):
        timing = clock.update(k, h)
        assert timing.acquisition_s > last
        assert timing.acquisition_s <= h - LATENCY + 1e-9
        last = timing.acquisition_s


def test_backlog_burst_spaced_by_period():
    """Frames that arrive together (buffered) get one period apart."""
    clock = FrameClock(T)
    for k in range(20):
        clock.update(k, 10.0 + k * T)
    stamps = [clock.update(k, 12.5).acquisition_s for k in range(20, 25)]
    assert np.allclose(np.diff(stamps), T, atol=1e-9)
    # Within the allowed upward creep (500 ppm of the 0.6 s wait).
    assert stamps[0] == pytest.approx(10.0 + 20 * T, abs=1e-3)


@pytest.mark.parametrize('ppm', [-100.0, 100.0])
def test_follows_clock_drift(ppm):
    """Radar crystal and host clock disagree by 100 ppm for 10 minutes."""
    clock = FrameClock(T, latency_s=LATENCY)
    worst = 0.0
    for k, t, h in jittered_receipts(6000, seed=5, ppm=ppm):
        timing = clock.update(k, h)
        if k > 50:
            worst = max(worst, abs(timing.acquisition_s - t))
    assert worst < 0.003


def test_frame_gaps_counted():
    clock = FrameClock(T)
    numbers = [0, 1, 2, 5, 6, 7, 9, 10]
    timings = [clock.update(n, 50.0 + n * T + 0.02) for n in numbers]
    assert [t.frames_missed for t in timings] == [0, 0, 0, 2, 0, 0, 1, 0]
    assert timings[-1].frames_missed_total == 3
    assert clock.frames_missed_total == 3
    # The frame after a gap is still stamped on the frame grid.
    assert timings[3].acquisition_s == pytest.approx(50.0 + 0.5 + 0.02)


def test_restart_reanchors():
    clock = FrameClock(T)
    for n in range(10):
        first = clock.update(n, 5.0 + n * T)
    assert not first.clock_reset
    after = clock.update(0, 20.0)
    assert after.clock_reset and clock.resets == 1
    assert after.frames_missed == 0
    assert after.acquisition_s == pytest.approx(20.0)
    jump = clock.update(5000, 21.0)
    assert jump.clock_reset and clock.resets == 2


def test_first_frame_anchors_without_counting_a_reset():
    clock = FrameClock(T)
    timing = clock.update(77, 3.0)
    assert timing.clock_reset and clock.resets == 0


def test_transmission_time_removed():
    """A long packet and a short one acquired on the grid stamp evenly."""
    baud = 921600
    clock = FrameClock(T, data_baud=baud)
    stamps = []
    for k in range(40):
        size = 2000 if k % 2 else 100
        tx = size * 10 / baud
        stamps.append(clock.update(k, 1.0 + k * T + 0.005 + tx,
                                   packet_bytes=size).acquisition_s)
    assert np.allclose(np.diff(stamps[2:]), T, atol=1e-9)


def test_cycle_counter_cross_check():
    hz = 200e6
    per_frame = int(T * hz)
    clock = FrameClock(T, cpu_clock_hz=hz)
    cycles = CYCLE_COUNTER_MODULUS - 3 * per_frame  # wraps during the run
    results = []
    for k in range(10):
        results.append(clock.update(k, 1.0 + k * T,
                                    cycles % CYCLE_COUNTER_MODULUS))
        cycles += per_frame
    assert not any(t.cycle_mismatch for t in results)
    assert results[5].sensor_dt_s == pytest.approx(T, rel=1e-6)
    # The counter says two frames passed but the frame number moved one.
    odd = clock.update(10, 2.0, (cycles + per_frame) % CYCLE_COUNTER_MODULUS)
    assert odd.cycle_mismatch


def test_zero_cycle_counter_is_ignored():
    clock = FrameClock(T)
    timings = [clock.update(k, k * T, 0) for k in range(5)]
    assert not any(t.cycle_mismatch for t in timings)
    assert all(np.isnan(t.sensor_dt_s) for t in timings)


def test_bad_period_rejected():
    with pytest.raises(ValueError):
        FrameClock(0.0)


def test_parser_carries_header_timing_fields():
    point = DetectedPoint(0.1, 2.0, 0.2, -0.5, 12.0)
    wire = build_frame(42, [point], time_cpu_cycles=123456789)
    (frame,) = TlvParser().feed(wire)
    assert frame.frame_number == 42
    assert frame.time_cpu_cycles == 123456789
    assert frame.packet_bytes == len(wire)
