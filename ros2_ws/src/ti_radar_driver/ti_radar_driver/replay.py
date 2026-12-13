"""Offline replay of raw captures, and the raw_info command.

    ros2 run ti_radar_driver raw_info ~/echo_pigeon_raw/raw_20261213_101500.epraw
    ros2 run ti_radar_driver raw_info capture.epraw --csv frames.csv

raw_info prints how many frames a capture holds, how many were lost on the
wire, the frame period the host saw, and how late frames reached the host
compared with their rebuilt acquisition times (the jitter that receipt
stamps used to put into the tracker).

Pure module: must not import rclpy or serial, so tests run anywhere.
"""

import argparse
import csv
import math
import sys

from ti_radar_driver.frame_pipeline import FramePipeline, STAMP_ACQUISITION
from ti_radar_driver.frame_timing import FrameClock, frame_period_from_cfg
from ti_radar_driver.raw_capture import RawCaptureReader

DEFAULT_LATENCY_S = 0.015


def pipeline_from_meta(meta, frame_period_s=0.0, acquisition_latency_s=None,
                       stamp_source=None, **clock_overrides):
    """The FramePipeline the capturing driver used, unless overridden."""
    period = frame_period_s or meta.get('frame_period_s') or \
        frame_period_from_cfg(meta.get('cfg_text', ''))
    if not period:
        raise ValueError('capture has no frame period; pass frame_period_s')
    latency = acquisition_latency_s
    if latency is None:
        latency = meta.get('acquisition_latency_s', DEFAULT_LATENCY_S)
    kwargs = dict(
        latency_s=latency,
        data_baud=meta.get('data_baud', 921600),
        drift_ppm=meta.get('clock_drift_ppm', 500.0),
        cpu_clock_hz=meta.get('cpu_clock_hz', 200e6),
        max_gap_frames=meta.get('max_gap_frames', 600))
    kwargs.update(clock_overrides)
    source = stamp_source or meta.get('stamp_source', STAMP_ACQUISITION)
    return FramePipeline(FrameClock(period, **kwargs), source)


def replay_frames(reader, pipeline):
    """Yield (receipt_ns, TimedFrame) for every frame in the capture."""
    for receipt_ns, chunk in reader:
        for timed in pipeline.feed(chunk, receipt_ns * 1e-9):
            yield receipt_ns, timed


def _percentile(values, q):
    if not values:
        return math.nan
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(round(q * (len(ordered) - 1)))))
    return ordered[index]


def capture_summary(reader, pipeline):
    """Frame counts and timing statistics for one capture."""
    frames = []
    first_ns = last_ns = None
    for receipt_ns, timed in replay_frames(reader, pipeline):
        first_ns = receipt_ns if first_ns is None else first_ns
        last_ns = receipt_ns
        frames.append(timed)
    clock = pipeline.clock
    delays = [t.timing.receipt_delay_s for t in frames]
    receipt_steps = [b.timing.receipt_s - a.timing.receipt_s
                     for a, b in zip(frames, frames[1:])
                     if b.timing.frames_missed == 0
                     and not b.timing.clock_reset]
    sensor_steps = [t.timing.sensor_dt_s for t in frames
                    if not math.isnan(t.timing.sensor_dt_s)
                    and t.timing.frames_missed == 0]
    min_delay = min(delays) if delays else math.nan
    return {
        'file': str(reader.path),
        'duration_s': ((last_ns - first_ns) * 1e-9
                       if first_ns is not None else 0.0),
        'truncated': reader.truncated,
        'frames': len(frames),
        'frames_missed': clock.frames_missed_total,
        'gap_events': sum(1 for t in frames if t.timing.frames_missed > 0),
        'clock_reanchors': clock.resets,
        'cycle_mismatches': sum(1 for t in frames if t.timing.cycle_mismatch),
        'frames_with_points': sum(1 for t in frames if t.detections),
        'mean_points': (sum(len(t.detections) for t in frames)
                        / max(len(frames), 1)),
        'cfg_period_ms': clock.period_s * 1000,
        'receipt_period_ms_median': _percentile(receipt_steps, 0.5) * 1000,
        'sensor_period_ms_median': _percentile(sensor_steps, 0.5) * 1000,
        # Receipt delay above its own minimum: the jitter receipt stamps
        # carried, independent of the assumed latency.
        'receipt_jitter_ms_p50': (_percentile(delays, 0.5) - min_delay) * 1e3,
        'receipt_jitter_ms_p95': (_percentile(delays, 0.95) - min_delay) * 1e3,
        'receipt_jitter_ms_max': ((max(delays) - min_delay) * 1e3
                                  if delays else math.nan),
    }, frames


def write_frames_csv(path, frames):
    with open(path, 'w', newline='') as f:
        out = csv.writer(f)
        out.writerow(['frame_number', 'acquisition_s', 'receipt_s',
                      'receipt_delay_ms', 'frames_missed', 'clock_reset',
                      'cycle_mismatch', 'sensor_dt_ms', 'num_points',
                      'packet_bytes'])
        for t in frames:
            out.writerow([
                t.timing.frame_number, f'{t.timing.acquisition_s:.6f}',
                f'{t.timing.receipt_s:.6f}',
                f'{t.timing.receipt_delay_s * 1e3:.3f}',
                t.timing.frames_missed, int(t.timing.clock_reset),
                int(t.timing.cycle_mismatch),
                f'{t.timing.sensor_dt_s * 1e3:.3f}', len(t.detections),
                t.frame.packet_bytes])


def main(argv=None):
    """raw_info <capture.epraw> [--csv frames.csv] [--latency S]."""
    ap = argparse.ArgumentParser(description='Summarise a raw capture.')
    ap.add_argument('capture')
    ap.add_argument('--csv', help='write per-frame timing to this file')
    ap.add_argument('--latency', type=float, default=None,
                    help='acquisition latency in seconds (default: '
                         'the value stored in the capture)')
    ap.add_argument('--period', type=float, default=0.0,
                    help='frame period in seconds (default: from the cfg)')
    args = ap.parse_args(argv)
    reader = RawCaptureReader(args.capture)
    pipeline = pipeline_from_meta(reader.meta, frame_period_s=args.period,
                                  acquisition_latency_s=args.latency)
    summary, frames = capture_summary(reader, pipeline)
    width = max(len(k) for k in summary)
    for key, value in summary.items():
        if isinstance(value, float):
            value = f'{value:.3f}'
        print(f'{key:<{width}}  {value}')
    if args.csv:
        write_frames_csv(args.csv, frames)
        print(f'per-frame timing written to {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
