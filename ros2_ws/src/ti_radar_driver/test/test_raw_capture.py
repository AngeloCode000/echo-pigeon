import csv
import struct
from pathlib import Path

import numpy as np
import pytest

from ti_radar_driver.frame_pipeline import FramePipeline
from ti_radar_driver.frame_timing import FrameClock
from ti_radar_driver.raw_capture import (
    MAGIC, new_capture_path, RawCaptureError, RawCaptureReader,
    RawCaptureWriter)
from ti_radar_driver.replay import (
    capture_summary, main as raw_info_main, pipeline_from_meta,
    replay_frames)
from ti_radar_driver.tlv_parser import build_frame, DetectedPoint, MAGIC_WORD

CFG = Path(__file__).resolve().parents[1] / 'config' / 'awr6843isk_default.cfg'
META = {
    'cfg_text': CFG.read_text(),
    'data_baud': 921600,
    'frame_id': 'radar_link',
    'acquisition_latency_s': 0.015,
    'clock_drift_ppm': 500.0,
    'cpu_clock_hz': 200e6,
    'max_gap_frames': 600,
    'stamp_source': 'acquisition',
}


def synthetic_session(n_frames=120, seed=1, drop=(17, 18, 60)):
    """Data-UART chunks with receipt times: the bytes a bench run sends.

    Frames carry random points and a cycle counter, some frames are lost,
    garbage and a corrupt packet sit in the stream, and frames are split
    across reads or arrive several to a read.
    """
    rng = np.random.default_rng(seed)
    stream = bytearray(b'\x00\xffjunk')
    frame_end = []  # byte offset where each frame ends, with its time
    for k in range(n_frames):
        if k in drop:
            continue
        points = [DetectedPoint(*rng.uniform(-3, 3, 2), rng.uniform(-1, 1),
                                rng.uniform(-2, 2), float(rng.integers(5, 40)),
                                float(rng.integers(0, 10)))
                  for _ in range(int(rng.integers(0, 6)))]
        wire = build_frame(k + 1000, points,
                           time_cpu_cycles=(k * 20_000_000) % (1 << 32))
        if k == 40:
            # A magic word with a corrupt length: the parser must resync.
            stream += MAGIC_WORD + struct.pack('<2I', 0x03060000, 999999)
        stream += wire
        t = 1_700_000_000 + k * 0.1 + 0.03 + rng.exponential(0.01)
        frame_end.append((len(stream), t))
    chunks = []
    pos = 0
    while pos < len(stream):
        size = int(rng.integers(1, 700))
        end = min(len(stream), pos + size)
        # Receipt time of the latest frame completed by this read.
        done = [t for off, t in frame_end if off <= end]
        t = max(done) if done else 1_700_000_000.0
        chunks.append((int(round(t * 1e9)), bytes(stream[pos:end])))
        pos = end
    # Receipt times only move forward.
    out, last = [], 0
    for ns, chunk in chunks:
        last = max(last, ns)
        out.append((last, chunk))
    return out


def live_pipeline():
    return pipeline_from_meta(META)


def as_tuples(timed_frames):
    return [(t.frame.frame_number, t.stamp_s, t.timing.receipt_s,
             t.timing.frames_missed, t.timing.clock_reset,
             t.timing.cycle_mismatch, tuple(t.detections))
            for t in timed_frames]


def record(path, chunks, meta=META):
    with RawCaptureWriter(path, meta) as writer:
        for ns, chunk in chunks:
            writer.write(ns, chunk)
    return path


def test_roundtrip_keeps_bytes_times_and_meta(tmp_path):
    chunks = synthetic_session()
    path = record(tmp_path / 'a.epraw', chunks)
    reader = RawCaptureReader(path)
    assert reader.meta['cfg_text'] == META['cfg_text']
    assert reader.meta['format_version'] == 1
    assert list(reader) == chunks
    assert not reader.truncated


def test_replay_matches_live_output_exactly(tmp_path):
    """Done-when for item 10: a synthetic capture replays identically."""
    chunks = synthetic_session()
    live = live_pipeline()
    live_out = []
    for ns, chunk in chunks:
        live_out.extend(live.feed(chunk, ns * 1e-9))
    path = record(tmp_path / 'b.epraw', chunks)
    reader = RawCaptureReader(path)
    replayed = [t for _ns, t in replay_frames(reader,
                                              pipeline_from_meta(reader.meta))]
    assert as_tuples(replayed) == as_tuples(live_out)
    assert len(live_out) == 120 - 3          # corrupt packet skipped, not lost
    assert sum(t.timing.frames_missed for t in live_out) == 3


def test_replay_can_override_timing(tmp_path):
    path = record(tmp_path / 'c.epraw', synthetic_session())
    reader = RawCaptureReader(path)
    a = [t for _n, t in replay_frames(reader, pipeline_from_meta(reader.meta))]
    b = [t for _n, t in replay_frames(
        reader, pipeline_from_meta(reader.meta, acquisition_latency_s=0.0))]
    diffs = [y.stamp_s - x.stamp_s for x, y in zip(a, b)]
    assert np.allclose(diffs, 0.015, atol=1e-6)
    r = [t for _n, t in replay_frames(
        reader, pipeline_from_meta(reader.meta, stamp_source='receipt'))]
    assert all(t.stamp_s == t.timing.receipt_s for t in r)


def test_truncated_file_reads_whole_records(tmp_path):
    chunks = synthetic_session(n_frames=30)
    path = record(tmp_path / 'd.epraw', chunks)
    data = path.read_bytes()
    path.write_bytes(data[:-5])
    reader = RawCaptureReader(path)
    got = list(reader)
    assert got == chunks[:-1]
    assert reader.truncated


def test_not_a_capture(tmp_path):
    bad = tmp_path / 'x.epraw'
    bad.write_bytes(b'hello world, not a capture')
    with pytest.raises(RawCaptureError):
        RawCaptureReader(bad)
    cut = tmp_path / 'y.epraw'
    cut.write_bytes(MAGIC + struct.pack('<I', 500) + b'{"a"')
    with pytest.raises(RawCaptureError):
        RawCaptureReader(cut)


def test_new_capture_path_is_unique(tmp_path):
    a = new_capture_path(tmp_path / 'raw')
    a.write_bytes(b'')
    b = new_capture_path(tmp_path / 'raw')
    assert a != b and a.suffix == b.suffix == '.epraw'


def test_empty_chunks_not_recorded(tmp_path):
    path = tmp_path / 'e.epraw'
    with RawCaptureWriter(path, META) as writer:
        writer.write(1, b'')
        writer.write(2, b'abc')
    assert list(RawCaptureReader(path)) == [(2, b'abc')]


def test_capture_summary_and_raw_info(tmp_path, capsys):
    path = record(tmp_path / 'f.epraw', synthetic_session())
    reader = RawCaptureReader(path)
    summary, frames = capture_summary(reader, pipeline_from_meta(reader.meta))
    assert summary['frames'] == 117
    assert summary['frames_missed'] == 3
    assert summary['gap_events'] == 2
    assert summary['clock_reanchors'] == 0
    assert summary['cycle_mismatches'] == 0
    assert summary['cfg_period_ms'] == pytest.approx(100.0)
    assert summary['sensor_period_ms_median'] == pytest.approx(100.0)
    assert summary['receipt_jitter_ms_p95'] > 5.0
    out_csv = tmp_path / 'frames.csv'
    assert raw_info_main([str(path), '--csv', str(out_csv)]) == 0
    printed = capsys.readouterr().out
    assert 'frames_missed' in printed
    with open(out_csv) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 117 and rows[0]['frame_number'] == '1000'


def test_pipeline_reset_after_reconnect():
    pipeline = FramePipeline(FrameClock(0.1))
    first = pipeline.feed(build_frame(500, [])[:20], 1.0)
    assert first == []
    pipeline.reset()
    (timed,) = pipeline.feed(build_frame(0, []), 9.0)
    assert timed.timing.frame_number == 0
    size = len(build_frame(0, []))
    assert timed.stamp_s == pytest.approx(9.0 - size * 10 / 921600)
