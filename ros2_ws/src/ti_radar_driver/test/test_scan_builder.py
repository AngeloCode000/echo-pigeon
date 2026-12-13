"""RadarScan-level replay check; needs the built radar_interfaces package."""

import pytest

pytest.importorskip('radar_interfaces.msg')

from test_raw_capture import live_pipeline, record, synthetic_session  # noqa: E402,I100
from ti_radar_driver.raw_capture import RawCaptureReader  # noqa: E402
from ti_radar_driver.replay import pipeline_from_meta, replay_frames  # noqa: E402
from ti_radar_driver.scan_builder import (  # noqa: E402
    build_frame_info, build_scan, to_time)


def test_to_time_splits_seconds():
    t = to_time(1_700_000_000.25)
    assert (t.sec, t.nanosec) == (1_700_000_000, 250_000_000)


def test_replay_publishes_identical_radar_scans(tmp_path):
    """Done-when for item 10, at the message level."""
    chunks = synthetic_session()
    live = live_pipeline()
    live_scans, live_infos = [], []
    for ns, chunk in chunks:
        for timed in live.feed(chunk, ns * 1e-9):
            scan = build_scan(timed, 'radar_link')
            live_scans.append(scan)
            live_infos.append(build_frame_info(timed, scan.header))

    reader = RawCaptureReader(record(tmp_path / 'a.epraw', chunks))
    replay_scans, replay_infos = [], []
    for _ns, timed in replay_frames(reader, pipeline_from_meta(reader.meta)):
        scan = build_scan(timed, reader.meta['frame_id'])
        replay_scans.append(scan)
        replay_infos.append(build_frame_info(timed, scan.header))

    assert len(live_scans) == 117
    assert replay_scans == live_scans
    assert replay_infos == live_infos
    assert sum(i.frames_missed for i in live_infos) == 3


def test_shifted_replay_keeps_intervals(tmp_path):
    chunks = synthetic_session(n_frames=30)
    reader = RawCaptureReader(record(tmp_path / 'b.epraw', chunks))
    timed = [t for _n, t in replay_frames(reader,
                                          pipeline_from_meta(reader.meta))]
    plain = [build_scan(t, 'radar_link') for t in timed]
    shifted = [build_scan(t, 'radar_link', offset_s=1000.0) for t in timed]

    def ns(scan):
        return scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec

    # Float seconds round to the nearest nanosecond either way.
    assert all(abs(ns(b) - ns(a) - 1000 * 10**9) <= 1
               for a, b in zip(plain, shifted))
    assert [d.range_m for d in plain[3].detections] == \
        [d.range_m for d in shifted[3].detections]
