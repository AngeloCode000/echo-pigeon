import numpy as np

from target_tracker.track_manager import TrackManager, TrackState


def confirmed_manager():
    manager = TrackManager()
    for i in range(10):
        manager.process_scan(i / 10, [(5 + i / 10, 0, 0, 1)])
    assert manager.tracks[0].state is TrackState.CONFIRMED
    return manager


def test_gap_expires_old_tracks_instead_of_capping_prediction():
    manager = confirmed_manager()
    assert manager.process_scan(10.9, []) == []


def test_reconnect_detection_starts_fresh_identity():
    manager = confirmed_manager()
    old_id = manager.tracks[0].track_id
    tracks = manager.process_scan(10.9, [(6, 0, 0, 1)])
    assert len(tracks) == 1
    assert tracks[0].track_id != old_id
    assert tracks[0].state is TrackState.TENTATIVE


def test_coast_boundary_uses_full_elapsed_time():
    manager = confirmed_manager()
    before = manager.tracks[0].ekf.x.copy()
    tracks = manager.process_scan(1.9, [])
    assert len(tracks) == 1
    np.testing.assert_allclose(tracks[0].ekf.x[:3], before[:3] + before[3:])


def test_clock_rewind_starts_fresh_identity():
    manager = confirmed_manager()
    old_id = manager.tracks[0].track_id
    tracks = manager.process_scan(0, [(5, 0, 0, 1)])
    assert tracks[0].track_id != old_id
    assert tracks[0].age(0) == 0
