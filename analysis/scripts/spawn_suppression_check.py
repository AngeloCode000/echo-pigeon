"""Root-cause check: suppress spawning a new track from a detection that
already sits near a live track (patched in-memory; repo code unchanged)."""
import sys
sys.argv = ['x']
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import sim_realism as S
from target_tracker import track_manager as TM

orig = TM.TrackManager.process_scan

def patched(self, stamp_s, detections):
    dt = 0.0
    if self._last_time is not None:
        dt = stamp_s - self._last_time
        if dt < 0.0 or dt > self.max_coast_dt_s:
            self.tracks = []
            dt = 0.0
    self._last_time = stamp_s
    for tr in self.tracks:
        if dt > 0.0:
            tr.ekf.predict(dt)
    meas = [np.asarray(d, float) for d in detections]
    live = list(self.tracks)
    unmatched = self._associate(meas)
    for z in unmatched:
        # do not seed a duplicate on a target an existing track already owns
        if any(t.ekf.mahalanobis(z) < 4 * self.gate_chi2 for t in live):
            continue
        self._spawn_track(z, stamp_s)
    self.tracks = [t for t in self.tracks
                   if t.consecutive_misses < self.max_misses
                   and not (t.state is TM.TrackState.TENTATIVE
                            and t.consecutive_misses >= 2)]
    return self.tracks

names = sys.stdin.read().split('\n')
sel = [s for s in S.SCENARIOS if any(s[0].startswith(n) for n in names if n)]
for label, fn in (('repo', orig), ('patched', patched)):
    TM.TrackManager.process_scan = fn
    S.TrackManager.process_scan = fn
    for name, scen in sel:
        runs = [S.run_once(s, scen, 60.0) for s in range(20)]
        m = {k: np.nanmean([r[k] for r in runs]) for k in S.KEYS}
        print(f"{label:8} {name:<56} cover {m['coverage']:.3f} rmse {m['rmse']:.3f} "
              f"NEES {m['nees']:.2f} IDsw/min {m['id_switches_per_min']:.1f} "
              f"dup {m['dup_frac']:.3f} falseTrk/min {m['false_tracks_per_min']:.1f}", flush=True)
