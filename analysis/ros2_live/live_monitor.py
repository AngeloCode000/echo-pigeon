"""Score the live ROS 2 sim pipeline (radar_bringup sim.launch.py) against ground truth.

Subscribes to radar/ground_truth, radar/detections, radar/detections_filtered and
tracks for a fixed duration, then prints rates and per-frame tracking metrics.
Tracks are grouped by header stamp; truth is matched by nearest stamp.
"""
import sys
import json
import math
from collections import defaultdict

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from radar_interfaces.msg import RadarScan, TargetTrack


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Monitor(Node):
    def __init__(self):
        super().__init__('live_monitor')
        self.truth = {}
        self.tracks = defaultdict(list)
        self.counts = defaultdict(int)
        self.det_points = 0
        self.filt_points = 0
        self.create_subscription(PointStamped, 'radar/ground_truth', self.on_truth, 50)
        self.create_subscription(RadarScan, 'radar/detections', self.on_det, 50)
        self.create_subscription(RadarScan, 'radar/detections_filtered', self.on_filt, 50)
        self.create_subscription(TargetTrack, 'tracks', self.on_track, 200)

    def on_truth(self, m):
        self.counts['truth'] += 1
        self.truth[round(stamp(m.header), 3)] = (m.point.x, m.point.y, m.point.z)

    def on_det(self, m):
        self.counts['detections'] += 1
        self.det_points += len(m.detections)

    def on_filt(self, m):
        self.counts['filtered'] += 1
        self.filt_points += len(m.detections)

    def on_track(self, m):
        self.counts['track_msgs'] += 1
        self.tracks[round(stamp(m.header), 3)].append(
            (m.track_id, m.position_x, m.position_y, m.position_z))


def score(mon, near=1.5, far=3.0):
    tstamps = sorted(mon.truth)
    frames = 0
    covered = 0
    dup = 0
    false_frames = 0
    false_ids = set()
    sq = []
    last_id = None
    switches = 0
    ids = set()
    for ts in tstamps:
        frames += 1
        tx, ty, tz = mon.truth[ts]
        trs = mon.tracks.get(ts, [])
        for tid, *_ in trs:
            ids.add(tid)
        d = [(math.dist((x, y, z), (tx, ty, tz)), tid) for tid, x, y, z in trs]
        close = [e for e in d if e[0] < near]
        if close:
            covered += 1
            best = min(close)
            sq.append(best[0] ** 2)
            if last_id is not None and best[1] != last_id:
                switches += 1
            last_id = best[1]
        if len(close) > 1:
            dup += 1
        fs = [tid for dist, tid in d if dist > far]
        if fs:
            false_frames += 1
            false_ids.update(fs)
    span = (tstamps[-1] - tstamps[0]) if len(tstamps) > 1 else 1.0
    return {
        'frames': frames,
        'span_s': round(span, 1),
        'msg_counts': dict(mon.counts),
        'mean_raw_points_per_scan': round(mon.det_points / max(mon.counts['detections'], 1), 2),
        'mean_filtered_points_per_scan': round(mon.filt_points / max(mon.counts['filtered'], 1), 2),
        'coverage': round(covered / max(frames, 1), 3),
        'rmse_m': round(math.sqrt(sum(sq) / len(sq)), 3) if sq else None,
        'id_switches_per_min': round(switches / span * 60, 1),
        'distinct_track_ids': len(ids),
        'dup_frame_frac': round(dup / max(frames, 1), 3),
        'false_track_frame_frac': round(false_frames / max(frames, 1), 3),
        'distinct_false_ids': len(false_ids),
    }


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    mon = Monitor()
    end = mon.get_clock().now().nanoseconds + dur * 1e9
    while rclpy.ok() and mon.get_clock().now().nanoseconds < end:
        rclpy.spin_once(mon, timeout_sec=0.1)
    print(json.dumps(score(mon), indent=1))
    mon.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
