import threading
import time

import rclpy
from rclpy.node import Node

from radar_interfaces.msg import RadarFrameInfo, RadarScan
from ti_radar_driver.raw_capture import RawCaptureReader
from ti_radar_driver.replay import pipeline_from_meta
from ti_radar_driver.scan_builder import build_frame_info, build_scan

STAMP_SHIFT = 'shift'
STAMP_RECORDED = 'recorded'


class RawReplayNode(Node):
    """Replays a raw capture through the driver's own frame pipeline.

    Publishes the same radar/detections and radar/frame_info the live
    driver did, paced by the recorded receipt times. stamp_mode 'recorded'
    keeps the original stamps exactly; 'shift' (default) moves every stamp
    by one constant so the capture plays as if it were live now, which
    keeps RViz and TF lookups working. Frame timing settings come from the
    capture unless set here.
    """

    def __init__(self):
        super().__init__('raw_replay_node')
        self.declare_parameter('file', '')
        self.declare_parameter('rate', 1.0)
        self.declare_parameter('loop', False)
        self.declare_parameter('stamp_mode', STAMP_SHIFT)
        self.declare_parameter('frame_id', '')
        self.declare_parameter('exit_when_done', True)
        # Wait for this many subscribers on radar/detections (or until
        # start_timeout_s) before the first frame, so nothing is dropped
        # while the rest of the pipeline is still starting.
        self.declare_parameter('wait_for_subscribers', 1)
        self.declare_parameter('start_timeout_s', 10.0)
        # Overrides; defaults mean "as recorded in the capture".
        self.declare_parameter('frame_period_s', 0.0)
        self.declare_parameter('acquisition_latency_s', -1.0)
        self.declare_parameter('stamp_source', '')

        path = self.get_parameter('file').value
        if not path:
            raise ValueError('set the file parameter to a .epraw capture')
        self.reader = RawCaptureReader(path)
        meta = self.reader.meta
        self.rate = float(self.get_parameter('rate').value)
        if self.rate <= 0:
            raise ValueError('rate must be positive')
        self.loop = self.get_parameter('loop').value
        self.stamp_mode = self.get_parameter('stamp_mode').value
        if self.stamp_mode not in (STAMP_SHIFT, STAMP_RECORDED):
            raise ValueError("stamp_mode must be 'shift' or 'recorded'")
        self.frame_id = (self.get_parameter('frame_id').value
                         or meta.get('frame_id', 'radar_link'))
        latency = self.get_parameter('acquisition_latency_s').value
        self.pipeline_args = dict(
            frame_period_s=self.get_parameter('frame_period_s').value,
            acquisition_latency_s=None if latency < 0 else latency,
            stamp_source=self.get_parameter('stamp_source').value or None)

        self.scan_pub = self.create_publisher(
            RadarScan, 'radar/detections', 10)
        self.info_pub = self.create_publisher(
            RadarFrameInfo, 'radar/frame_info', 10)
        self.done = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.get_logger().info(
            f'replaying {self.reader.path} at {self.rate:g}x, '
            f'stamp_mode {self.stamp_mode}')
        self._thread.start()

    def _wait_for_subscribers(self):
        want = int(self.get_parameter('wait_for_subscribers').value)
        if want <= 0:
            return
        deadline = time.monotonic() + float(
            self.get_parameter('start_timeout_s').value)
        while (self.scan_pub.get_subscription_count() < want
               or self.info_pub.get_subscription_count() < 1):
            if time.monotonic() > deadline:
                self.get_logger().warn(
                    'starting without all subscribers connected')
                return
            if self._stop.wait(0.1):
                return
        # Discovery is two-way; give the subscribers a moment to match.
        self._stop.wait(0.5)

    def _run(self):
        self._wait_for_subscribers()
        offset = 0.0
        passes = 0
        while not self._stop.is_set():
            pipeline = pipeline_from_meta(self.reader.meta,
                                          **self.pipeline_args)
            start_wall = time.monotonic()
            first_ns = last_stamp = None
            frames = 0
            for receipt_ns, chunk in self.reader:
                if self._stop.is_set():
                    return
                if first_ns is None:
                    first_ns = receipt_ns
                    if self.stamp_mode == STAMP_SHIFT:
                        now_ns = self.get_clock().now().nanoseconds
                        offset = max(offset, (now_ns - receipt_ns) * 1e-9)
                due = start_wall + (receipt_ns - first_ns) * 1e-9 / self.rate
                delay = due - time.monotonic()
                if delay > 0 and self._stop.wait(delay):
                    return
                for timed in pipeline.feed(chunk, receipt_ns * 1e-9):
                    scan = build_scan(timed, self.frame_id, offset)
                    self.scan_pub.publish(scan)
                    self.info_pub.publish(
                        build_frame_info(timed, scan.header, offset))
                    last_stamp = timed.stamp_s + offset
                    frames += 1
            passes += 1
            clock = pipeline.clock
            self.get_logger().info(
                f'replay pass {passes}: {frames} frames, '
                f'{clock.frames_missed_total} missed on the wire'
                + (' (file cut short)' if self.reader.truncated else ''))
            if not self.loop or frames == 0:
                break
            if self.stamp_mode == STAMP_SHIFT and last_stamp is not None:
                # Next pass continues after this one, one period later.
                offset = last_stamp + clock.period_s - first_ns * 1e-9
        self.done.set()

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RawReplayNode()
    exit_when_done = node.get_parameter('exit_when_done').value
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if exit_when_done and node.done.is_set():
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
