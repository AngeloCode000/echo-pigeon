import threading

import rclpy
import serial
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from radar_interfaces.msg import RadarFrameInfo, RadarScan
from ti_radar_driver import cfg_loader
from ti_radar_driver.frame_pipeline import FramePipeline, STAMP_SOURCES
from ti_radar_driver.frame_timing import FrameClock, frame_period_from_cfg
from ti_radar_driver.raw_capture import new_capture_path, RawCaptureWriter
from ti_radar_driver.scan_builder import build_frame_info, build_scan
from ti_radar_driver.serial_stream import read_available


def declare_timing_parameters(node):
    """Frame-clock parameters, shared with the raw-capture replay node."""
    # 0 = take the period from the cfg's frameCfg line.
    node.declare_parameter('frame_period_s', 0.0)
    # Middle of the chirp burst to the first byte on the host. Estimate;
    # measure on the bench (docs/setup_guide.md, frame timing check).
    node.declare_parameter('acquisition_latency_s', 0.015)
    node.declare_parameter('clock_drift_ppm', 500.0)
    node.declare_parameter('cpu_clock_hz', 200e6)
    node.declare_parameter('max_gap_frames', 600)
    # 'acquisition' (frame clock) or 'receipt' (host receipt, old behaviour)
    node.declare_parameter('stamp_source', 'acquisition')


def make_clock(node, cfg_text, data_baud):
    """Build the frame clock from node parameters and the cfg in use."""
    period = node.get_parameter('frame_period_s').value
    if period <= 0:
        period = frame_period_from_cfg(cfg_text)
        if period is None:
            raise cfg_loader.CfgError(
                'no frameCfg period in the cfg; set frame_period_s')
    return FrameClock(
        period,
        latency_s=node.get_parameter('acquisition_latency_s').value,
        data_baud=data_baud,
        drift_ppm=node.get_parameter('clock_drift_ppm').value,
        cpu_clock_hz=node.get_parameter('cpu_clock_hz').value,
        max_gap_frames=node.get_parameter('max_gap_frames').value)


def stamp_source(node):
    source = node.get_parameter('stamp_source').value
    if source not in STAMP_SOURCES:
        raise ValueError(f'stamp_source must be one of {STAMP_SOURCES}')
    return source


class GapLogger:
    """Logs frame gaps and clock events without flooding the console."""

    def __init__(self, logger, every_s=5.0):
        self._logger = logger
        self._every_ns = int(every_s * 1e9)
        self._pending = 0
        self._events = 0
        self._last_ns = None
        self._started = False

    def note(self, timing, now_ns):
        if timing.clock_reset and self._started:
            self._logger.warning(
                f'frame {timing.frame_number}: frame counter restarted or '
                'jumped; frame clock re-anchored')
        self._started = True
        if timing.cycle_mismatch:
            self._logger.warning(
                f'frame {timing.frame_number}: cycle counter disagrees '
                'with the frame-number step', throttle_duration_sec=5.0)
        if timing.frames_missed > 0:
            self._pending += timing.frames_missed
            self._events += 1
        if self._pending and (self._last_ns is None
                              or now_ns - self._last_ns >= self._every_ns):
            self._logger.warning(
                f'{self._pending} radar frame(s) missed in '
                f'{self._events} gap(s); {timing.frames_missed_total} '
                'missed in total')
            self._pending = 0
            self._events = 0
            self._last_ns = now_ns


class RadarDriverNode(Node):
    """Serial driver for the TI AWR6843ISK running the out-of-box demo.

    Sends the chirp configuration over the CLI UART, then parses the
    point-cloud TLV stream from the data UART and publishes RadarScan
    frames, including empty ones, which are the tracker's miss signal.
    Scans are stamped with the frame's acquisition time, rebuilt from the
    frame counter and frame period (frame_timing.py); radar/frame_info
    carries the frame number, receipt time and gap counts. With
    raw_capture_dir set, every byte from the data UART is also saved for
    offline replay (raw_capture.py, raw_replay_node).
    Reconnects with backoff, since a board reset detaches usbipd devices.
    """

    RECONNECT_DELAY_S = 3.0

    def __init__(self):
        super().__init__('radar_driver_node')

        self.declare_parameter('cli_port', '/dev/ttyACM0')
        self.declare_parameter('data_port', '/dev/ttyACM1')
        self.declare_parameter('cli_baud', 115200)
        self.declare_parameter('data_baud', 921600)
        self.declare_parameter('cfg_file', '')
        self.declare_parameter('frame_id', 'radar_link')
        self.declare_parameter('raw_capture_dir', '')
        declare_timing_parameters(self)

        self.publisher_ = self.create_publisher(RadarScan, 'radar/detections', 10)
        self.info_publisher = self.create_publisher(
            RadarFrameInfo, 'radar/frame_info', 10)
        self.frame_id = self.get_parameter('frame_id').value
        self.stamp_source = stamp_source(self)
        self.gaps = GapLogger(self.get_logger())

        self._cli = None
        self._data = None
        self._capture = None
        self._frame_clock = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _cfg_path(self):
        path = self.get_parameter('cfg_file').value
        if path:
            return path
        share = get_package_share_directory('ti_radar_driver')
        return f'{share}/config/awr6843isk_default.cfg'

    def _run(self):
        while not self._stop.is_set():
            try:
                self._connect_and_stream()
            except (serial.SerialException, OSError,
                    cfg_loader.CfgError) as error:
                self.get_logger().warning(
                    f'radar connection failed ({error}); '
                    f'retrying in {self.RECONNECT_DELAY_S:.0f} s')
                self._close_ports()
                if self._stop.wait(self.RECONNECT_DELAY_S):
                    return

    def _connect_and_stream(self):
        cli_port = self.get_parameter('cli_port').value
        data_port = self.get_parameter('data_port').value
        self.get_logger().info(
            f'opening CLI {cli_port} and data {data_port}')
        self._cli = serial.Serial(
            cli_port, self.get_parameter('cli_baud').value, timeout=0.5)
        self._data = serial.Serial(
            data_port, self.get_parameter('data_baud').value, timeout=0.5)

        cfg_path = self._cfg_path()
        with open(cfg_path) as f:
            cfg_text = f.read()
        # A previous session may have left the sensor running.
        try:
            cfg_loader.sensor_stop(self._cli)
        except cfg_loader.CfgError:
            pass
        data_baud = self.get_parameter('data_baud').value
        self._frame_clock = make_clock(self, cfg_text, data_baud)
        pipeline = FramePipeline(self._frame_clock, self.stamp_source)
        cfg_loader.send_cfg(self._cli, cfg_text)
        self._data.reset_input_buffer()
        self._open_capture(cfg_path, cfg_text, data_port, data_baud)
        cfg_loader.sensor_start(self._cli)
        self.get_logger().info(
            f'sensor started with {cfg_path}; frame period '
            f'{self._frame_clock.period_s * 1000:.1f} ms, stamps from '
            f'{self.stamp_source} time')

        while not self._stop.is_set():
            chunk = read_available(self._data)
            if not chunk:
                continue
            receipt_ns = self.get_clock().now().nanoseconds
            if self._capture is not None:
                self._capture.write(receipt_ns, chunk)
            for timed in pipeline.feed(chunk, receipt_ns * 1e-9):
                self._publish_frame(timed, receipt_ns)

    def _open_capture(self, cfg_path, cfg_text, data_port, data_baud):
        directory = self.get_parameter('raw_capture_dir').value
        if not directory:
            return
        path = new_capture_path(directory)
        meta = {
            'source': 'radar_driver_node',
            'cfg_path': cfg_path,
            'cfg_text': cfg_text,
            'data_port': data_port,
            'data_baud': data_baud,
            'frame_id': self.frame_id,
            'frame_period_s': self._frame_clock.period_s,
            'acquisition_latency_s': self._frame_clock.latency_s,
            'clock_drift_ppm': self._frame_clock.drift * 1e6,
            'cpu_clock_hz': self._frame_clock.cpu_clock_hz,
            'max_gap_frames': self._frame_clock.max_gap_frames,
            'stamp_source': self.stamp_source,
        }
        self._capture = RawCaptureWriter(path, meta)
        self.get_logger().info(f'raw capture: {path}')

    def _publish_frame(self, timed, receipt_ns):
        scan = build_scan(timed, self.frame_id)
        self.publisher_.publish(scan)
        self.info_publisher.publish(build_frame_info(timed, scan.header))
        self.gaps.note(timed.timing, receipt_ns)

    def _close_ports(self):
        if self._capture is not None:
            self.get_logger().info(
                f'raw capture closed: {self._capture.path} '
                f'({self._capture.bytes} bytes)')
            self._capture.close()
            self._capture = None
        for port in (self._cli, self._data):
            if port is not None:
                try:
                    port.close()
                except (serial.SerialException, OSError):
                    pass
        self._cli = None
        self._data = None

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self._cli is not None:
            try:
                cfg_loader.sensor_stop(self._cli)
            except (cfg_loader.CfgError, serial.SerialException, OSError):
                pass
        self._close_ports()
        if self._frame_clock is not None:
            self.get_logger().info(
                f'{self._frame_clock.frames} frames received, '
                f'{self._frame_clock.frames_missed_total} missed, '
                f'{self._frame_clock.resets} clock re-anchors')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RadarDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
