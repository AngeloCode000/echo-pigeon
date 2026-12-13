import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from data_logger.csv_writer import CsvRunWriter
from data_logger.scoring import score_run_dir
from geometry_msgs.msg import PointStamped
from radar_interfaces.msg import RadarFrameInfo, RadarScan, TargetTrack


class LoggerNode(Node):
    """Records detections, ground truth and tracks to CSV for offline analysis.

    When the node stops it scores the run (data_logger.scoring) and writes
    summary.json into the run directory. On hardware or replay runs,
    radar/frame_info goes to frame_timing.csv and the summary counts
    frames received and lost.

    One timestamped run directory per launch (project_plan.md
    "Engineering requirements"). For full-fidelity replay use
    `ros2 bag record /radar/detections /tracks` alongside or instead.
    """

    def __init__(self):
        super().__init__('logger_node')

        self.declare_parameter('output_dir', '~/echo_pigeon_logs')
        self.declare_parameter('enable', True)
        self.declare_parameter('flush_every_n', 50)
        self.declare_parameter('score_on_exit', True)
        self.declare_parameter('score_assoc_m', 2.0)

        self.writer = None
        if self.get_parameter('enable').value:
            self.writer = CsvRunWriter(
                self.get_parameter('output_dir').value,
                flush_every_n=self.get_parameter('flush_every_n').value)
            self.get_logger().info(f'logging to {self.writer.run_dir}')
        else:
            self.get_logger().info('logging disabled by parameter')

        self.detection_sub = self.create_subscription(
            RadarScan, 'radar/detections', self.scan_callback, 10)
        self.filtered_sub = self.create_subscription(
            RadarScan, 'radar/detections_filtered', self.filtered_callback, 10)
        self.truth_sub = self.create_subscription(
            PointStamped, 'radar/ground_truth', self.truth_callback, 10)
        self.track_sub = self.create_subscription(
            TargetTrack, 'tracks', self.track_callback, 50)
        self.timing_sub = self.create_subscription(
            RadarFrameInfo, 'radar/frame_info', self.timing_callback, 50)

    def scan_callback(self, msg):
        if self.writer is not None:
            self.writer.write_scan(msg.header.stamp.sec,
                                   msg.header.stamp.nanosec, msg.detections)

    def filtered_callback(self, msg):
        if self.writer is not None:
            self.writer.write_filtered_scan(msg.header.stamp.sec,
                                            msg.header.stamp.nanosec,
                                            msg.detections)

    def truth_callback(self, msg):
        if self.writer is not None:
            self.writer.write_truth(msg.header.stamp.sec,
                                    msg.header.stamp.nanosec,
                                    msg.point.x, msg.point.y, msg.point.z)

    def track_callback(self, msg):
        if self.writer is not None:
            self.writer.write_track(msg.header.stamp.sec,
                                    msg.header.stamp.nanosec, msg)

    def timing_callback(self, msg):
        if self.writer is not None:
            self.writer.write_frame_timing(msg)

    def destroy_node(self):
        if self.writer is not None:
            self.writer.close()
            if self.get_parameter('score_on_exit').value:
                summary = score_run_dir(
                    self.writer.run_dir,
                    assoc_m=self.get_parameter('score_assoc_m').value)
                print(f'scored run: {self.writer.run_dir}/summary.json '
                      f'({summary["frames"]} frames)', flush=True)
            self.writer = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
