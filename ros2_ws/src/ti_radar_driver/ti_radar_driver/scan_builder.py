"""ROS messages for timed frames, shared by the driver and the replay node."""

import math

from builtin_interfaces.msg import Time

from radar_interfaces.msg import RadarDetection, RadarFrameInfo, RadarScan


def to_time(seconds):
    """builtin_interfaces/Time from float seconds (non-negative).

    Whole seconds and the fraction are converted separately, so the
    nanoseconds keep the float's full precision.
    """
    sec = math.floor(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    msg = Time()
    msg.sec, msg.nanosec = int(sec), nanosec
    return msg


def build_scan(timed, frame_id, offset_s=0.0):
    """Build the RadarScan for one TimedFrame; offset_s shifts the stamp."""
    scan = RadarScan()
    scan.header.stamp = to_time(timed.stamp_s + offset_s)
    scan.header.frame_id = frame_id
    for r, az, el, doppler, snr in timed.detections:
        det = RadarDetection()
        det.header = scan.header
        det.range_m = r
        det.azimuth_rad = az
        det.elevation_rad = el
        det.radial_velocity_mps = doppler
        det.signal_strength = snr
        scan.detections.append(det)
    return scan


def build_frame_info(timed, header, offset_s=0.0):
    """Build the RadarFrameInfo for one TimedFrame, with its scan's header."""
    t = timed.timing
    info = RadarFrameInfo()
    info.header = header
    info.frame_number = t.frame_number & 0xFFFFFFFF
    info.time_cpu_cycles = timed.frame.time_cpu_cycles & 0xFFFFFFFF
    info.receipt_stamp = to_time(t.receipt_s + offset_s)
    info.frames_missed = max(t.frames_missed, 0)
    info.frames_missed_total = max(t.frames_missed_total, 0)
    info.clock_reset = t.clock_reset
    info.cycle_mismatch = t.cycle_mismatch
    info.num_detected_obj = timed.frame.num_detected_obj
    info.packet_bytes = timed.frame.packet_bytes
    return info
