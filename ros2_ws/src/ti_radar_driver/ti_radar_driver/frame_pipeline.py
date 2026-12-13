"""Bytes in, timed frames out: the path shared by the live driver and replay.

The live driver and the raw-capture replay both feed data-UART chunks with
their host receipt times into one FramePipeline, so a recorded session
replays through exactly the same parsing, timing and coordinate code.

Pure module: must not import rclpy or serial, so tests run anywhere.
"""

from dataclasses import dataclass
from typing import List, Tuple

from target_tracker.coordinates import cartesian_to_spherical
from ti_radar_driver.frame_timing import FrameClock, FrameTiming
from ti_radar_driver.tlv_parser import Frame, TlvParser

STAMP_ACQUISITION = 'acquisition'
STAMP_RECEIPT = 'receipt'
STAMP_SOURCES = (STAMP_ACQUISITION, STAMP_RECEIPT)

# (range_m, azimuth_rad, elevation_rad, radial_velocity_mps, snr_db)
Detection = Tuple[float, float, float, float, float]


@dataclass
class TimedFrame:
    frame: Frame
    timing: FrameTiming
    stamp_s: float
    detections: List[Detection]


def frame_to_detections(frame):
    """Detections in the REP-103 radar frame (x forward, y left, z up).

    The TI board frame is x right, y boresight, z up.
    """
    detections = []
    for point in frame.points:
        x, y, z = point.y, -point.x, point.z
        r, az, el = cartesian_to_spherical(x, y, z)
        detections.append((float(r), float(az), float(el),
                           float(point.doppler), float(point.snr_db)))
    return detections


class FramePipeline:
    """TLV parser + frame clock. Feed chunks in arrival order."""

    def __init__(self, clock: FrameClock, stamp_source=STAMP_ACQUISITION):
        if stamp_source not in STAMP_SOURCES:
            raise ValueError(f'stamp_source must be one of {STAMP_SOURCES}')
        self.clock = clock
        self.stamp_source = stamp_source
        self.parser = TlvParser()

    def reset(self):
        """Start over after a reconnect: new parser, re-anchored clock."""
        self.parser = TlvParser()
        self.clock.reset()

    def feed(self, chunk, receipt_s):
        """Every complete frame in this chunk, timed.

        All frames completed by one chunk share its receipt time; the frame
        clock spaces their acquisition times by the frame period.
        """
        out = []
        for frame in self.parser.feed(chunk):
            timing = self.clock.update(
                frame.frame_number, receipt_s, frame.time_cpu_cycles,
                frame.packet_bytes)
            stamp = (timing.acquisition_s
                     if self.stamp_source == STAMP_ACQUISITION
                     else timing.receipt_s)
            out.append(TimedFrame(frame, timing, stamp,
                                  frame_to_detections(frame)))
        return out
