"""Acquisition timestamps for radar frames, rebuilt from the frame clock.

The out-of-box demo sends no wall-clock time. What arrives on the host is
a frame number, the firmware's cycle counter and the bytes themselves, late
by a variable amount: chirping and processing, UART transmission, USB
polling and OS buffering. Stamping a frame with its host receipt time puts
all of that jitter into the tracker's dt.

The radar's frame timer is far steadier than the host's receipt times, so
frame k was acquired at

    t_k = t_0 + k * T

with T the frameCfg period. Every receipt time is that instant plus a
latency that is never negative, so t_0 is tracked as the lower envelope of
(receipt_k - k*T). The radar's crystal and the host clock never agree
exactly, so the envelope is a line, not a constant: the minimum of each
window of frames is one envelope point, and a straight-line fit through
the recent points gives offset and drift. Until two windows are complete
the envelope is a running minimum allowed to creep upward by `drift_ppm`.
A constant `latency_s` (from the middle of the chirp burst to the first
byte on the host) cannot be seen in the data and is subtracted as a
parameter; measure it on the bench.

Frame-number gaps (frames lost on the wire, or skipped as corrupt) are
counted. A frame number that goes backwards, or jumps further than
`max_gap_frames`, means the sensor restarted, and the clock re-anchors.

The cycle counter is used only as a cross-check: the frame count it
implies is compared with the frame-number step and a disagreement is
flagged. It is never used for the stamp, because its clock rate on a given
board is not confirmed.

Pure module: must not import rclpy or serial, so tests run anywhere.
"""

import math
from dataclasses import dataclass

from ti_radar_driver.cfg_loader import parse_cfg_lines

CYCLE_COUNTER_MODULUS = 1 << 32
UART_BITS_PER_BYTE = 10  # 8N1: start bit, 8 data bits, stop bit


def frame_period_from_cfg(cfg_text):
    """Frame period in seconds from a .cfg's frameCfg line, or None.

    frameCfg <startChirp> <endChirp> <loops> <frames> <periodicity_ms>
             <trigger> <triggerDelay_ms>
    """
    for line in parse_cfg_lines(cfg_text):
        fields = line.split()
        if fields[0] == 'frameCfg' and len(fields) >= 6:
            period_ms = float(fields[5])
            if period_ms > 0:
                return period_ms / 1000.0
    return None


@dataclass
class FrameTiming:
    """Timing for one frame, as the driver publishes it."""

    frame_number: int
    acquisition_s: float
    receipt_s: float
    frames_missed: int          # frames lost since the previous frame
    frames_missed_total: int    # since the clock was created
    clock_reset: bool           # the clock (re)anchored on this frame
    cycle_mismatch: bool        # cycle counter disagrees with frame step
    sensor_dt_s: float          # cycle-counter time since previous frame

    @property
    def receipt_delay_s(self):
        """Host receipt time minus acquisition time."""
        return self.receipt_s - self.acquisition_s


class FrameClock:
    """Turns (frame number, host receipt time) into acquisition times."""

    def __init__(self, period_s, latency_s=0.0, data_baud=921600,
                 drift_ppm=500.0, cpu_clock_hz=200e6, max_gap_frames=600,
                 min_spacing_frac=0.5, window_frames=50, fit_windows=12):
        if period_s <= 0:
            raise ValueError('period_s must be positive')
        self.period_s = float(period_s)
        self.latency_s = float(latency_s)
        self.data_baud = float(data_baud)
        self.drift = float(drift_ppm) * 1e-6
        self.cpu_clock_hz = float(cpu_clock_hz)
        self.max_gap_frames = int(max_gap_frames)
        self.min_spacing_frac = float(min_spacing_frac)
        self.window_frames = int(window_frames)
        self.fit_windows = int(fit_windows)
        self.frames_missed_total = 0
        self.resets = 0
        self.frames = 0
        self._anchored = False

    def reset(self):
        """Forget the anchor (call after a reconnect or sensor restart)."""
        self._anchored = False

    def transmission_s(self, packet_bytes):
        """Time the packet spends on the UART."""
        if not packet_bytes or self.data_baud <= 0:
            return 0.0
        return packet_bytes * UART_BITS_PER_BYTE / self.data_baud

    def update(self, frame_number, receipt_s, time_cpu_cycles=0,
               packet_bytes=0):
        """Timing for the next frame received, in arrival order."""
        self.frames += 1
        # When the first byte reached the host, give or take the jitter.
        first_byte_s = receipt_s - self.transmission_s(packet_bytes)
        restart = False
        if self._anchored:
            step = frame_number - self._last_frame
            restart = step <= 0 or step > self.max_gap_frames
        if not self._anchored or restart:
            return self._anchor(frame_number, receipt_s, first_byte_s,
                                time_cpu_cycles, counted=restart)

        step = frame_number - self._last_frame
        missed = step - 1
        self.frames_missed_total += missed
        k = frame_number - self._anchor_frame
        candidate = first_byte_s - k * self.period_s
        creep = self.drift * max(first_byte_s - self._last_first_byte_s, 0.0)
        self._offset = min(self._offset + creep, candidate)
        self._add_to_window(k, candidate)
        offset = self._envelope(k)
        if offset is None:
            offset = self._offset
        # Never stamp a frame later than its own receipt allows.
        offset = min(offset, candidate)
        acquisition = offset + k * self.period_s - self.latency_s
        floor = (self._last_acquisition
                 + self.min_spacing_frac * self.period_s * step)
        acquisition = max(acquisition, floor)

        sensor_dt, mismatch = self._cycle_check(time_cpu_cycles, step)
        self._remember(frame_number, first_byte_s, acquisition,
                       time_cpu_cycles)
        return FrameTiming(frame_number, acquisition, receipt_s, missed,
                           self.frames_missed_total, False, mismatch,
                           sensor_dt)

    def _anchor(self, frame_number, receipt_s, first_byte_s, cycles,
                counted):
        if counted:
            self.resets += 1
        self._anchored = True
        self._anchor_frame = frame_number
        self._offset = first_byte_s
        self._points = []
        self._window = None
        self._window_min = None
        acquisition = first_byte_s - self.latency_s
        self._remember(frame_number, first_byte_s, acquisition, cycles)
        return FrameTiming(frame_number, acquisition, receipt_s, 0,
                           self.frames_missed_total, True, False, math.nan)

    def _add_to_window(self, k, candidate):
        """Keep the lowest (k, receipt - k*T) of each window of frames."""
        window = k // self.window_frames
        if window != self._window:
            if self._window_min is not None:
                self._points.append(self._window_min)
                del self._points[:-self.fit_windows]
            self._window = window
            self._window_min = (k, candidate)
        elif candidate < self._window_min[1]:
            self._window_min = (k, candidate)

    def _envelope(self, k):
        """Offset at frame k from a line through recent window minima.

        Points well above the first fit (a window spent in a backlog) are
        dropped and the line refitted once.
        """
        points = self._points
        if len(points) < 2:
            return None
        for _ in range(2):
            n = len(points)
            mean_k = sum(p[0] for p in points) / n
            mean_m = sum(p[1] for p in points) / n
            var = sum((p[0] - mean_k) ** 2 for p in points)
            slope = sum((p[0] - mean_k) * (p[1] - mean_m)
                        for p in points) / var
            keep = [p for p in points
                    if p[1] - (mean_m + slope * (p[0] - mean_k)) < 0.002]
            if len(keep) == n or len(keep) < 2:
                break
            points = keep
        return mean_m + slope * (k - mean_k)

    def _remember(self, frame_number, first_byte_s, acquisition, cycles):
        self._last_frame = frame_number
        self._last_first_byte_s = first_byte_s
        self._last_acquisition = acquisition
        self._last_cycles = cycles

    def _cycle_check(self, cycles, step):
        """Sensor-clock time since the previous frame, and a mismatch flag.

        A board that leaves the counter at zero gives no information. A step
        long enough for the 32-bit counter to wrap is ambiguous and skipped.
        """
        if not cycles or not self._last_cycles or self.cpu_clock_hz <= 0:
            return math.nan, False
        wrap_s = CYCLE_COUNTER_MODULUS / self.cpu_clock_hz
        if step * self.period_s > 0.9 * wrap_s:
            return math.nan, False
        delta = (cycles - self._last_cycles) % CYCLE_COUNTER_MODULUS
        sensor_dt = delta / self.cpu_clock_hz
        implied_step = sensor_dt / self.period_s
        return sensor_dt, abs(implied_step - step) > 0.5
