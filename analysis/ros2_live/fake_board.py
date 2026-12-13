"""Stand-in AWR6843 board on two pseudo-terminals, for testing the driver.

    python3 fake_board.py --duration 60 --truth truth.csv
    ros2 launch radar_bringup hardware.launch.py rviz:=false \\
        cli_port:=/tmp/fake_radar_cli data_port:=/tmp/fake_radar_data

Answers the CLI port like the out-of-box demo (echo, then 'Done'), and
after sensorStart streams TLV frames on the data port: one target on a
circle, with detection noise and misses. Frames are written late by a
fixed latency plus random jitter and occasional stalls, and a few frames
are dropped, the way a USB serial link delivers them. truth.csv records
each frame's true acquisition time on the host clock, so the driver's
stamps can be checked against it. No hardware involved.
"""

import argparse
import csv
import math
import os
import select
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2_ws', 'src',
                                'ti_radar_driver'))

from ti_radar_driver.tlv_parser import build_frame, DetectedPoint  # noqa: E402


def make_pty(link):
    master, slave = os.openpty()
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(os.ttyname(slave), link)
    return master, slave


def target(t, radius=2.0, period=8.0, center=(4.0, 0.0, 0.3)):
    """Position and velocity in the radar frame (x forward, y left, z up)."""
    w = 2 * math.pi / period
    p = np.array([center[0] + radius * math.cos(w * t),
                  center[1] + radius * math.sin(w * t), center[2]])
    v = np.array([-radius * w * math.sin(w * t),
                  radius * w * math.cos(w * t), 0.0])
    return p, v


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--cli', default='/tmp/fake_radar_cli')
    ap.add_argument('--data', default='/tmp/fake_radar_data')
    ap.add_argument('--duration', type=float, default=60.0,
                    help='seconds of streaming after sensorStart')
    ap.add_argument('--period', type=float, default=0.1)
    ap.add_argument('--latency', type=float, default=0.015)
    ap.add_argument('--jitter', type=float, default=0.01,
                    help='mean of the exponential extra delay, s')
    ap.add_argument('--stall-p', type=float, default=0.05)
    ap.add_argument('--drop-p', type=float, default=0.02)
    ap.add_argument('--cpu-hz', type=float, default=200e6)
    ap.add_argument('--truth', default='fake_board_truth.csv')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)

    cli_master, _cli_slave = make_pty(args.cli)
    data_master, _data_slave = make_pty(args.data)
    print(f'CLI on {args.cli}, data on {args.data}', flush=True)

    # CLI: answer each command until sensorStart.
    line = b''
    started = False
    while not started:
        select.select([cli_master], [], [])
        line += os.read(cli_master, 1024)
        while b'\n' in line:
            command, line = line.split(b'\n', 1)
            command = command.strip()
            if not command:
                continue
            os.write(cli_master, command + b'\r\nDone\r\n')
            if command.startswith(b'sensorStart'):
                started = True

    out = open(args.truth, 'w', newline='')
    truth = csv.writer(out)
    truth.writerow(['frame_number', 'acquisition_s', 'x', 'y', 'z',
                    'written_s', 'dropped'])
    t_start = time.time() + 0.2
    pending = []        # (write_at, frame bytes)
    n_frames = int(args.duration / args.period)
    frame_number = 1
    stall_until = 0.0
    for k in range(n_frames):
        acq = t_start + k * args.period
        p, v = target(acq - t_start)
        points = []
        if rng.random() < 0.9:
            for _ in range(int(rng.integers(2, 5))):
                q = p + rng.normal(0, 0.08, 3)
                doppler = float(p @ v / np.linalg.norm(p))
                # Radar frame -> TI board frame (x right, y boresight, z up).
                points.append(DetectedPoint(-q[1], q[0], q[2],
                                            doppler + rng.normal(0, 0.05),
                                            float(rng.uniform(10, 25)), 5.0))
        if rng.random() < 0.15:
            c = rng.uniform([1, -3, -0.5], [8, 3, 1.0])
            points.append(DetectedPoint(-c[1], c[0], c[2], 0.0, 9.0, 5.0))
        cycles = int(round((acq - t_start) * args.cpu_hz)) % (1 << 32)
        wire = build_frame(frame_number, points, time_cpu_cycles=cycles)
        dropped = rng.random() < args.drop_p
        write_at = acq + args.latency + rng.exponential(args.jitter)
        if rng.random() < args.stall_p:
            stall_until = write_at + rng.uniform(0.1, 0.3)
        write_at = max(write_at, stall_until)
        truth.writerow([frame_number, f'{acq:.6f}', *[f'{c:.4f}' for c in p],
                        f'{write_at:.6f}', int(dropped)])
        if not dropped:
            pending.append((write_at, wire))
        frame_number += 1
        # Write everything due before the next frame is acquired.
        horizon = t_start + (k + 1) * args.period
        while pending and pending[0][0] <= horizon:
            due, wire = pending.pop(0)
            delay = due - time.time()
            if delay > 0:
                time.sleep(delay)
            os.write(data_master, wire)
        delay = horizon - time.time()
        if delay > 0:
            time.sleep(delay)
    for _due, wire in pending:
        os.write(data_master, wire)
    out.close()
    print(f'streamed {n_frames} frames; truth in {args.truth}', flush=True)
    time.sleep(1.0)


if __name__ == '__main__':
    main()
