"""Raw capture files: the data UART's bytes exactly as they arrived.

A capture keeps every chunk read from the data port with its host receipt
time, plus the chirp cfg and driver settings that produced it. Replaying
it through the same FramePipeline gives the same frames, stamps and
detections the live driver published, so one bench session can be re-run
through any later tracker or preprocessor change.

This records the board's processed serial output (point cloud TLVs), not
raw ADC samples; ADC capture would need TI's DCA1000 card.

File layout (little-endian):
    magic        8 bytes   'EPRAW01' and a newline
    meta length  uint32
    meta         UTF-8 JSON (cfg text, ports, baud, timing settings)
    records      repeated: receipt_ns int64, length uint32, bytes

A file cut short (power loss, kill -9) reads up to its last whole record.

Pure module: must not import rclpy or serial, so tests run anywhere.
"""

import json
import struct
from datetime import datetime
from pathlib import Path

MAGIC = b'EPRAW01\n'
RECORD_HEADER = struct.Struct('<qI')
FORMAT_VERSION = 1
SUFFIX = '.epraw'


class RawCaptureError(ValueError):
    """The file is not a raw capture, or its header is damaged."""


def new_capture_path(directory, now=None):
    """<directory>/raw_YYYYmmdd_HHMMSS.epraw, made unique if it exists."""
    now = now or datetime.now()
    directory = Path(directory).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    stem = now.strftime('raw_%Y%m%d_%H%M%S')
    path = directory / (stem + SUFFIX)
    n = 1
    while path.exists():
        path = directory / f'{stem}_{n}{SUFFIX}'
        n += 1
    return path


class RawCaptureWriter:
    """Appends chunks to a capture file; flushes about once a second."""

    def __init__(self, path, meta=None, flush_every_s=1.0):
        self.path = Path(path)
        meta = dict(meta or {})
        meta.setdefault('format_version', FORMAT_VERSION)
        meta.setdefault('created', datetime.now().isoformat(timespec='seconds'))
        blob = json.dumps(meta).encode('utf-8')
        self._file = open(self.path, 'wb')
        self._file.write(MAGIC + struct.pack('<I', len(blob)) + blob)
        self._flush_every_ns = int(flush_every_s * 1e9)
        self._last_flush_ns = None
        self.records = 0
        self.bytes = 0

    def write(self, receipt_ns, chunk):
        if not chunk:
            return
        self._file.write(RECORD_HEADER.pack(int(receipt_ns), len(chunk)))
        self._file.write(chunk)
        self.records += 1
        self.bytes += len(chunk)
        if (self._last_flush_ns is None
                or receipt_ns - self._last_flush_ns >= self._flush_every_ns):
            self._file.flush()
            self._last_flush_ns = receipt_ns

    def close(self):
        if not self._file.closed:
            self._file.flush()
            self._file.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class RawCaptureReader:
    """Reads a capture: `meta`, then iterate for (receipt_ns, chunk)."""

    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.truncated = False
        with open(self.path, 'rb') as f:
            head = f.read(len(MAGIC) + 4)
            if len(head) < len(MAGIC) + 4 or head[:len(MAGIC)] != MAGIC:
                raise RawCaptureError(f'{self.path} is not a raw capture')
            (meta_len,) = struct.unpack('<I', head[len(MAGIC):])
            blob = f.read(meta_len)
            if len(blob) != meta_len:
                raise RawCaptureError(f'{self.path}: header cut short')
            try:
                self.meta = json.loads(blob.decode('utf-8'))
            except ValueError as error:
                raise RawCaptureError(f'{self.path}: bad header') from error
            self._data_offset = f.tell()

    def __iter__(self):
        self.truncated = False
        with open(self.path, 'rb') as f:
            f.seek(self._data_offset)
            while True:
                head = f.read(RECORD_HEADER.size)
                if not head:
                    return
                if len(head) < RECORD_HEADER.size:
                    self.truncated = True
                    return
                receipt_ns, length = RECORD_HEADER.unpack(head)
                chunk = f.read(length)
                if len(chunk) < length:
                    self.truncated = True
                    return
                yield receipt_ns, chunk
