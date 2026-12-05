"""Bounded UART reads without waiting for a full 4096-byte buffer."""


def read_available(port, max_bytes=4096):
    """Wait for one byte, then drain only bytes already queued.

    The port timeout still bounds idle/shutdown waits. This avoids adding a
    timeout to every small frame. It does not recover acquisition timestamps
    from frames already buffered by the device or operating system.
    """
    if max_bytes < 1:
        raise ValueError('max_bytes must be positive')
    first = port.read(1)
    if not first:
        return b''
    waiting = min(port.in_waiting, max_bytes - 1)
    return first + (port.read(waiting) if waiting else b'')
