from ti_radar_driver.serial_stream import read_available


class FakePort:
    def __init__(self, data):
        self.data = data
        self.requests = []

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, size):
        self.requests.append(size)
        assert size <= len(self.data) or size == 1
        result, self.data = self.data[:size], self.data[size:]
        return result


def test_sparse_frame_does_not_wait_for_4096_bytes():
    port = FakePort(b'x' * 72)
    assert read_available(port) == b'x' * 72
    assert port.requests == [1, 71]


def test_idle_read_waits_for_one_byte_only():
    port = FakePort(b'')
    assert read_available(port) == b''
    assert port.requests == [1]


def test_large_backlog_is_bounded_and_preserved():
    port = FakePort(b'x' * 5000)
    assert len(read_available(port)) == 4096
    assert len(read_available(port)) == 904


def test_single_byte_does_not_make_zero_length_read():
    port = FakePort(b'x')
    assert read_available(port) == b'x'
    assert port.requests == [1]
