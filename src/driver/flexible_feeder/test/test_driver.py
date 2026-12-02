import os
import pty

import pytest
import serial

from flexible_feeder.driver import Feeder, Settings, pulse_frame


def settings(**overrides):
    return Settings(**{
        "serial_port": "/dev/unused", "baudrate": 115200, "pulse_ms": 20,
        "write_timeout_sec": 0.5, "reconnect_interval_sec": 2.0, **overrides,
    })


def test_wire_format_matches_pose_relay_reference_and_exclusive_serial_owner():
    # 500 ms is the published pose_relay protocol example; 20 ms comes from its
    # read_serial.command(0x15, struct.pack('<I', 20)), independent of this driver.
    assert pulse_frame(500).hex() == "a55a06000115f4010000259d"
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    feeder = Feeder(settings(serial_port=port))
    try:
        feeder.poll()
        assert feeder.snapshot()["available"]
        with pytest.raises(serial.SerialException):
            serial.Serial(port, exclusive=True)
        os.write(master, b"stream data that must not become an acknowledgement")
        feeder.poll()
        success, state = feeder.trigger()
        assert success and state["sent_count"] == 1
        assert os.read(master, 12).hex() == "a55a0600011514000000ff2e"
        os.close(master)
        master = None
        feeder.poll()
        assert not feeder.snapshot()["available"]
    finally:
        feeder.close()
        if master is not None:
            os.close(master)
        os.close(slave)


class Port:
    in_waiting = 0

    def __init__(self, *, short_write=False):
        self.writes = []
        self.short_write = short_write

    def read(self, size):
        return b""

    def write(self, frame):
        self.writes.append(frame)
        return len(frame) - int(self.short_write)

    def close(self):
        pass


def test_busy_request_is_rejected_instead_of_restarting_or_queueing_pulse():
    now = [10.0]
    port = Port()
    feeder = Feeder(settings(), serial_factory=lambda *a, **k: port, clock=lambda: now[0])
    feeder.poll()
    assert feeder.trigger()[0]
    assert not feeder.trigger()[0]
    assert len(port.writes) == 1
    now[0] += 0.021
    assert feeder.trigger()[0]
    assert len(port.writes) == 2


def test_reconnect_never_replays_a_failed_or_partial_trigger():
    now = [10.0]
    failed, recovered = Port(short_write=True), Port()
    opens = []

    def factory(*args, **kwargs):
        opens.append(args)
        return failed if len(opens) == 1 else recovered

    feeder = Feeder(settings(), serial_factory=factory, clock=lambda: now[0])
    assert not feeder.trigger()[0]
    feeder.poll()
    success, state = feeder.trigger()
    assert not success and not state["available"] and state["sent_count"] == 0
    assert "结果未知" in state["message"]
    feeder.poll()
    assert len(opens) == 1
    now[0] += 2.0
    feeder.poll()
    assert feeder.snapshot()["available"]
    assert recovered.writes == []
    assert feeder.trigger()[0]
    assert len(recovered.writes) == 1


@pytest.mark.parametrize("override", [
    {"serial_port": "relative"}, {"pulse_ms": 0}, {"pulse_ms": True},
    {"pulse_ms": 1.5}, {"pulse_ms": 0x100000000}, {"baudrate": 0},
    {"write_timeout_sec": 0}, {"write_timeout_sec": float("inf")},
    {"reconnect_interval_sec": float("nan")},
])
def test_invalid_hardware_configuration_is_rejected(override):
    with pytest.raises(ValueError):
        settings(**override)
