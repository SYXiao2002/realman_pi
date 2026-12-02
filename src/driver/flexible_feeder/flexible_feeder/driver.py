"""One serial owner; firmware implements pulse timing. No ROS dependency."""

from dataclasses import dataclass
import math
import struct
import time

import serial


def pulse_frame(duration_ms: int) -> bytes:
    """pose_relay v1 GPIO_PULSE (0x15), little-endian uint32 + CRC16/CCITT-FALSE."""
    frame = b"\xa5\x5a\x06\x00\x01\x15" + struct.pack("<I", duration_ms)
    crc = 0xffff
    for value in frame:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xffff if crc & 0x8000 else (crc << 1) & 0xffff
    return frame + struct.pack("<H", crc)


@dataclass(frozen=True)
class Settings:
    serial_port: str
    baudrate: int
    pulse_ms: int
    write_timeout_sec: float
    reconnect_interval_sec: float

    def __post_init__(self):
        if not isinstance(self.serial_port, str) or not self.serial_port.startswith("/"):
            raise ValueError("serial_port must be an absolute device path")
        for name, maximum in (("baudrate", 4_000_000), ("pulse_ms", 0xffffffff)):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= maximum:
                raise ValueError(f"{name} must be an integer in 1..{maximum}")
        for name in ("write_timeout_sec", "reconnect_interval_sec"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")


class Feeder:
    """Called only from the node's mutually exclusive callbacks."""

    def __init__(self, settings: Settings, *, serial_factory=serial.Serial, clock=time.monotonic):
        self.settings = settings
        self._open = serial_factory
        self._clock = clock
        self._serial = None
        self._retry_at = 0.0
        self._busy_until = 0.0
        self._sent_count = 0
        self._error = "等待串口连接"

    def close(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except (OSError, serial.SerialException):
                pass
            self._serial = None

    def _offline(self, error):
        self.close()
        self._error = str(error)
        self._retry_at = self._clock() + self.settings.reconnect_interval_sec

    def poll(self):
        """Reconnect and discard the firmware's continuous IMU/joystick stream."""
        try:
            if self._serial is None and self._clock() >= self._retry_at:
                self._serial = self._open(
                    self.settings.serial_port, self.settings.baudrate,
                    timeout=0, write_timeout=self.settings.write_timeout_sec, exclusive=True,
                )
                self._error = ""
            if self._serial is not None:
                # Bound each callback even if an unexpected peer floods the port.
                self._serial.read(min(self._serial.in_waiting, 65536))
        except (OSError, serial.SerialException) as error:
            self._offline(error)

    def snapshot(self):
        return {
            "available": self._serial is not None,
            "pulse_ms": self.settings.pulse_ms,
            "busy": self._clock() < self._busy_until,
            "sent_count": self._sent_count,
            "message": self._error or "串口已连接",
        }

    def trigger(self):
        if self._serial is None:
            return False, {**self.snapshot(), "message": "供料器串口未连接"}
        if self._clock() < self._busy_until:
            return False, {**self.snapshot(), "message": "上次脉冲仍在计时，请稍后触发"}
        frame = pulse_frame(self.settings.pulse_ms)
        try:
            if self._serial.write(frame) != len(frame):
                raise serial.SerialTimeoutException("触发命令未完整写入串口，执行结果未知")
        except (OSError, serial.SerialException) as error:
            self._offline(error)
            return False, {**self.snapshot(), "message": f"发送失败，执行结果未知；未自动重发：{error}"}
        self._sent_count += 1
        self._busy_until = self._clock() + self.settings.pulse_ms / 1000
        return True, {**self.snapshot(), "message": f"已发送触发命令（{self.settings.pulse_ms} ms）"}
