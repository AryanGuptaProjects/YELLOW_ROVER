"""Serial JSON driver and offline mock client for Waveshare DDSM Driver HAT (A)."""

from dataclasses import dataclass
import json
import threading
import time
from typing import Optional, Protocol, Sequence

try:
    import serial
except ImportError:  # Allows mock_hardware usage and unit tests without pyserial installed.
    serial = None


CMD_SPEED_CTRL = 10010
CMD_SET_MODE = 10012
CMD_INFO_CHECK = 10032
CMD_HEARTBEAT = 11001

MODE_SPEED_LOOP = 2


class DdsmSerialError(RuntimeError):
    """Raised when UART/serial communication with the DDSM HAT fails."""


@dataclass(frozen=True)
class MotorFeedback:
    """Telemetry decoded from a DDSM115 motor feedback JSON payload."""

    motor_id: int
    rpm: float
    position_raw: Optional[int] = None
    current: Optional[float] = None
    temperature: Optional[float] = None
    error: Optional[int] = None


def _first_numeric(data: dict, keys: Sequence[str]) -> Optional[float]:
    for key in keys:
        val = data.get(key)
        if isinstance(val, (int, float)):
            return float(val)
    return None


def parse_feedback_json(line: str) -> Optional[MotorFeedback]:
    """Parse a JSON feedback line from the ESP32 DDSM Driver HAT."""
    stripped = line.strip()
    if not stripped or not stripped.startswith('{'):
        return None

    try:
        data = json.loads(stripped)
    except json.JSONDecodeError:
        return None

    if not isinstance(data, dict):
        return None

    motor_id = data.get('id')
    rpm = _first_numeric(data, ('rpm', 'vel', 'speed'))
    if not isinstance(motor_id, int) or rpm is None:
        return None

    pos_val = _first_numeric(data, ('pos',))
    err_val = _first_numeric(data, ('err',))
    return MotorFeedback(
        motor_id=motor_id,
        rpm=rpm,
        position_raw=int(pos_val) if pos_val is not None else None,
        current=_first_numeric(data, ('cur', 'current')),
        temperature=_first_numeric(data, ('tem', 'temp')),
        error=int(err_val) if err_val is not None else None,
    )


class DdsmHatClient(Protocol):
    """Interface shared by serial hardware and mock DDSM HAT drivers."""

    def initialize(self, motor_ids: Sequence[int], heartbeat_ms: int) -> None: ...

    def reconnect(self) -> None: ...

    def set_speed(
        self, motor_id: int, rpm: float, act: int
    ) -> Optional[MotorFeedback]: ...

    def query_info(self, motor_id: int) -> Optional[MotorFeedback]: ...

    def stop_all(self, motor_ids: Sequence[int]) -> None: ...

    def close(self) -> None: ...


class SerialDdsmHatClient:
    """Thread-safe UART/serial JSON client for the Waveshare DDSM Driver HAT (A)."""

    def __init__(
        self,
        port: str,
        baudrate: int,
        timeout: float,
        open_on_init: bool = True,
    ) -> None:
        if serial is None:
            raise RuntimeError(
                'pyserial is not installed. Run: sudo apt install -y python3-serial'
            )
        self._port = port
        self._baudrate = baudrate
        self._timeout = timeout
        self._lock = threading.Lock()
        self._ser = None
        if open_on_init:
            self._open_port()

    def _open_port(self) -> None:
        serial_exc = getattr(serial, 'SerialException', OSError)
        try:
            ser = serial.Serial(
                port=self._port, baudrate=self._baudrate, timeout=self._timeout
            )
            ser.reset_input_buffer()
            self._ser = ser
        except (OSError, serial_exc) as exc:
            self._ser = None
            raise DdsmSerialError(
                f'Failed to open serial port {self._port}: {exc}'
            ) from exc

    def reconnect(self) -> None:
        """Close any stale handle and reopen the serial port."""
        with self._lock:
            if self._ser is not None:
                try:
                    if self._ser.is_open:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None
            self._open_port()

    def _exchange(
        self, payload: dict, read_reply: bool = True
    ) -> Optional[MotorFeedback]:
        encoded = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
        serial_exc = getattr(serial, 'SerialException', OSError)
        with self._lock:
            if self._ser is None or not self._ser.is_open:
                raise DdsmSerialError(f'Serial port {self._port} is not open')
            try:
                self._ser.write(encoded)
                self._ser.flush()
                if not read_reply:
                    return None
                raw = self._ser.readline().decode('utf-8', errors='ignore')
            except (OSError, serial_exc) as exc:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                raise DdsmSerialError(
                    f'Serial communication error on {self._port}: {exc}'
                ) from exc
        return parse_feedback_json(raw)

    def initialize(self, motor_ids: Sequence[int], heartbeat_ms: int) -> None:
        """Put all motors in speed loop mode and configure ESP32 heartbeat timeout."""
        for motor_id in motor_ids:
            self._exchange(
                {'T': CMD_SET_MODE, 'id': int(motor_id), 'mode': MODE_SPEED_LOOP},
                read_reply=False,
            )
            time.sleep(0.01)

        if heartbeat_ms >= 0:
            self._exchange(
                {'T': CMD_HEARTBEAT, 'time': int(heartbeat_ms)},
                read_reply=False,
            )

    def set_speed(
        self, motor_id: int, rpm: float, act: int
    ) -> Optional[MotorFeedback]:
        """Command motor speed in RPM and return inline feedback if provided."""
        return self._exchange(
            {
                'T': CMD_SPEED_CTRL,
                'id': int(motor_id),
                'cmd': int(round(rpm)),
                'act': int(act),
            },
            read_reply=True,
        )

    def query_info(self, motor_id: int) -> Optional[MotorFeedback]:
        """Explicitly query motor telemetry using CMD_INFO_CHECK."""
        return self._exchange(
            {'T': CMD_INFO_CHECK, 'id': int(motor_id)},
            read_reply=True,
        )

    def stop_all(self, motor_ids: Sequence[int]) -> None:
        """Command 0 RPM to every motor ID."""
        for motor_id in motor_ids:
            try:
                self.set_speed(motor_id, 0.0, act=0)
            except Exception:
                pass

    def close(self) -> None:
        """Close the underlying serial port."""
        with self._lock:
            if self._ser is not None:
                try:
                    if self._ser.is_open:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None


class MockDdsmHatClient:
    """In-memory mock HAT driver for offline ROS 2 testing without physical hardware."""

    def __init__(self) -> None:
        self._rpms: dict[int, float] = {}

    def initialize(self, motor_ids: Sequence[int], heartbeat_ms: int) -> None:
        del heartbeat_ms
        for motor_id in motor_ids:
            self._rpms[int(motor_id)] = 0.0

    def reconnect(self) -> None:
        return None

    def set_speed(
        self, motor_id: int, rpm: float, act: int
    ) -> Optional[MotorFeedback]:
        del act
        mid = int(motor_id)
        target_rpm = float(int(round(rpm)))
        self._rpms[mid] = target_rpm
        return MotorFeedback(
            motor_id=mid,
            rpm=target_rpm,
            current=round(abs(target_rpm) * 0.02, 2),
            temperature=30.0,
            error=0,
        )

    def query_info(self, motor_id: int) -> Optional[MotorFeedback]:
        mid = int(motor_id)
        rpm = self._rpms.get(mid, 0.0)
        return MotorFeedback(
            motor_id=mid,
            rpm=rpm,
            current=round(abs(rpm) * 0.02, 2),
            temperature=30.0,
            error=0,
        )

    def stop_all(self, motor_ids: Sequence[int]) -> None:
        for motor_id in motor_ids:
            self._rpms[int(motor_id)] = 0.0

    def close(self) -> None:
        return None
