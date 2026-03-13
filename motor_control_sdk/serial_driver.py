from typing import Any, Callable, Optional

from motor_control_sdk.driver_base import MotorDriverBase
from motor_control_sdk.models import DriverStatus, MotorSdkConfig, WheelCommand, WheelState

try:
    import serial
    from serial import SerialException
except ImportError:  # pragma: no cover - depends on local machine packages
    serial = None
    SerialException = Exception

"""
ROS 노드에서 만든 바퀴 속도 명령을 문자열로 보내고, 반대로 보드가 보내주는 상태 문자열을 읽어서 WheelState로 바꾸는 역할
"""

class SerialMotorDriver(MotorDriverBase): # 실제 모터 컨트롤러와 시리얼 포트로 통신하는 드라이버
    """
    Skeleton driver for future Arduino or MCU serial integration.

    This class intentionally supports only a very small text protocol so the
    team can replace the internals later without changing the ROS node API.

    Expected command line written to the controller:
    CMD,<left_velocity_rad_s>,<right_velocity_rad_s>

    Expected feedback line read from the controller:
    STATE,<left_position_rad>,<right_position_rad>,<left_velocity_rad_s>,<right_velocity_rad_s>,<left_ticks>,<right_ticks>
    """

    def __init__(self, config: MotorSdkConfig, serial_factory: Optional[Callable[[], Any]] = None) -> None:
        super().__init__(config)
        if serial is None and serial_factory is None:
            raise RuntimeError(
                "Serial driver requires the 'pyserial' package. Install python3-serial or pip install pyserial."
            )

        self._command = WheelCommand.zero()
        self._state = WheelState(
            left_position_rad=0.0,
            right_position_rad=0.0,
            left_velocity_rad_s=0.0,
            right_velocity_rad_s=0.0,
            left_ticks=0,
            right_ticks=0,
        )

        self._command_period_sec = 1.0 / config.serial_command_rate_hz
        self._time_since_last_send_sec = self._command_period_sec
        self._reconnect_interval_sec = config.serial_reconnect_interval_sec
        self._time_since_last_connect_attempt_sec = self._reconnect_interval_sec
        self._serial_factory = serial_factory or self._build_default_serial_connection
        self._serial_connection: Optional[Any] = None
        self._last_error_message: Optional[str] = None
        self._connect_if_needed(force=True)

        # Start from a known safe state so the controller does not keep any
        # stale motion command after reconnect or node restart.
        self.stop()

    def set_command(self, command: WheelCommand) -> None:
        self._command = command

    def update(self, dt: float) -> None:
        if dt <= 0.0:
            return

        self._time_since_last_send_sec += dt
        self._time_since_last_connect_attempt_sec += dt

        if not self._connect_if_needed():
            return

        if self._time_since_last_send_sec >= self._command_period_sec:
            if self._send_command(self._command):
                self._time_since_last_send_sec = 0.0

        self._read_feedback_non_blocking()

    def read_state(self) -> WheelState:
        return self._state

    def is_connected(self) -> bool:
        return self._serial_connection is not None and bool(getattr(self._serial_connection, "is_open", True))

    def last_error_message(self) -> Optional[str]:
        return self._last_error_message

    def stop(self) -> None:
        self._command = WheelCommand.zero()
        if self.is_connected() and self._send_command(self._command):
            self._time_since_last_send_sec = 0.0
        else:
            # When disconnected, keep the timer ready so zero-speed is pushed
            # immediately after the next successful reconnect.
            self._time_since_last_send_sec = self._command_period_sec

    def get_status(self) -> DriverStatus:
        if self.is_connected():
            return DriverStatus(
                driver_type="serial",
                connected=True,
                state="connected",
                message="Serial port '%s' connected." % self._config.serial_port,
                port=self._config.serial_port,
                reconnect_interval_sec=self._reconnect_interval_sec,
                target_left_velocity_rad_s=self._command.left_velocity_rad_s,
                target_right_velocity_rad_s=self._command.right_velocity_rad_s,
            )

        error_message = self._last_error_message or "Waiting for serial device."
        return DriverStatus(
            driver_type="serial",
            connected=False,
            state="reconnecting",
            message=error_message,
            port=self._config.serial_port,
            reconnect_interval_sec=self._reconnect_interval_sec,
            last_error_message=error_message,
            target_left_velocity_rad_s=self._command.left_velocity_rad_s,
            target_right_velocity_rad_s=self._command.right_velocity_rad_s,
        )

    def shutdown(self) -> None:
        try:
            self.stop()
        finally:
            self._disconnect()

    def _build_default_serial_connection(self) -> Any:
        return serial.Serial(
            port=self._config.serial_port,
            baudrate=self._config.serial_baudrate,
            timeout=self._config.serial_timeout_sec,
            write_timeout=self._config.serial_timeout_sec,
        )

    def _connect_if_needed(self, force: bool = False) -> bool:
        if self.is_connected():
            return True

        if not force and self._time_since_last_connect_attempt_sec < self._reconnect_interval_sec:
            return False

        self._time_since_last_connect_attempt_sec = 0.0

        try:
            self._serial_connection = self._serial_factory()
            self._last_error_message = None
            return True
        except Exception as exc:
            self._serial_connection = None
            self._last_error_message = str(exc)
            return False

    def _send_command(self, command: WheelCommand) -> bool:
        if not self.is_connected():
            return False

        line = self._format_command_line(command)
        try:
            self._serial_connection.write(line.encode("ascii"))
            return True
        except Exception as exc:
            self._last_error_message = "Failed to write motor command to serial device: %s" % exc
            self._disconnect()
            return False

    def _read_feedback_non_blocking(self) -> None:
        if not self.is_connected():
            return

        bytes_waiting = getattr(self._serial_connection, "in_waiting", 0)
        if bytes_waiting <= 0:
            return

        try:
            raw_line = self._serial_connection.readline()
        except Exception as exc:
            self._last_error_message = "Failed to read wheel feedback from serial device: %s" % exc
            self._disconnect()
            return

        if not raw_line:
            return

        decoded_line = raw_line.decode("ascii", errors="ignore").strip()
        if not decoded_line:
            return

        parsed_state = self._parse_feedback_line(decoded_line)
        if parsed_state is not None:
            self._state = parsed_state

    def _format_command_line(self, command: WheelCommand) -> str:
        return "CMD,{:.4f},{:.4f}\n".format(
            command.left_velocity_rad_s,
            command.right_velocity_rad_s,
        )

    def _parse_feedback_line(self, line: str) -> Optional[WheelState]:
        parts = [part.strip() for part in line.split(",")]
        if len(parts) != 7 or parts[0].upper() != "STATE":
            return None

        try:
            return WheelState(
                left_position_rad=float(parts[1]),
                right_position_rad=float(parts[2]),
                left_velocity_rad_s=float(parts[3]),
                right_velocity_rad_s=float(parts[4]),
                left_ticks=int(parts[5]),
                right_ticks=int(parts[6]),
            )
        except ValueError:
            # Ignore malformed lines so one bad packet does not crash the node.
            return None

    def _disconnect(self) -> None:
        if self._serial_connection is None:
            return

        if getattr(self._serial_connection, "is_open", False):
            try:
                self._serial_connection.close()
            except Exception:
                pass

        self._serial_connection = None


# Extension point:
# Replace the text protocol helpers with your real firmware packet format when
# the Arduino protocol is defined. The rest of the ROS node can stay unchanged.
