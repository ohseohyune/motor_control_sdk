from typing import List

from motor_control_sdk.models import MotorSdkConfig, WheelCommand
from motor_control_sdk.serial_driver import SerialMotorDriver


class FakeSerialConnection:
    def __init__(self, read_lines: List[bytes] | None = None) -> None:
        self._read_lines = list(read_lines or [])
        self.writes: List[bytes] = []
        self.is_open = True
        self.write_exception: Exception | None = None
        self.read_exception: Exception | None = None

    @property
    def in_waiting(self) -> int:
        return len(self._read_lines)

    def write(self, payload: bytes) -> None:
        if self.write_exception is not None:
            raise self.write_exception
        self.writes.append(payload)

    def readline(self) -> bytes:
        if self.read_exception is not None:
            raise self.read_exception
        if not self._read_lines:
            return b""
        return self._read_lines.pop(0)

    def close(self) -> None:
        self.is_open = False


class SequenceFactory:
    def __init__(self, outcomes: List[object]) -> None:
        self._outcomes = list(outcomes)

    def __call__(self) -> FakeSerialConnection:
        outcome = self._outcomes.pop(0)
        if isinstance(outcome, Exception):
            raise outcome
        return outcome  # type: ignore[return-value]


def make_config() -> MotorSdkConfig:
    return MotorSdkConfig(
        driver_type="serial",
        wheel_radius_m=0.0325,
        wheel_base_m=0.30,
        ticks_per_revolution=660,
        update_rate_hz=50.0,
        command_timeout_sec=0.5,
        max_wheel_speed_rad_s=35.0,
        mock_accel_limit_rad_s2=20.0,
        left_wheel_name="left_wheel_joint",
        right_wheel_name="right_wheel_joint",
        serial_port="COM3",
        serial_baudrate=115200,
        serial_timeout_sec=0.01,
        serial_command_rate_hz=20.0,
        serial_reconnect_interval_sec=0.2,
    )


def test_serial_driver_parses_feedback_line() -> None:
    connection = FakeSerialConnection(read_lines=[b"STATE,1.0,2.0,3.0,4.0,5,6\n"])
    driver = SerialMotorDriver(make_config(), serial_factory=lambda: connection)

    driver.update(0.05)
    state = driver.read_state()

    assert state.left_position_rad == 1.0
    assert state.right_position_rad == 2.0
    assert state.left_velocity_rad_s == 3.0
    assert state.right_velocity_rad_s == 4.0
    assert state.left_ticks == 5
    assert state.right_ticks == 6


def test_serial_driver_reconnects_after_initial_open_failure() -> None:
    connection = FakeSerialConnection()
    factory = SequenceFactory([RuntimeError("port missing"), connection])
    driver = SerialMotorDriver(make_config(), serial_factory=factory)

    assert not driver.is_connected()
    assert driver.last_error_message() == "port missing"

    driver.set_command(WheelCommand(left_velocity_rad_s=1.5, right_velocity_rad_s=-2.5))
    driver.update(0.2)

    assert driver.is_connected()
    assert connection.writes[-1] == b"CMD,1.5000,-2.5000\n"


def test_serial_driver_disconnects_on_write_error_and_recovers() -> None:
    first_connection = FakeSerialConnection()
    second_connection = FakeSerialConnection()
    factory = SequenceFactory([first_connection, second_connection])
    driver = SerialMotorDriver(make_config(), serial_factory=factory)

    first_connection.write_exception = OSError("serial cable unplugged")
    driver.set_command(WheelCommand(left_velocity_rad_s=2.0, right_velocity_rad_s=2.0))
    driver.update(0.2)

    assert not driver.is_connected()
    assert "serial cable unplugged" in (driver.last_error_message() or "")
    assert not first_connection.is_open

    driver.update(0.2)

    assert driver.is_connected()
    assert second_connection.writes[-1] == b"CMD,2.0000,2.0000\n"


def test_serial_driver_status_reflects_connection_state() -> None:
    connection = FakeSerialConnection()
    driver = SerialMotorDriver(make_config(), serial_factory=lambda: connection)
    driver.set_command(WheelCommand(left_velocity_rad_s=1.1, right_velocity_rad_s=-1.2))

    connected_status = driver.get_status()
    assert connected_status.connected is True
    assert connected_status.state == "connected"
    assert connected_status.port == "COM3"
    assert connected_status.target_left_velocity_rad_s == 1.1
    assert connected_status.target_right_velocity_rad_s == -1.2

    connection.write_exception = OSError("temporary failure")
    driver.update(0.2)

    disconnected_status = driver.get_status()
    assert disconnected_status.connected is False
    assert disconnected_status.state == "reconnecting"
    assert "temporary failure" in disconnected_status.message
    assert "temporary failure" in disconnected_status.last_error_message
