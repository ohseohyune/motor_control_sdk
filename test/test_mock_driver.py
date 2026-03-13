import math

from motor_control_sdk.mock_driver import MockMotorDriver
from motor_control_sdk.models import MotorSdkConfig, WheelCommand


def make_config() -> MotorSdkConfig:
    return MotorSdkConfig(
        driver_type="mock",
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
        serial_reconnect_interval_sec=1.0,
    )


def test_mock_driver_respects_acceleration_limit() -> None:
    driver = MockMotorDriver(make_config())
    driver.set_command(WheelCommand(left_velocity_rad_s=10.0, right_velocity_rad_s=-10.0))

    driver.update(0.1)
    state = driver.read_state()

    assert math.isclose(state.left_velocity_rad_s, 2.0, rel_tol=1e-6)
    assert math.isclose(state.right_velocity_rad_s, -2.0, rel_tol=1e-6)
    assert math.isclose(state.left_position_rad, 0.1, rel_tol=1e-6)
    assert math.isclose(state.right_position_rad, -0.1, rel_tol=1e-6)


def test_mock_driver_generates_ticks_from_position() -> None:
    driver = MockMotorDriver(make_config())
    driver.set_command(WheelCommand(left_velocity_rad_s=6.0, right_velocity_rad_s=6.0))

    for _ in range(10):
        driver.update(0.1)

    state = driver.read_state()

    assert state.left_ticks > 0
    assert state.right_ticks > 0
    assert state.left_ticks == state.right_ticks


def test_mock_driver_stop_zeros_velocities() -> None:
    driver = MockMotorDriver(make_config())
    driver.set_command(WheelCommand(left_velocity_rad_s=8.0, right_velocity_rad_s=8.0))
    driver.update(0.2)

    driver.stop()
    state = driver.read_state()

    assert state.left_velocity_rad_s == 0.0
    assert state.right_velocity_rad_s == 0.0


def test_mock_driver_status_is_ready() -> None:
    driver = MockMotorDriver(make_config())
    driver.set_command(WheelCommand(left_velocity_rad_s=1.2, right_velocity_rad_s=-1.3))

    status = driver.get_status()

    assert status.driver_type == "mock"
    assert status.connected is True
    assert status.state == "ready"
    assert status.target_left_velocity_rad_s == 1.2
    assert status.target_right_velocity_rad_s == -1.3
