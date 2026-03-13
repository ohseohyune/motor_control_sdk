import math

from motor_control_sdk.diff_drive import DifferentialDriveKinematics
from motor_control_sdk.models import MotorSdkConfig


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


def test_twist_to_wheel_command_for_straight_motion() -> None:
    kinematics = DifferentialDriveKinematics(make_config())

    command = kinematics.twist_to_wheel_command(linear_x_m_s=0.325, angular_z_rad_s=0.0)

    assert math.isclose(command.left_velocity_rad_s, 10.0, rel_tol=1e-6)
    assert math.isclose(command.right_velocity_rad_s, 10.0, rel_tol=1e-6)


def test_twist_to_wheel_command_for_in_place_rotation() -> None:
    kinematics = DifferentialDriveKinematics(make_config())

    command = kinematics.twist_to_wheel_command(linear_x_m_s=0.0, angular_z_rad_s=2.0)

    expected_wheel_speed = (2.0 * 0.30 * 0.5) / 0.0325
    assert math.isclose(command.left_velocity_rad_s, -expected_wheel_speed, rel_tol=1e-6)
    assert math.isclose(command.right_velocity_rad_s, expected_wheel_speed, rel_tol=1e-6)


def test_twist_to_wheel_command_is_clamped() -> None:
    config = make_config()
    kinematics = DifferentialDriveKinematics(config)

    command = kinematics.twist_to_wheel_command(linear_x_m_s=5.0, angular_z_rad_s=0.0)

    assert command.left_velocity_rad_s == config.max_wheel_speed_rad_s
    assert command.right_velocity_rad_s == config.max_wheel_speed_rad_s
