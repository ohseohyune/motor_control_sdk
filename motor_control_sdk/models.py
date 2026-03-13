from dataclasses import dataclass


@dataclass(frozen=True)
class WheelCommand:
    """Target wheel angular velocities in rad/s."""

    left_velocity_rad_s: float
    right_velocity_rad_s: float

    @staticmethod
    def zero() -> "WheelCommand":
        return WheelCommand(left_velocity_rad_s=0.0, right_velocity_rad_s=0.0)


@dataclass(frozen=True)
class WheelState:
    """Observed wheel state used by the node and any future driver."""

    left_position_rad: float
    right_position_rad: float
    left_velocity_rad_s: float
    right_velocity_rad_s: float
    left_ticks: int
    right_ticks: int


@dataclass(frozen=True)
class DriverStatus:
    """Lightweight driver health summary for debug topics."""

    driver_type: str
    connected: bool
    state: str
    message: str
    port: str = ""
    reconnect_interval_sec: float = 0.0
    last_error_message: str = ""
    target_left_velocity_rad_s: float = 0.0
    target_right_velocity_rad_s: float = 0.0


@dataclass(frozen=True)
class MotorSdkConfig:
    """Runtime configuration shared across the node, kinematics, and driver."""

    driver_type: str
    wheel_radius_m: float
    wheel_base_m: float
    ticks_per_revolution: int
    update_rate_hz: float
    command_timeout_sec: float
    max_wheel_speed_rad_s: float
    mock_accel_limit_rad_s2: float
    left_wheel_name: str
    right_wheel_name: str
    serial_port: str
    serial_baudrate: int
    serial_timeout_sec: float
    serial_command_rate_hz: float
    serial_reconnect_interval_sec: float
