from dataclasses import dataclass
"""
프로젝트에서 공통으로 사용하는 데이터 형식들을 모아둔 파일

4개의 dataclass : 모두 @dataclass(frozen=True)라서, 한 번 만들면 값을 바꿀 수 없는 읽기 전용 객체
"""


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
    """
    Lightweight driver health summary for debug topics.
    모터 드라이버의 상태 정보를 담는 데이터 클래스
    ROS2 노드에서 디버깅용으로 사용될 수 있는 정보를 담고 있음
    """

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
    """
    Runtime configuration shared across the node, kinematics, and driver.
    프로젝트 전체에서 공유하는 설정값 묶음
    """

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
