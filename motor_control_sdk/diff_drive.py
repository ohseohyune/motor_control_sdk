from motor_control_sdk.models import MotorSdkConfig, WheelCommand

"""
[ input data ]

1) MotorSdkConfig(wheel_radius_m, wheel_base_m, max_wheel_speed_rad_s) 
2) 바퀴의 현재 각속도, 선속도

[ output data ]

1) 좌우 바퀴 각각의 목표 속도 명령(left_velocity_rad_s, right_velocity_rad_s)

"""

class DifferentialDriveKinematics:
    """Convert robot velocity commands into left/right wheel targets."""

    def __init__(self, config: MotorSdkConfig) -> None:
        self._wheel_radius_m = config.wheel_radius_m   # 바퀴 반지름
        self._wheel_base_m = config.wheel_base_m       # 바퀴 사이 간격 (로봇의 너비)
        self._max_wheel_speed_rad_s = config.max_wheel_speed_rad_s # 바퀴가 낼 수 있는 최대 각속도

    def twist_to_wheel_command(self, linear_x_m_s: float, angular_z_rad_s: float) -> WheelCommand:
        # For a differential drive robot, left/right wheel linear speed differs
        # by half of the base width times the angular velocity.

        # 좌우 바퀴의 선속도(m/s)를 구함
        left_linear_m_s = linear_x_m_s - (angular_z_rad_s * self._wheel_base_m * 0.5)
        right_linear_m_s = linear_x_m_s + (angular_z_rad_s * self._wheel_base_m * 0.5)

        # 선형 속도를 각속도로 변환 (v = r * ω -> ω = v / r)
        left_velocity_rad_s = left_linear_m_s / self._wheel_radius_m 
        right_velocity_rad_s = right_linear_m_s / self._wheel_radius_m 

        return WheelCommand(
            left_velocity_rad_s=self._clamp_speed(left_velocity_rad_s),
            right_velocity_rad_s=self._clamp_speed(right_velocity_rad_s),
        )

    def _clamp_speed(self, value: float) -> float:
        if value > self._max_wheel_speed_rad_s:
            return self._max_wheel_speed_rad_s
        if value < -self._max_wheel_speed_rad_s:
            return -self._max_wheel_speed_rad_s
        return value
