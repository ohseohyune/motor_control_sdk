from motor_control_sdk.models import MotorSdkConfig, WheelCommand


class DifferentialDriveKinematics:
    """Convert robot velocity commands into left/right wheel targets."""

    def __init__(self, config: MotorSdkConfig) -> None:
        self._wheel_radius_m = config.wheel_radius_m
        self._wheel_base_m = config.wheel_base_m
        self._max_wheel_speed_rad_s = config.max_wheel_speed_rad_s

    def twist_to_wheel_command(self, linear_x_m_s: float, angular_z_rad_s: float) -> WheelCommand:
        # For a differential drive robot, left/right wheel linear speed differs
        # by half of the base width times the angular velocity.
        left_linear_m_s = linear_x_m_s - (angular_z_rad_s * self._wheel_base_m * 0.5)
        right_linear_m_s = linear_x_m_s + (angular_z_rad_s * self._wheel_base_m * 0.5)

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
