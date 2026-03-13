import math

from motor_control_sdk.driver_base import MotorDriverBase
from motor_control_sdk.models import DriverStatus, MotorSdkConfig, WheelCommand, WheelState


class MockMotorDriver(MotorDriverBase):
    """Simple in-process motor simulation for development without hardware.

    The mock behaves like a limited-acceleration actuator. This makes tests
    more realistic than an instant jump to the target velocity.
    """

    def __init__(self, config: MotorSdkConfig) -> None:
        super().__init__(config)
        self._ticks_per_revolution = config.ticks_per_revolution
        self._accel_limit_rad_s2 = config.mock_accel_limit_rad_s2

        self._command = WheelCommand.zero()

        self._left_position_rad = 0.0
        self._right_position_rad = 0.0
        self._left_velocity_rad_s = 0.0
        self._right_velocity_rad_s = 0.0

    def set_command(self, command: WheelCommand) -> None:
        self._command = command

    def update(self, dt: float) -> None:
        if dt <= 0.0:
            return

        next_left_velocity = self._step_velocity(
            current_velocity=self._left_velocity_rad_s,
            target_velocity=self._command.left_velocity_rad_s,
            dt=dt,
        )
        next_right_velocity = self._step_velocity(
            current_velocity=self._right_velocity_rad_s,
            target_velocity=self._command.right_velocity_rad_s,
            dt=dt,
        )

        # Trapezoidal integration keeps the position update stable even when the
        # timer period has small jitter.
        self._left_position_rad += 0.5 * (self._left_velocity_rad_s + next_left_velocity) * dt
        self._right_position_rad += 0.5 * (self._right_velocity_rad_s + next_right_velocity) * dt

        self._left_velocity_rad_s = next_left_velocity
        self._right_velocity_rad_s = next_right_velocity

    def read_state(self) -> WheelState:
        return WheelState(
            left_position_rad=self._left_position_rad,
            right_position_rad=self._right_position_rad,
            left_velocity_rad_s=self._left_velocity_rad_s,
            right_velocity_rad_s=self._right_velocity_rad_s,
            left_ticks=self._rad_to_ticks(self._left_position_rad),
            right_ticks=self._rad_to_ticks(self._right_position_rad),
        )

    def stop(self) -> None:
        self._command = WheelCommand.zero()
        self._left_velocity_rad_s = 0.0
        self._right_velocity_rad_s = 0.0

    def get_status(self) -> DriverStatus:
        return DriverStatus(
            driver_type="mock",
            connected=True,
            state="ready",
            message="Mock driver active.",
            target_left_velocity_rad_s=self._command.left_velocity_rad_s,
            target_right_velocity_rad_s=self._command.right_velocity_rad_s,
        )

    def _step_velocity(self, current_velocity: float, target_velocity: float, dt: float) -> float:
        max_delta = self._accel_limit_rad_s2 * dt
        delta = target_velocity - current_velocity

        if delta > max_delta:
            delta = max_delta
        elif delta < -max_delta:
            delta = -max_delta

        return current_velocity + delta

    def _rad_to_ticks(self, position_rad: float) -> int:
        revolutions = position_rad / (2.0 * math.pi)
        return int(round(revolutions * self._ticks_per_revolution))


# Extension point:
# When real hardware is available, create SerialMotorDriver in a new module and
# keep the same MotorDriverBase API so MotorSdkNode can swap drivers by config.
