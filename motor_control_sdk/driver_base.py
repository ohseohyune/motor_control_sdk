from abc import ABC, abstractmethod

from motor_control_sdk.models import DriverStatus, MotorSdkConfig, WheelCommand, WheelState


class MotorDriverBase(ABC):
    """Abstract motor driver interface.

    Future drivers such as SerialMotorDriver should implement this same
    interface so the ROS node does not need to change when hardware arrives.
    """

    def __init__(self, config: MotorSdkConfig) -> None:
        self._config = config

    @abstractmethod
    def set_command(self, command: WheelCommand) -> None:
        """Store the latest wheel target."""

    @abstractmethod
    def update(self, dt: float) -> None:
        """Advance the driver state by dt seconds."""

    @abstractmethod
    def read_state(self) -> WheelState:
        """Return the latest wheel state snapshot."""

    @abstractmethod
    def stop(self) -> None:
        """Safely stop the motors or simulation."""

    @abstractmethod
    def get_status(self) -> DriverStatus:
        """Return a lightweight health summary for debug publishing."""

    def shutdown(self) -> None:
        """Optional cleanup hook for hardware drivers."""
        self.stop()
