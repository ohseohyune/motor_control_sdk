import json
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64MultiArray, String

from motor_control_sdk.diff_drive import DifferentialDriveKinematics
from motor_control_sdk.driver_base import MotorDriverBase
from motor_control_sdk.mock_driver import MockMotorDriver
from motor_control_sdk.serial_driver import SerialMotorDriver
from motor_control_sdk.models import DriverStatus, MotorSdkConfig, WheelState


class MotorSdkNode(Node):
    """ROS2 node that bridges /cmd_vel with the active motor driver."""
    
    """
    핵심 역할
    : /cmd_vel로 들어오는 로봇 속도 명령을 받아서 좌우 바퀴 속도 명령으로 바꾸고, 
    선택된 모터 드라이버에 전달한 뒤, 바퀴 상태와 드라이버 상태를 다시 토픽으로 퍼블리시하는 것

    /cmd_vel 입력 -> 바퀴 속도로 변환 -> 드라이버에 전달 -> 바퀴 상태/엔코더/상태 정보 출력

    """

    def __init__(self) -> None:
        super().__init__("motor_sdk_node")

        self._declare_parameters()
        self._config = self._load_and_validate_config()
        self._kinematics = DifferentialDriveKinematics(self._config)
        self._driver = self._create_driver(self._config)

        """
        /wheel_states 토픽용 publisher를 만드는 것
        msg_type은 sensor_msgs/JointState, 토픽 이름은 /wheel_states, 큐 사이즈는 10
        """
        self._wheel_state_publisher = self.create_publisher(JointState, "/wheel_states", 10)
        self._encoder_publisher = self.create_publisher(Int64MultiArray, "/encoder_ticks", 10)
        self._status_publisher = self.create_publisher(String, "/motor_driver_status", 10)
        
        # /cmd_vel 토픽 구독자 생성, msg_type은 geometry_msgs/Twist, 콜백 함수는 self._on_cmd_vel, 큐 사이즈는 10
        self._cmd_subscriber = self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)

        self._last_command_time: Optional[Time] = None
        self._last_update_time = self.get_clock().now()
        self._last_status_publish_time = self._last_update_time
        self._last_status_payload = ""
        self._timeout_announced = False
        self._shutdown_complete = False

        timer_period_sec = 1.0 / self._config.update_rate_hz
        self._timer = self.create_timer(timer_period_sec, self._on_timer)

        self.get_logger().info(
            "motor_sdk_node started with driver='%s', wheel_radius=%.3f m, wheel_base=%.3f m, update_rate=%.1f Hz"
            % (
                self._config.driver_type,
                self._config.wheel_radius_m,
                self._config.wheel_base_m,
                self._config.update_rate_hz,
            )
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter(
            "driver_type",
            "mock",
            ParameterDescriptor(description="Driver backend. Supported values: 'mock', 'serial'."),
        )
        self.declare_parameter(
            "wheel_radius_m",
            0.0325,
            ParameterDescriptor(description="Wheel radius in meters. 65 mm wheel example -> 0.0325 m."),
        )
        self.declare_parameter(
            "wheel_base_m",
            0.30,
            ParameterDescriptor(description="Distance between left and right wheel contact points in meters."),
        )
        self.declare_parameter(
            "ticks_per_revolution",
            660,
            ParameterDescriptor(
                description="Encoder ticks per single wheel revolution. JGB37-520 330 RPM example with channel-A CHANGE counting -> about 660."
            ),
        )
        self.declare_parameter(
            "update_rate_hz",
            50.0,
            ParameterDescriptor(description="Internal simulation and publish rate."),
        )
        self.declare_parameter(
            "command_timeout_sec",
            0.5,
            ParameterDescriptor(description="Stop the wheels when /cmd_vel has not been updated for this long."),
        )
        self.declare_parameter(
            "max_wheel_speed_rad_s",
            35.0,
            ParameterDescriptor(description="Absolute wheel speed limit in rad/s. JGB37-520 330 RPM no-load example -> about 34.6 rad/s."),
        )
        self.declare_parameter(
            "mock_accel_limit_rad_s2",
            20.0,
            ParameterDescriptor(description="Maximum simulated wheel acceleration in rad/s^2."),
        )
        self.declare_parameter(
            "left_wheel_name",
            "left_wheel_joint",
            ParameterDescriptor(description="Name published in sensor_msgs/JointState for the left wheel."),
        )
        self.declare_parameter(
            "right_wheel_name",
            "right_wheel_joint",
            ParameterDescriptor(description="Name published in sensor_msgs/JointState for the right wheel."),
        )
        self.declare_parameter(
            "serial_port",
            "",
            ParameterDescriptor(description="Serial port for a future hardware driver, for example COM3 or /dev/ttyACM0."),
        )
        self.declare_parameter(
            "serial_baudrate",
            115200,
            ParameterDescriptor(description="Baud rate used by the serial motor controller."),
        )
        self.declare_parameter(
            "serial_timeout_sec",
            0.01,
            ParameterDescriptor(description="Non-blocking serial timeout in seconds."),
        )
        self.declare_parameter(
            "serial_command_rate_hz",
            20.0,
            ParameterDescriptor(description="How often the latest wheel command is pushed to the serial controller."),
        )
        self.declare_parameter(
            "serial_reconnect_interval_sec",
            1.0,
            ParameterDescriptor(description="Retry interval in seconds when the serial device is unavailable or disconnected."),
        )

    def _load_and_validate_config(self) -> MotorSdkConfig:
        config = MotorSdkConfig(
            driver_type=str(self.get_parameter("driver_type").value),
            wheel_radius_m=float(self.get_parameter("wheel_radius_m").value),
            wheel_base_m=float(self.get_parameter("wheel_base_m").value),
            ticks_per_revolution=int(self.get_parameter("ticks_per_revolution").value),
            update_rate_hz=float(self.get_parameter("update_rate_hz").value),
            command_timeout_sec=float(self.get_parameter("command_timeout_sec").value),
            max_wheel_speed_rad_s=float(self.get_parameter("max_wheel_speed_rad_s").value),
            mock_accel_limit_rad_s2=float(self.get_parameter("mock_accel_limit_rad_s2").value),
            left_wheel_name=str(self.get_parameter("left_wheel_name").value),
            right_wheel_name=str(self.get_parameter("right_wheel_name").value),
            serial_port=str(self.get_parameter("serial_port").value),
            serial_baudrate=int(self.get_parameter("serial_baudrate").value),
            serial_timeout_sec=float(self.get_parameter("serial_timeout_sec").value),
            serial_command_rate_hz=float(self.get_parameter("serial_command_rate_hz").value),
            serial_reconnect_interval_sec=float(self.get_parameter("serial_reconnect_interval_sec").value),
        )

        errors = []

        if config.driver_type not in {"mock", "serial"}:
            errors.append("driver_type must be either 'mock' or 'serial'.")
        if config.wheel_radius_m <= 0.0:
            errors.append("wheel_radius_m must be > 0.")
        if config.wheel_base_m <= 0.0:
            errors.append("wheel_base_m must be > 0.")
        if config.ticks_per_revolution <= 0:
            errors.append("ticks_per_revolution must be > 0.")
        if config.update_rate_hz <= 0.0:
            errors.append("update_rate_hz must be > 0.")
        if config.command_timeout_sec <= 0.0:
            errors.append("command_timeout_sec must be > 0.")
        if config.max_wheel_speed_rad_s <= 0.0:
            errors.append("max_wheel_speed_rad_s must be > 0.")
        if config.mock_accel_limit_rad_s2 <= 0.0:
            errors.append("mock_accel_limit_rad_s2 must be > 0.")
        if not config.left_wheel_name.strip():
            errors.append("left_wheel_name must not be empty.")
        if not config.right_wheel_name.strip():
            errors.append("right_wheel_name must not be empty.")
        if config.left_wheel_name == config.right_wheel_name:
            errors.append("left_wheel_name and right_wheel_name must be different.")
        if config.serial_baudrate <= 0:
            errors.append("serial_baudrate must be > 0.")
        if config.serial_timeout_sec < 0.0:
            errors.append("serial_timeout_sec must be >= 0.")
        if config.serial_command_rate_hz <= 0.0:
            errors.append("serial_command_rate_hz must be > 0.")
        if config.serial_reconnect_interval_sec <= 0.0:
            errors.append("serial_reconnect_interval_sec must be > 0.")
        if config.driver_type == "serial" and not config.serial_port.strip():
            errors.append("serial_port must not be empty when driver_type is 'serial'.")

        if errors:
            raise ValueError("Invalid motor SDK parameters: " + " ".join(errors))

        return config

    def _create_driver(self, config: MotorSdkConfig) -> MotorDriverBase:
        """
        config.driver_type에 따라 어떤 모터 드라이버 객체를 만들지 결정하는 함수
        - mock : 실제 하드웨어 없이 시뮬레이션된 바퀴 상태를 만들어내는 MockMotorDriver 사용
        - serial : 시리얼 통신을 통해 실제 모터 컨트롤러와 통신하는 SerialMotorDriver 사용
        - 그 외 : 지원하지 않는 드라이버 타입에 대해서는 예외 발생
        """

        if config.driver_type == "mock":
            return MockMotorDriver(config)
        if config.driver_type == "serial":
            return SerialMotorDriver(config)

        raise ValueError("Unsupported driver_type: %s" % config.driver_type)

    def _on_cmd_vel(self, msg: Twist) -> None:
        command = self._kinematics.twist_to_wheel_command(
            linear_x_m_s=msg.linear.x,
            angular_z_rad_s=msg.angular.z,
        )

        self._driver.set_command(command)
        self._last_command_time = self.get_clock().now()
        self._timeout_announced = False

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_update_time).nanoseconds / 1_000_000_000.0
        self._last_update_time = now

        if dt <= 0.0:
            return

        self._apply_command_timeout_if_needed(now)
        self._driver.update(dt)
        self._publish_state(now, self._driver.read_state())
        self._publish_driver_status_if_needed(now, self._driver.get_status())

    def _apply_command_timeout_if_needed(self, now: Time) -> None:
        if self._last_command_time is None:
            return

        timeout_duration = Duration(seconds=self._config.command_timeout_sec)
        if now - self._last_command_time <= timeout_duration:
            return

        if not self._timeout_announced:
            # Timeout is treated as a safety stop rather than a normal zero-speed
            # command so future hardware drivers can implement a stronger stop path.
            self._driver.stop()
            self.get_logger().warn("cmd_vel timeout reached, stopping wheels.")
            self._timeout_announced = True

    def _publish_state(self, now: Time, state: WheelState) -> None:
        wheel_state_msg = JointState()
        wheel_state_msg.header.stamp = now.to_msg()
        wheel_state_msg.name = [self._config.left_wheel_name, self._config.right_wheel_name]
        wheel_state_msg.position = [state.left_position_rad, state.right_position_rad]
        wheel_state_msg.velocity = [state.left_velocity_rad_s, state.right_velocity_rad_s]
        wheel_state_msg.effort = []
        self._wheel_state_publisher.publish(wheel_state_msg)

        encoder_msg = Int64MultiArray()
        encoder_msg.data = [state.left_ticks, state.right_ticks]
        self._encoder_publisher.publish(encoder_msg)

    def _publish_driver_status_if_needed(self, now: Time, status: DriverStatus) -> None:
        payload = json.dumps(
            {
                "driver_type": status.driver_type,
                "connected": status.connected,
                "state": status.state,
                "message": status.message,
                "port": status.port,
                "reconnect_interval_sec": status.reconnect_interval_sec,
                "last_error_message": status.last_error_message,
                "target_left_velocity_rad_s": status.target_left_velocity_rad_s,
                "target_right_velocity_rad_s": status.target_right_velocity_rad_s,
            },
            ensure_ascii=True,
            sort_keys=True,
        )

        elapsed_sec = (now - self._last_status_publish_time).nanoseconds / 1_000_000_000.0
        if payload == self._last_status_payload and elapsed_sec < 1.0:
            return

        status_msg = String()
        status_msg.data = payload
        self._status_publisher.publish(status_msg)
        self._last_status_payload = payload
        self._last_status_publish_time = now

    def shutdown_driver(self) -> None:
        if self._shutdown_complete:
            return

        self.get_logger().info("Stopping motor driver.")
        self._driver.shutdown()
        self._shutdown_complete = True

    def destroy_node(self) -> bool:
        self.shutdown_driver()
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = MotorSdkNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
