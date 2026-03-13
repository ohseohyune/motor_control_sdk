from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params_file = PathJoinSubstitution(
        [FindPackageShare("motor_control_sdk"), "config", "motor_params.yaml"]
    )
    params_file = LaunchConfiguration("params_file")
    driver_type = LaunchConfiguration("driver_type")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="YAML file with parameters for motor_sdk_node.",
            ),
            DeclareLaunchArgument(
                "driver_type",
                default_value="mock",
                description="Driver backend override. Use 'mock' or 'serial'.",
            ),
            Node(
                package="motor_control_sdk",
                executable="motor_sdk_node",
                name="motor_sdk_node",
                output="screen",
                parameters=[params_file, {"driver_type": driver_type}],
            ),
        ]
    )
