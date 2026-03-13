# motor_control_sdk

`motor_control_sdk` is a single ROS2 Python package for a differential drive
robot motor stack that can be developed without hardware first and connected to
real motors later.

It was built for a capstone care robot workflow where the team wants to develop
ROS2 motor software now, then swap in a real Arduino + DC motor system later
without rewriting the ROS2 node.

## Overview

- ROS2 Python package based on `rclpy`
- subscribes to `/cmd_vel`
- converts robot commands into left/right wheel targets
- supports `mock` mode for hardware-free development
- supports `serial` mode for Arduino integration
- publishes `/wheel_states`
- publishes `/encoder_ticks`
- publishes `/motor_driver_status`
- stops automatically when command timeout is reached

## Architecture

For the full presentation-friendly version, see
[SYSTEM_ARCHITECTURE.md](SYSTEM_ARCHITECTURE.md).

```mermaid
flowchart LR
    CMD["/cmd_vel"] --> NODE["motor_sdk_node"]
    NODE --> DIFF["diff_drive"]
    DIFF --> IFACE["MotorDriverBase"]
    IFACE --> MOCK["MockMotorDriver"]
    IFACE --> SERIAL["SerialMotorDriver"]
    SERIAL --> MCU["Arduino firmware"]
    MCU --> DRIVER["Cytron MDD3A"]
    DRIVER --> MOTOR["JGB37-520 motors"]
    MOTOR --> ENCODER["encoders"]
    ENCODER --> MCU
    MOCK --> FEEDBACK["WheelState"]
    MCU --> FEEDBACK
    FEEDBACK --> WS["/wheel_states"]
    FEEDBACK --> TICKS["/encoder_ticks"]
    FEEDBACK --> STATUS["/motor_driver_status"]
```

## Current demo scope

### What works right now

- end-to-end `/cmd_vel` to wheel target conversion
- mock wheel position, velocity, and encoder tick simulation
- command timeout auto-stop
- serial protocol skeleton for future Arduino integration
- Arduino firmware template with simulation mode
- Arduino firmware template with PID control and bring-up commands

### What is still intentionally provisional

- real chassis `wheel_base_m`
- exact encoder tick count for the purchased batch
- final PID gains on the real robot
- final motor polarity and encoder polarity after wiring

## Repository map

| Path | Role |
| --- | --- |
| `motor_control_sdk/motor_sdk_node.py` | main ROS2 node |
| `motor_control_sdk/diff_drive.py` | differential drive kinematics |
| `motor_control_sdk/driver_base.py` | shared driver interface |
| `motor_control_sdk/mock_driver.py` | software-only simulation driver |
| `motor_control_sdk/serial_driver.py` | Arduino serial bridge skeleton |
| `motor_control_sdk/models.py` | dataclasses for config, command, state, status |
| `launch/motor_bringup.launch.py` | launch file |
| `config/motor_params.yaml` | default mock parameters |
| `config/motor_params_serial_example.yaml` | serial example parameters |
| `config/motor_params_jgb37_520_330rpm.yaml` | parameters biased toward selected hardware |
| `arduino/serial_motor_controller/serial_motor_controller.ino` | Arduino firmware |
| `arduino/PID_TUNING.md` | wheel PID tuning guide |
| `arduino/HARDWARE_BRINGUP.md` | wiring and first power-on checklist |
| `SYSTEM_ARCHITECTURE.md` | slide-ready system overview |

## Quick start

### 1. Build

From your ROS2 workspace root:

```bash
colcon build --packages-select motor_control_sdk
source install/setup.bash
```

PowerShell:

```powershell
colcon build --packages-select motor_control_sdk
.\install\setup.ps1
```

### 2. Run in mock mode

```bash
ros2 launch motor_control_sdk motor_bringup.launch.py
```

### 3. Check published topics

```bash
ros2 topic echo /wheel_states
ros2 topic echo /encoder_ticks
ros2 topic echo /motor_driver_status
```

### 4. Publish `/cmd_vel`

Forward:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}, angular: {z: 0.0}}" -r 5
```

Turn:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}, angular: {z: 0.8}}" -r 5
```

Timeout demo:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}, angular: {z: 0.0}}"
```

After `command_timeout_sec`, the node should stop the wheels automatically.

## Serial mode

Run with the example serial configuration:

```bash
ros2 launch motor_control_sdk motor_bringup.launch.py \
  params_file:=<your_ws>/src/motor_control_sdk/config/motor_params_serial_example.yaml \
  driver_type:=serial
```

For the selected JGB37-520 example configuration:

```bash
ros2 launch motor_control_sdk motor_bringup.launch.py \
  params_file:=<your_ws>/src/motor_control_sdk/config/motor_params_jgb37_520_330rpm.yaml \
  driver_type:=serial
```

If the serial device is missing or temporarily disconnected, the driver keeps
running and retries connection every `serial_reconnect_interval_sec`.

## Serial protocol

ROS2 sends:

```text
CMD,<left_velocity_rad_s>,<right_velocity_rad_s>
```

Arduino replies:

```text
STATE,<left_position_rad>,<right_position_rad>,<left_velocity_rad_s>,<right_velocity_rad_s>,<left_ticks>,<right_ticks>
```

Example `/motor_driver_status` payload:

```json
{"connected": true, "driver_type": "serial", "last_error_message": "", "message": "Serial port 'COM3' connected.", "port": "COM3", "reconnect_interval_sec": 1.0, "state": "connected", "target_left_velocity_rad_s": 0.0, "target_right_velocity_rad_s": 0.0}
```

## Selected hardware defaults

The current default numbers are biased toward this expected hardware pair:

- motor driver: Cytron MDD3A
- motor: JGB37-520 encoder gear motor
- wheel diameter: `65 mm`
- wheel radius: `0.0325 m`
- estimated ticks per wheel revolution: `660`
- estimated max wheel speed: `35.0 rad/s`

One value still must be measured on the final robot:

- `wheel_base_m`

That value should be the distance between left and right wheel centers on the
real chassis.

## Arduino firmware

The Arduino sketch is here:

- [arduino/serial_motor_controller/serial_motor_controller.ino](arduino/serial_motor_controller/serial_motor_controller.ino)

It supports:

- simulation mode for USB-only serial testing
- hardware mode for real motors and encoders later
- Cytron MDD3A-style PWM output
- encoder counting
- wheel velocity estimation
- feedforward + PID wheel speed control
- manual debug and bring-up commands

Useful serial monitor commands:

- `PING`
- `GET_CONFIG`
- `GET_PID`
- `SET_PID,kp,ki,kd`
- `RESET_PID`
- `STATUS`
- `RESET_TICKS`
- `BRAKE`
- `COAST`
- `AUTO`
- `SET_PWM,left_pwm,right_pwm,duration_ms`
- `DEBUG`
- `DEBUG_ON`
- `DEBUG_OFF`

More details:

- [arduino/README.md](arduino/README.md)
- [arduino/PID_TUNING.md](arduino/PID_TUNING.md)
- [arduino/HARDWARE_BRINGUP.md](arduino/HARDWARE_BRINGUP.md)

## Tests

Pure Python tests are included for:

- differential drive conversion
- mock driver update behavior
- serial parser and reconnect logic

Run:

```bash
python -m pytest test
```

## How to read the code

If you are new to the project, read files in this order:

1. [SYSTEM_ARCHITECTURE.md](SYSTEM_ARCHITECTURE.md)
2. [launch/motor_bringup.launch.py](launch/motor_bringup.launch.py)
3. [motor_control_sdk/motor_sdk_node.py](motor_control_sdk/motor_sdk_node.py)
4. [motor_control_sdk/diff_drive.py](motor_control_sdk/diff_drive.py)
5. [motor_control_sdk/models.py](motor_control_sdk/models.py)
6. [motor_control_sdk/driver_base.py](motor_control_sdk/driver_base.py)
7. [motor_control_sdk/mock_driver.py](motor_control_sdk/mock_driver.py)
8. [motor_control_sdk/serial_driver.py](motor_control_sdk/serial_driver.py)
9. [arduino/serial_motor_controller/serial_motor_controller.ino](arduino/serial_motor_controller/serial_motor_controller.ino)

## Swapping mock for real hardware later

When hardware is ready:

1. Keep `MotorDriverBase` as the shared driver contract.
2. Keep the ROS2 node topic interface unchanged.
3. Use `SerialMotorDriver` as the ROS2-side transport layer.
4. Replace or extend the Arduino packet handling as needed.
5. Tune encoder, polarity, PID, and chassis parameters on the real robot.

This is the main reason the code is split into node, kinematics, interface,
mock driver, serial driver, and firmware layers.
