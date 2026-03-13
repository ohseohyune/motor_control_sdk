# motor_control_sdk

`motor_control_sdk` is a single ROS2 Python package that provides a mock-ready
motor SDK skeleton for a differential drive robot.

## What it does

- Subscribes to `/cmd_vel` (`geometry_msgs/msg/Twist`)
- Converts robot velocity commands into left/right wheel targets
- Simulates wheel position, wheel velocity, and encoder ticks in a mock driver
- Publishes `/wheel_states` (`sensor_msgs/msg/JointState`)
- Publishes `/encoder_ticks` (`std_msgs/msg/Int64MultiArray`, `[left_ticks, right_ticks]`)
- Publishes `/motor_driver_status` (`std_msgs/msg/String`, JSON payload)
- Stops automatically when the command timeout is reached
- Loads parameters from YAML through a launch file

## Package structure

- `motor_control_sdk/driver_base.py`: abstract driver interface
- `motor_control_sdk/mock_driver.py`: mock driver implementation
- `motor_control_sdk/serial_driver.py`: future hardware serial driver skeleton
- `motor_control_sdk/diff_drive.py`: differential drive kinematics
- `motor_control_sdk/models.py`: shared dataclasses
- `motor_control_sdk/motor_sdk_node.py`: ROS2 node
- `launch/motor_bringup.launch.py`: bringup launch file
- `config/motor_params.yaml`: runtime parameters
- `config/motor_params_serial_example.yaml`: example parameters for serial mode
- `config/motor_params_jgb37_520_330rpm.yaml`: JGB37-520 12V 330 RPM example
- `arduino/serial_motor_controller/serial_motor_controller.ino`: Arduino firmware example
- `arduino/PID_TUNING.md`: practical PID tuning checklist
- `arduino/HARDWARE_BRINGUP.md`: hardware wiring and first power-on checklist
- `SYSTEM_ARCHITECTURE.md`: presentation-friendly system overview and diagrams

## Build

From the workspace root:

```powershell
cd C:\Users\seohy\colcon_ws
colcon build --packages-select motor_control_sdk
```

PowerShell environment setup:

```powershell
.\install\setup.ps1
```

If you are using bash instead:

```bash
source install/setup.bash
```

## Run

```powershell
ros2 launch motor_control_sdk motor_bringup.launch.py
```

Serial mode example:

```powershell
ros2 launch motor_control_sdk motor_bringup.launch.py params_file:=C:\Users\seohy\colcon_ws\install\motor_control_sdk\share\motor_control_sdk\config\motor_params_serial_example.yaml driver_type:=serial
```

If the serial device is not ready yet, the serial driver now keeps running and
retries connection every `serial_reconnect_interval_sec`.

## Test topics

Check wheel state:

```powershell
ros2 topic echo /wheel_states
```

Check encoder ticks:

```powershell
ros2 topic echo /encoder_ticks
```

Check driver status:

```powershell
ros2 topic echo /motor_driver_status
```

## System overview

For a slide-ready architecture summary with Mermaid diagrams, use:

```text
SYSTEM_ARCHITECTURE.md
```

Send a forward command:

```powershell
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}, angular: {z: 0.0}}" -r 5
```

Send a turning command:

```powershell
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}, angular: {z: 0.8}}" -r 5
```

One-shot timeout demo:

```powershell
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}, angular: {z: 0.0}}"
```

After about `0.5` seconds, the node should stop the wheels automatically because
`command_timeout_sec` is enabled.

## Run tests

Pure Python unit tests are included for the kinematics, mock driver, and serial
driver reconnect/parser logic.

```powershell
python -m pytest test
```

## Serial mode notes

Serial mode is now scaffolded, but it expects your controller firmware to speak
this simple text protocol:

```text
PC -> MCU: CMD,<left_velocity_rad_s>,<right_velocity_rad_s>
MCU -> PC: STATE,<left_position_rad>,<right_position_rad>,<left_velocity_rad_s>,<right_velocity_rad_s>,<left_ticks>,<right_ticks>
```

If `pyserial` is not installed, serial mode will fail with a clear startup
error. Mock mode does not require serial packages.

Example `/motor_driver_status` payload:

```json
{"connected": true, "driver_type": "serial", "last_error_message": "", "message": "Serial port 'COM3' connected.", "port": "COM3", "reconnect_interval_sec": 1.0, "state": "connected", "target_left_velocity_rad_s": 0.0, "target_right_velocity_rad_s": 0.0}
```

## Arduino firmware example

An Arduino sketch is included at:

```text
arduino/serial_motor_controller/serial_motor_controller.ino
```

It defaults to `simulation mode`, so you can test the ROS2 serial path with
only an Arduino connected over USB and no motor driver yet. Later, keep the
same packet format and replace the TODO sections for PWM output and encoder
feedback.

The sketch also now includes a generic hardware template for:

- Cytron MDD3A-style dual PWM motor output
- quadrature encoder tick counting
- wheel velocity estimation
- feedforward + PID wheel speed control

To switch from simulation to real hardware, change `Config::kUseSimulation` to
`false` in the Arduino sketch and update the pin/tuning constants near the top
of the file.

The Arduino sketch also accepts manual debug commands over the serial monitor:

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

The current Arduino control loop uses feedforward + PID wheel speed control and
supports live gain tuning over serial during bring-up.

For real-wheel bring-up, use the step-by-step tuning guide in:

```text
arduino/PID_TUNING.md
```

For assembly, wiring, and first power-on checks, use:

```text
arduino/HARDWARE_BRINGUP.md
```

The current default numbers are now biased toward a `65 mm wheel + JGB37-520
12V 330 RPM encoder motor` setup:

- `wheel_radius_m = 0.0325`
- `ticks_per_revolution = 660` in the provided Arduino counting mode
- `max_wheel_speed_rad_s = 35.0`

## Replacing the mock driver later

When hardware is ready:

1. Keep `MotorDriverBase` as the shared driver contract
2. Replace the internals of `SerialMotorDriver` with your real packet format
3. Map encoder feedback into `WheelState`
4. Tune `motor_params_serial_example.yaml` for your real port and baud rate

This keeps the ROS2 topic interface stable while the driver backend changes.
