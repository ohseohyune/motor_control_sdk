# System Architecture Overview

This document is a presentation-friendly overview of how the current
`motor_control_sdk` package is structured and how it will grow from mock mode
into a real two-wheel motor control stack.

## One-line summary

`/cmd_vel` enters one ROS2 node, gets converted into left/right wheel targets,
passes through a driver interface, and returns wheel feedback as
`/wheel_states`, `/encoder_ticks`, and `/motor_driver_status`.

## High-level architecture

```mermaid
flowchart LR
    CMD["/cmd_vel\ngeometry_msgs/Twist"] --> NODE["motor_sdk_node.py\nROS2 control node"]
    NODE --> DIFF["diff_drive.py\nDifferential drive conversion"]
    DIFF --> WCMD["WheelCommand\nleft/right target rad/s"]
    WCMD --> IFACE["driver_base.py\nMotorDriverBase interface"]

    IFACE --> MOCK["mock_driver.py\nSoftware-only wheel simulation"]
    IFACE --> SERIAL["serial_driver.py\nText protocol over serial"]

    MOCK --> FEEDBACK["WheelState\nposition / velocity / ticks"]
    SERIAL --> MCU["Arduino firmware\nserial_motor_controller.ino"]
    MCU --> DRIVER["Cytron MDD3A\n2-channel motor driver"]
    DRIVER --> MOTORS["JGB37-520 left/right motors"]
    MOTORS --> ENCODERS["Built-in encoders"]
    ENCODERS --> MCU
    MCU --> FEEDBACK

    FEEDBACK --> PUB1["/wheel_states\nsensor_msgs/JointState"]
    FEEDBACK --> PUB2["/encoder_ticks\nstd_msgs/Int64MultiArray"]
    FEEDBACK --> PUB3["/motor_driver_status\nstd_msgs/String(JSON)"]
```

## Control loop view

```mermaid
sequenceDiagram
    participant User as ROS2 user
    participant Node as motor_sdk_node
    participant Driver as MotorDriverBase
    participant MCU as Arduino

    User->>Node: Publish /cmd_vel
    Node->>Node: Convert robot velocity to wheel targets
    Node->>Driver: set_command(left, right)

    loop Timer callback at update_rate_hz
        Node->>Driver: update(dt)
        alt mock mode
            Driver-->>Node: simulated WheelState
        else serial mode
            Driver->>MCU: CMD,left,right
            MCU-->>Driver: STATE,left_pos,right_pos,...
            Driver-->>Node: WheelState
        end
        Node-->>User: publish /wheel_states
        Node-->>User: publish /encoder_ticks
        Node-->>User: publish /motor_driver_status
    end

    alt no new command for command_timeout_sec
        Node->>Driver: stop()
    end
```

## Why the design is split this way

- `motor_sdk_node.py` owns ROS2 topics, timers, parameters, and timeout logic.
- `diff_drive.py` isolates kinematics so it is easy to test and explain.
- `driver_base.py` keeps the driver contract stable while the backend changes.
- `mock_driver.py` lets the team develop without waiting for hardware.
- `serial_driver.py` is the swap point for real Arduino or MCU communication.
- `serial_motor_controller.ino` keeps low-level PWM, encoder, and PID logic near
  the hardware, where timing is simpler and more predictable.

## Current mode vs future mode

| Stage | Driver backend | What is real | What is simulated |
| --- | --- | --- | --- |
| Current demo stage | `MockMotorDriver` | ROS2 topics, node logic, timeout, kinematics | wheel motion, encoder ticks |
| USB serial stage | `SerialMotorDriver` + Arduino simulation mode | ROS2 node, serial protocol, MCU firmware | motor physics |
| Real robot stage | `SerialMotorDriver` + Arduino hardware mode | ROS2 node, serial protocol, PWM output, encoders, motors | almost nothing except small model assumptions |

## Topics and responsibilities

| Topic | Type | Role |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | high-level robot velocity command |
| `/wheel_states` | `sensor_msgs/msg/JointState` | left/right wheel position and velocity feedback |
| `/encoder_ticks` | `std_msgs/msg/Int64MultiArray` | raw encoder counts as `[left, right]` |
| `/motor_driver_status` | `std_msgs/msg/String` | compact health/status JSON for debugging |

## Hardware path for the selected parts

The current default hardware assumption is:

- motor driver: Cytron MDD3A
- motors: JGB37-520 encoder gear motors
- wheel diameter: 65 mm
- estimated wheel radius: `0.0325 m`
- estimated ticks per wheel revolution in the current Arduino counting mode:
  `660`

One value is still intentionally provisional:

- `wheel_base_m`

This should be measured on the final robot frame as the distance between the
left and right wheel centers.

## Presentation talking points

Use this order if you need to explain the system in 60 to 90 seconds:

1. The robot receives a standard ROS2 `/cmd_vel` command.
2. One node converts that into left and right wheel target speeds.
3. A driver interface makes mock mode and real hardware mode look the same to
   the ROS2 node.
4. In mock mode, wheel motion and encoder ticks are simulated for early
   development.
5. In serial mode, the same node talks to Arduino firmware using a simple text
   protocol.
6. The Arduino controls the MDD3A driver, reads encoder feedback, and sends
   wheel state back to ROS2.
7. The system publishes both processed wheel state and raw encoder ticks for
   debugging and future odometry work.

## What can be demonstrated right now

- `mock` mode end-to-end ROS2 topic flow without any hardware
- command timeout auto-stop behavior
- wheel target conversion from `/cmd_vel`
- `/wheel_states`, `/encoder_ticks`, `/motor_driver_status` monitoring
- USB serial protocol testing with only Arduino connected and firmware in
  simulation mode

## What changes when real hardware is attached

- `mock_driver.py` stays for development and tests
- `serial_driver.py` stays as the ROS2-side serial bridge
- `serial_motor_controller.ino` switches from simulation mode to hardware mode
- motor pins, encoder pins, polarity, and PID gains are tuned on the real robot
- `wheel_base_m` is updated from the real chassis measurement

## Related documents

- `README.md`
- `arduino/README.md`
- `arduino/PID_TUNING.md`
- `arduino/HARDWARE_BRINGUP.md`
