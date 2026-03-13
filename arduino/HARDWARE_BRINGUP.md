# Hardware Bring-Up Guide

This guide is for the current capstone hardware assumption:

- Arduino-compatible controller
- Cytron MDD3A motor driver
- 2 x JGB37-520 encoder motors
- 65 mm wheels

Use this together with:

- `arduino/serial_motor_controller/serial_motor_controller.ino`
- `arduino/PID_TUNING.md`

## Goal

Get from loose parts to a safe first wheel-spin test without damaging the
driver, encoder, or controller.

## 1. Parts checklist

Prepare these first:

- Arduino board
- Cytron MDD3A
- 2 x JGB37-520 encoder motors
- motor battery pack
- USB cable for Arduino
- jumper wires
- common ground wiring
- wheel and chassis hardware

Helpful extras:

- multimeter
- fuse or inline protection
- switch between battery and motor driver
- wheel stand or block so wheels can spin freely

## 2. Power rule to remember

Treat motor power and logic power separately.

- Motor battery goes to `VB+` and `VB-` on MDD3A
- Arduino logic uses USB or its own safe logic supply
- Arduino `GND` and MDD3A `GND` must be common
- Encoder VCC goes to logic-level power, not the 12V motor battery

Do not connect encoder power directly to the 12V motor supply.

## 3. Recommended wiring map

Current firmware defaults assume this wiring:

### Motor driver control

- `Arduino D5 -> M1A`
- `Arduino D6 -> M1B`
- `Arduino D9 -> M2A`
- `Arduino D10 -> M2B`
- `Arduino GND -> MDD3A GND`

### Motors

- Left motor leads -> `M1` output pair
- Right motor leads -> `M2` output pair

If left/right are swapped physically, that is okay as long as you stay
consistent in software.

### Encoders

Current firmware defaults assume:

- `Arduino D2 -> left encoder A`
- `Arduino D4 -> left encoder B`
- `Arduino D3 -> right encoder A`
- `Arduino D8 -> right encoder B`
- `Arduino logic VCC -> encoder VCC`
- `Arduino GND -> encoder GND`

### Common JGB37-520 wire colors

This is common, but always verify with your exact batch:

- `Red`: motor terminal
- `White`: motor terminal
- `Blue`: encoder VCC
- `Black`: encoder GND
- `Yellow`: encoder A
- `Green`: encoder B

## 4. Before applying motor power

Check all of these:

- Arduino and MDD3A grounds are connected
- Encoder VCC is not connected to 12V battery
- Battery polarity to `VB+` and `VB-` is correct
- No bare wires can short across driver terminals
- Wheels are lifted off the ground
- `Config::kUseSimulation = false` is set only when hardware wiring is ready

## 5. First power-on sequence

Use this order:

1. Disconnect motor battery
2. Connect Arduino by USB
3. Upload `serial_motor_controller.ino`
4. Open serial monitor at `115200`
5. Send `PING`
6. Send `GET_CONFIG`
7. Send `STATUS`
8. Confirm the board replies correctly
9. Connect motor battery
10. Keep the robot lifted off the ground

If `PING` does not return `PONG`, stop and fix serial first before applying
motor power.

## 6. First motion test

Use manual PWM before closed-loop control.

Test left motor only:

```text
SET_PWM,60,0,200
```

Test right motor only:

```text
SET_PWM,0,60,200
```

Reverse test:

```text
SET_PWM,-60,0,200
SET_PWM,0,-60,200
```

If the wrong wheel moves, swap wiring labels or re-check channel assignment.

If the wheel direction is opposite of expected, do not immediately rewire.
First consider flipping:

- `kInvertLeftMotor`
- `kInvertRightMotor`

## 7. Encoder test

After motor direction looks correct:

1. Send `RESET_TICKS`
2. Turn one wheel slowly by hand
3. Send `STATUS`
4. Check that only that side tick count changes

If direction is opposite, flip:

- `kInvertLeftEncoder`
- `kInvertRightEncoder`

If ticks do not change:

- check encoder VCC and GND
- check channel A/B wiring
- confirm channel A is on interrupt-capable pin

## 8. ROS2 connection test

After Arduino serial looks healthy:

1. Set the correct serial port in `config/motor_params_jgb37_520_330rpm.yaml`
2. Build and source the ROS2 workspace
3. Launch serial mode
4. Echo status and wheel topics

Example:

```powershell
ros2 launch motor_control_sdk motor_bringup.launch.py driver_type:=serial params_file:=C:\Users\seohy\colcon_ws\motor_control_sdk\config\motor_params_jgb37_520_330rpm.yaml
ros2 topic echo /motor_driver_status
ros2 topic echo /wheel_states
ros2 topic echo /encoder_ticks
```

Healthy signs:

- `/motor_driver_status` shows `connected: true`
- `/wheel_states` updates continuously
- `/encoder_ticks` changes when wheels move

## 9. First closed-loop test

Keep the robot lifted.

Start small:

```powershell
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}" -r 5
```

Then test turning:

```powershell
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.5}}" -r 5
```

If motion is unstable:

- stop the publish command
- send `BRAKE`
- reduce speed command
- tune PID using `arduino/PID_TUNING.md`

## 10. Measure wheel base for ROS2 later

When the chassis is fixed, measure:

- center of left wheel
- center of right wheel

That distance becomes:

- `wheel_base_m`

Update the YAML file after measuring. Do not guess this from the motor model.

## 11. Common mistakes

Encoder powered from 12V battery:

- can damage the encoder electronics

No common ground:

- PWM control and encoder readings behave unpredictably

Testing on the floor too early:

- makes debugging harder and less safe

Wrong `ticks_per_revolution`:

- wheel speed and position scaling look wrong even if wiring is correct

Wrong motor/encoder inversion:

- controller fights itself and may look unstable

## 12. Safe stop options

Use these intentionally:

- `BRAKE`
  Use when behavior looks unsafe and you want a strong stop path
- `COAST`
  Use when you want output released without active drive
- stop `/cmd_vel`
  ROS2 timeout will also stop the wheels automatically

## 13. Good first-day success criteria

You are in a good place if all of these work:

- both motors spin in both directions
- both encoders count
- left/right direction signs are correct
- ROS2 serial connection stays up
- `/wheel_states` and `/encoder_ticks` match visible motion
- low-speed `cmd_vel` commands move the wheels without violent oscillation
