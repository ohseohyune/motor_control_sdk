# Arduino Firmware Example

This folder contains an Arduino sketch that matches the serial protocol used by
`motor_control_sdk/motor_control_sdk/serial_driver.py`.

The current defaults are tuned for a likely hardware pair:

- motor driver: Cytron MDD3A
- motor: JGB37-520 encoder motor, 12V, about 330 RPM
- wheel diameter: 65 mm

## File

- `serial_motor_controller/serial_motor_controller.ino`
- `PID_TUNING.md`
- `HARDWARE_BRINGUP.md`
- `../SYSTEM_ARCHITECTURE.md`

## Why this sketch is useful now

The sketch defaults to `simulation mode`, which means:

- you can connect only an Arduino board over USB
- you do not need a motor driver or encoder yet
- ROS2 serial mode can still exchange `CMD/...` and `STATE/...` messages end to end

Later, when real hardware is available, keep the same sketch structure and fill
in the physical motor and encoder hooks.

## Hardware-ready parts already included

The sketch now contains a generic hardware template for:

- Cytron MDD3A-style dual PWM motor outputs
- quadrature encoder direction decoding using channel A interrupts
- wheel tick to radian conversion
- filtered wheel velocity estimation
- feedforward + PID wheel velocity control with anti-windup

This means you do not need to redesign the sketch later. In many cases, you
only need to update pin numbers, invert flags, and tuning constants.

## Serial protocol

ROS2 sends:

```text
CMD,<left_velocity_rad_s>,<right_velocity_rad_s>
```

Arduino replies:

```text
STATE,<left_position_rad>,<right_position_rad>,<left_velocity_rad_s>,<right_velocity_rad_s>,<left_ticks>,<right_ticks>
```

Manual debug commands available from a serial monitor:

```text
PING
GET_CONFIG
GET_PID
SET_PID,kp,ki,kd
RESET_PID
STATUS
RESET_TICKS
BRAKE
COAST
AUTO
SET_PWM,left_pwm,right_pwm,duration_ms
DEBUG
DEBUG_ON
DEBUG_OFF
```

Example replies:

```text
PONG
CONFIG,ticks_per_rev=660,max_rad_s=35.0000,kp_pwm_per_rad_s=8.0000,ki_pwm_per_rad=2.0000,kd_pwm_per_rad_per_sec=0.0200,left_pins=5/6,right_pins=9/10,enc_left=2/4,enc_right=3/8,sim=1
PID,kp=8.0000,ki=2.0000,kd=0.0200,integral_limit_pwm=120.0000
OK,SET_PID,7.5000,1.5000,0.0100
OK,RESET_PID
OK,RESET_TICKS
OK,BRAKE
OK,COAST
OK,AUTO
OK,SET_PWM,80,80,300
DEBUG,target_left=0.0000,target_right=0.0000,left_vel=0.0000,right_vel=0.0000,left_ticks=0,right_ticks=0,manual_pwm_mode=0,manual_left_pwm=0,manual_right_pwm=0,kp=8.0000,ki=2.0000,kd=0.0200,left_i_pwm=0.0000,right_i_pwm=0.0000,sim=1
```

## Recommended bring-up order on real hardware

1. Send `GET_CONFIG` and confirm pin/config values
2. Send `STATUS` and confirm the board is alive
3. Send `SET_PWM,60,0,200` to verify left motor direction
4. Send `SET_PWM,0,60,200` to verify right motor direction
5. Rotate wheels by hand and use `STATUS` or `DEBUG_ON` to confirm encoder ticks
6. If one side is reversed, update the invert flags in the sketch
7. Run closed-loop tests and tune with `GET_PID` and `SET_PID,kp,ki,kd`

Detailed step-by-step tuning notes are in:

```text
arduino/PID_TUNING.md
```

Hardware wiring and first power-on steps are in:

```text
arduino/HARDWARE_BRINGUP.md
```

For the full ROS2-to-Arduino system diagram, use:

```text
../SYSTEM_ARCHITECTURE.md
```

## Suggested test flow

1. Upload the sketch to the Arduino
2. Keep `kUseSimulation = true`
3. Set the correct serial port in `config/motor_params_serial_example.yaml`
4. Launch ROS2 in serial mode
5. Publish `/cmd_vel`
6. Watch `/wheel_states` and `/encoder_ticks`

## Switching to hardware mode later

1. Open `serial_motor_controller.ino`
2. Set `Config::kUseSimulation = false`
3. Update `kLeftMotorPins`, `kRightMotorPins`, `kLeftEncoderPins`, `kRightEncoderPins`
4. Set the invert flags if one wheel spins or counts backward
5. Tune `kTicksPerRevolution` to exactly match the counting method in the sketch
6. Tune `kMaxExpectedWheelVelocityRadS`, PID gains, and `kMinEffectivePwm`

## Default MDD3A wiring in the sketch

The current default pin map is chosen for Arduino Uno or Nano style boards so
the motor driver can use four PWM pins while encoders still keep interrupt pins:

- `D5 -> M1A`
- `D6 -> M1B`
- `D9 -> M2A`
- `D10 -> M2B`
- `D2 -> left encoder A`
- `D4 -> left encoder B`
- `D3 -> right encoder A`
- `D8 -> right encoder B`

This is slightly different from Cytron's basic tutorial example because the
official tutorial does not also reserve pins for dual encoder interrupts.

## MDD3A power wiring checklist

- Connect the battery or motor supply to `VB+` and `VB-`
- Connect Arduino `GND` to MDD3A `GND`
- Connect motor 1 to the `M1` output pair and motor 2 to the `M2` output pair
- Connect Arduino PWM pins to `M1A`, `M1B`, `M2A`, `M2B`
- Use `5Vo` only if your controller-side load is small enough for the board's regulator

For a simple capstone robot, the safest habit is:

- power motors from a dedicated motor battery through `VB+` and `VB-`
- keep grounds common
- do not assume `5Vo` can safely power many extra sensors or high-current boards

## Important note about encoder ticks

The current sketch counts encoder ticks on channel A `CHANGE` interrupts and
uses channel B only for direction. Because of that, `kTicksPerRevolution` must
match this exact counting style. If your encoder datasheet says `PPR`, it may
not be the same as the final tick count reported here.

For the selected JGB37-520 12V 330/333 RPM version, the most likely assumption
is:

- gearbox ratio: about `30:1`
- encoder base resolution: `11 pulses` per motor-shaft revolution per channel
- sketch counting mode: channel A `CHANGE`
- resulting wheel ticks per revolution: about `660`

If your purchased batch differs, measure one full wheel revolution manually and
adjust `kTicksPerRevolution` to match the observed count.

## Common JGB37-520 encoder wire mapping

This motor family is commonly wired like this:

- `Red`: motor terminal
- `White`: motor terminal
- `Blue`: encoder VCC (`3.3V` to `5V`)
- `Black`: encoder GND
- `Yellow`: encoder A
- `Green`: encoder B

Do not connect the encoder power wires directly to the 12V motor supply.

## When hardware is added later

- If your motor driver does not use `PWM + IN1 + IN2`, adapt `driveMotor()`
- If your board needs different interrupt-capable pins, update encoder pins
- If you want a different controller structure, replace `computeClosedLoopPwm()`
- Keep the `CMD` and `STATE` packet format stable if possible
