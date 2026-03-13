# PID Tuning Guide

This guide is for the Arduino firmware at
`arduino/serial_motor_controller/serial_motor_controller.ino`.

It assumes:

- motor driver: Cytron MDD3A
- motor: JGB37-520 encoder motor
- wheel diameter: 65 mm
- firmware serial commands are available through the Arduino serial monitor

## Goal

Tune the wheel-speed controller so that:

- the wheel reaches the requested speed quickly
- the wheel does not oscillate
- low-speed commands still move the wheel reliably
- left and right wheels behave similarly

## Before tuning

Do these first:

1. Confirm wiring with `GET_CONFIG`
2. Confirm encoder counting with `STATUS` or `DEBUG_ON`
3. Confirm motor direction with `SET_PWM,left,right,duration_ms`
4. Set `Config::kUseSimulation = false`
5. Place the robot on a stand so the wheels can spin freely

## Useful serial commands

```text
GET_PID
SET_PID,kp,ki,kd
RESET_PID
STATUS
DEBUG
DEBUG_ON
DEBUG_OFF
BRAKE
COAST
```

## Recommended starting values

The firmware defaults are already a reasonable first guess:

```text
kp = 8.0
ki = 2.0
kd = 0.02
```

If the first closed-loop test feels too aggressive, start lower:

```text
SET_PID,5.0,1.0,0.01
```

## Tuning order

Always tune in this order:

1. `kp`
2. `ki`
3. `kd`

This keeps the process simpler and avoids chasing several effects at once.

## Step 1: Tune Kp

Set `ki` and `kd` near zero first:

```text
SET_PID,6.0,0.0,0.0
```

Then send a moderate speed command from ROS2.

Example:

```powershell
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}" -r 5
```

Watch:

- `/wheel_states`
- `DEBUG_ON` output

Increase `kp` gradually until:

- the wheel reaches target faster
- but does not visibly shake or oscillate

Signs `kp` is too low:

- wheel responds slowly
- measured velocity stays far below target

Signs `kp` is too high:

- wheel chatters
- PWM jumps hard
- velocity oscillates around target

## Step 2: Tune Ki

After `kp` looks reasonable, add a small `ki`.

Example:

```text
SET_PID,8.0,1.0,0.0
```

`ki` helps when:

- the wheel never quite reaches target
- low-speed motion stalls
- steady-state error remains under load

Increase `ki` slowly.

Signs `ki` is too low:

- wheel settles below target speed
- wheel slows too much under light load

Signs `ki` is too high:

- wheel speed slowly surges up and down
- overshoot lasts too long
- recovery after stopping feels sticky

## Step 3: Tune Kd

Add only a small amount of `kd`.

Example:

```text
SET_PID,8.0,2.0,0.02
```

`kd` helps reduce overshoot and soften aggressive response.

Signs `kd` is helpful:

- less overshoot
- smoother step response

Signs `kd` is too high:

- noisy PWM behavior
- wheel feels hesitant
- controller reacts too much to encoder noise

## What to watch in DEBUG output

Important fields:

- `target_left`, `target_right`
- `left_vel`, `right_vel`
- `left_i_pwm`, `right_i_pwm`
- `manual_pwm_mode`

Healthy behavior:

- measured velocity approaches target smoothly
- integral term stays moderate
- no repeated sign-flipping around the target

Warning signs:

- integral grows large and stays large
- measured velocity oscillates hard
- one wheel consistently behaves very differently from the other

## Symptom guide

Wheel barely starts moving at low speed:

- increase `ki` a little
- if needed, increase `kMinEffectivePwm` in the firmware

Wheel responds too slowly:

- increase `kp`

Wheel overshoots and rings:

- reduce `kp`
- or add a little `kd`

Wheel slowly hunts around the target:

- reduce `ki`

Wheel is noisy and twitchy:

- reduce `kd`
- check encoder wiring and noise

One wheel is much worse than the other:

- verify wheel friction
- verify encoder counts
- verify motor polarity and encoder polarity
- compare mechanical alignment

## Practical tuning workflow

Recommended workflow:

1. Tune with wheels in the air
2. Tune again on the floor at low speed
3. Tune again with a person gently holding the robot for mild load
4. Re-check straight driving and in-place turning

Example tuning sequence:

```text
GET_PID
SET_PID,6.0,0.0,0.0
SET_PID,8.0,0.0,0.0
SET_PID,8.0,1.0,0.0
SET_PID,8.0,2.0,0.02
```

## Safety notes

- Start with the robot lifted off the ground
- Use small `cmd_vel` values first
- Keep a hand near power disconnect
- Use `BRAKE` if behavior looks unstable
- Use `COAST` if you want outputs released immediately

## When to change firmware constants instead of PID

Change firmware constants when the issue is structural:

- `kTicksPerRevolution`
  If measured speed is fundamentally scaled wrong
- `kMaxExpectedWheelVelocityRadS`
  If feedforward scaling is unrealistic
- `kMinEffectivePwm`
  If the motor never overcomes static friction at low duty
- `kVelocityLowPassAlpha`
  If encoder-based velocity is too noisy or too sluggish

## Good enough criteria for capstone use

You do not need perfect industrial control.

For a good capstone baseline, aim for:

- both wheels start reliably at low speed
- straight command produces roughly straight travel
- stop command settles quickly
- turning command is repeatable
- no strong oscillation during normal motion
