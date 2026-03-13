#include <math.h>
#include <stdlib.h>
#include <string.h>

struct DriverChannelPins {
  uint8_t input_a_pin;
  uint8_t input_b_pin;
};

struct EncoderPins {
  uint8_t channel_a_pin;
  uint8_t channel_b_pin;
};

struct WheelCommand {
  float left_velocity_rad_s;
  float right_velocity_rad_s;
};

struct WheelState {
  float left_position_rad;
  float right_position_rad;
  float left_velocity_rad_s;
  float right_velocity_rad_s;
  long left_ticks;
  long right_ticks;
};

struct VelocityPidState {
  float integral_pwm;
  float previous_error_rad_s;
  bool has_previous_error;
};

namespace Config {
const unsigned long kBaudRate = 115200;
const unsigned long kStatePublishPeriodMs = 20;
const unsigned long kCommandTimeoutMs = 500;

// JGB37-520 12V 330/333 RPM variants are commonly 30:1 gearboxes with
// 11 pulses per motor-shaft revolution per encoder channel. This sketch counts
// channel A on CHANGE edges, so the expected output-shaft count is:
// 30 * 11 * 2 = 660 ticks per wheel revolution.
const long kTicksPerRevolution = 660;
const float kSimulationAccelLimitRadS2 = 20.0f;
const float kTwoPi = 6.28318530718f;
const float kVelocityLowPassAlpha = 0.35f;

// These values are only used in hardware mode. They are intentionally grouped
// here so students can tune one place first when wiring arrives.
// 330 RPM at the output shaft is about 34.6 rad/s no-load.
const float kMaxExpectedWheelVelocityRadS = 35.0f;
const float kVelocityKpPwmPerRadS = 8.0f;
const float kVelocityKiPwmPerRad = 2.0f;
const float kVelocityKdPwmPerRadPerSec = 0.02f;
const float kIntegralClampPwm = 120.0f;
const int kPwmMax = 255;
const int kMinEffectivePwm = 40;

// Keep this true until real motor and encoder hardware is wired.
const bool kUseSimulation = true;

// MDD3A uses PWM_PWM mode, not PWM+DIR. That means each motor channel has
// two PWM-capable logic inputs:
// - Input A: forward PWM
// - Input B: reverse PWM
//
// This default chooses PWM pins that still leave D2 and D3 free for encoder
// interrupts on Arduino Uno or Nano boards.
const DriverChannelPins kLeftMotorPins = {5, 6};
const DriverChannelPins kRightMotorPins = {9, 10};
const EncoderPins kLeftEncoderPins = {2, 4};
const EncoderPins kRightEncoderPins = {3, 8};

// Use these flags instead of rewiring when one side spins or counts backward.
const bool kInvertLeftMotor = false;
const bool kInvertRightMotor = false;
const bool kInvertLeftEncoder = false;
const bool kInvertRightEncoder = false;
}  // namespace Config

WheelCommand g_target_command = {0.0f, 0.0f};
WheelState g_state = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0};

unsigned long g_last_update_ms = 0;
unsigned long g_last_publish_ms = 0;
unsigned long g_last_command_ms = 0;

char g_serial_buffer[96];
size_t g_serial_buffer_length = 0;

volatile long g_left_encoder_ticks = 0;
volatile long g_right_encoder_ticks = 0;

long g_last_left_encoder_ticks = 0;
long g_last_right_encoder_ticks = 0;

bool g_debug_stream_enabled = false;
bool g_manual_pwm_mode = false;
int g_manual_left_pwm = 0;
int g_manual_right_pwm = 0;
unsigned long g_manual_pwm_until_ms = 0;

float g_velocity_kp_pwm_per_rad_s = Config::kVelocityKpPwmPerRadS;
float g_velocity_ki_pwm_per_rad = Config::kVelocityKiPwmPerRad;
float g_velocity_kd_pwm_per_rad_per_sec = Config::kVelocityKdPwmPerRadPerSec;
VelocityPidState g_left_pid_state = {0.0f, 0.0f, false};
VelocityPidState g_right_pid_state = {0.0f, 0.0f, false};

void configureHardwarePins();
void stopAllMotorOutputs();
void applyCoastStop();
void applyEmergencyBrake();
void resetTickCounters();
void resetVelocityControllerState();
void updateSimulatedState(float dt_sec);
void updatePhysicalState(float dt_sec);
void applyMotorOutputs(const WheelCommand& command, float dt_sec);
void applyManualPwmOutputs();
void driveMotor(const DriverChannelPins& pins, int signed_pwm);
int computeClosedLoopPwm(
    float target_velocity_rad_s,
    float measured_velocity_rad_s,
    float dt_sec,
    VelocityPidState* pid_state);
float stepTowardTarget(float current_value, float target_value, float accel_limit, float dt_sec);
long radToTicks(float position_rad);
float ticksToRad(long ticks);
float blendVelocity(float previous_velocity, float measured_velocity);
void publishStatePacket(const WheelState& state);
void publishDebugPacket();
void publishConfigPacket();
void publishPidPacket();
void onLeftEncoderAChange();
void onRightEncoderAChange();

void setup() {
  Serial.begin(Config::kBaudRate);

  if (!Config::kUseSimulation) {
    configureHardwarePins();
  }

  g_last_update_ms = millis();
  g_last_publish_ms = g_last_update_ms;
  g_last_command_ms = g_last_update_ms;
}

void loop() {
  const unsigned long now_ms = millis();

  consumeSerialInput(now_ms);
  applyCommandTimeout(now_ms);
  updateController(now_ms);
  publishStateIfDue(now_ms);
}

void consumeSerialInput(unsigned long now_ms) {
  while (Serial.available() > 0) {
    const char incoming_char = static_cast<char>(Serial.read());

    if (incoming_char == '\n' || incoming_char == '\r') {
      if (g_serial_buffer_length > 0) {
        g_serial_buffer[g_serial_buffer_length] = '\0';
        parseCommandLine(g_serial_buffer, now_ms);
        g_serial_buffer_length = 0;
      }
      continue;
    }

    if (g_serial_buffer_length < sizeof(g_serial_buffer) - 1) {
      g_serial_buffer[g_serial_buffer_length++] = incoming_char;
    } else {
      // Reset on overflow so a malformed line does not poison future packets.
      g_serial_buffer_length = 0;
    }
  }
}

void parseCommandLine(char* line, unsigned long now_ms) {
  char* command_name = strtok(line, ",");
  if (command_name == nullptr) {
    return;
  }

  if (strcmp(command_name, "CMD") == 0) {
    char* left_value = strtok(nullptr, ",");
    char* right_value = strtok(nullptr, ",");
    if (left_value == nullptr || right_value == nullptr) {
      return;
    }

    g_manual_pwm_mode = false;
    g_manual_left_pwm = 0;
    g_manual_right_pwm = 0;
    g_target_command.left_velocity_rad_s = static_cast<float>(atof(left_value));
    g_target_command.right_velocity_rad_s = static_cast<float>(atof(right_value));
    g_last_command_ms = now_ms;
    return;
  }

  if (strcmp(command_name, "PING") == 0) {
    Serial.println("PONG");
    return;
  }

  if (strcmp(command_name, "GET_CONFIG") == 0) {
    publishConfigPacket();
    return;
  }

  if (strcmp(command_name, "GET_PID") == 0) {
    publishPidPacket();
    return;
  }

  if (strcmp(command_name, "RESET_PID") == 0) {
    g_velocity_kp_pwm_per_rad_s = Config::kVelocityKpPwmPerRadS;
    g_velocity_ki_pwm_per_rad = Config::kVelocityKiPwmPerRad;
    g_velocity_kd_pwm_per_rad_per_sec = Config::kVelocityKdPwmPerRadPerSec;
    resetVelocityControllerState();
    Serial.println("OK,RESET_PID");
    return;
  }

  if (strcmp(command_name, "SET_PID") == 0) {
    char* kp_value = strtok(nullptr, ",");
    char* ki_value = strtok(nullptr, ",");
    char* kd_value = strtok(nullptr, ",");
    if (kp_value == nullptr || ki_value == nullptr || kd_value == nullptr) {
      Serial.println("ERR,SET_PID_FORMAT");
      return;
    }

    const float kp = static_cast<float>(atof(kp_value));
    const float ki = static_cast<float>(atof(ki_value));
    const float kd = static_cast<float>(atof(kd_value));
    if (kp < 0.0f || ki < 0.0f || kd < 0.0f) {
      Serial.println("ERR,SET_PID_RANGE");
      return;
    }

    g_velocity_kp_pwm_per_rad_s = kp;
    g_velocity_ki_pwm_per_rad = ki;
    g_velocity_kd_pwm_per_rad_per_sec = kd;
    resetVelocityControllerState();

    Serial.print("OK,SET_PID,");
    Serial.print(g_velocity_kp_pwm_per_rad_s, 4);
    Serial.print(",");
    Serial.print(g_velocity_ki_pwm_per_rad, 4);
    Serial.print(",");
    Serial.println(g_velocity_kd_pwm_per_rad_per_sec, 4);
    return;
  }

  if (strcmp(command_name, "STATUS") == 0 || strcmp(command_name, "DEBUG") == 0) {
    publishDebugPacket();
    return;
  }

  if (strcmp(command_name, "RESET_TICKS") == 0) {
    resetTickCounters();
    Serial.println("OK,RESET_TICKS");
    return;
  }

  if (strcmp(command_name, "BRAKE") == 0) {
    applyEmergencyBrake();
    Serial.println("OK,BRAKE");
    return;
  }

  if (strcmp(command_name, "COAST") == 0) {
    applyCoastStop();
    Serial.println("OK,COAST");
    return;
  }

  if (strcmp(command_name, "AUTO") == 0) {
    g_manual_pwm_mode = false;
    g_manual_left_pwm = 0;
    g_manual_right_pwm = 0;
    g_target_command.left_velocity_rad_s = 0.0f;
    g_target_command.right_velocity_rad_s = 0.0f;
    resetVelocityControllerState();
    Serial.println("OK,AUTO");
    return;
  }

  if (strcmp(command_name, "SET_PWM") == 0) {
    char* left_pwm_value = strtok(nullptr, ",");
    char* right_pwm_value = strtok(nullptr, ",");
    char* duration_value = strtok(nullptr, ",");
    if (left_pwm_value == nullptr || right_pwm_value == nullptr || duration_value == nullptr) {
      Serial.println("ERR,SET_PWM_FORMAT");
      return;
    }

    const int left_pwm = constrain(atoi(left_pwm_value), -Config::kPwmMax, Config::kPwmMax);
    const int right_pwm = constrain(atoi(right_pwm_value), -Config::kPwmMax, Config::kPwmMax);
    const long duration_ms = max(0L, atol(duration_value));

    g_manual_pwm_mode = true;
    g_manual_left_pwm = left_pwm;
    g_manual_right_pwm = right_pwm;
    g_manual_pwm_until_ms = now_ms + static_cast<unsigned long>(duration_ms);
    g_last_command_ms = now_ms;
    resetVelocityControllerState();

    Serial.print("OK,SET_PWM,");
    Serial.print(left_pwm);
    Serial.print(",");
    Serial.print(right_pwm);
    Serial.print(",");
    Serial.println(duration_ms);
    return;
  }

  if (strcmp(command_name, "DEBUG_ON") == 0) {
    g_debug_stream_enabled = true;
    Serial.println("OK,DEBUG_ON");
    return;
  }

  if (strcmp(command_name, "DEBUG_OFF") == 0) {
    g_debug_stream_enabled = false;
    Serial.println("OK,DEBUG_OFF");
    return;
  }

  Serial.print("ERR,UNKNOWN_COMMAND,");
  Serial.println(command_name);
}

void applyCommandTimeout(unsigned long now_ms) {
  if ((now_ms - g_last_command_ms) <= Config::kCommandTimeoutMs) {
    return;
  }

  applyEmergencyBrake();
}

void updateController(unsigned long now_ms) {
  const float dt_sec = (now_ms - g_last_update_ms) * 0.001f;
  g_last_update_ms = now_ms;

  if (dt_sec <= 0.0f) {
    return;
  }

  if (Config::kUseSimulation) {
    updateSimulatedState(dt_sec);
  } else {
    updatePhysicalState(dt_sec);
    if (g_manual_pwm_mode && now_ms < g_manual_pwm_until_ms) {
      applyManualPwmOutputs();
    } else {
      if (g_manual_pwm_mode) {
        g_manual_pwm_mode = false;
        g_manual_left_pwm = 0;
        g_manual_right_pwm = 0;
        resetVelocityControllerState();
        stopAllMotorOutputs();
      }
      applyMotorOutputs(g_target_command, dt_sec);
    }
  }
}

void configureHardwarePins() {
  pinMode(Config::kLeftMotorPins.input_a_pin, OUTPUT);
  pinMode(Config::kLeftMotorPins.input_b_pin, OUTPUT);
  pinMode(Config::kRightMotorPins.input_a_pin, OUTPUT);
  pinMode(Config::kRightMotorPins.input_b_pin, OUTPUT);

  pinMode(Config::kLeftEncoderPins.channel_a_pin, INPUT_PULLUP);
  pinMode(Config::kLeftEncoderPins.channel_b_pin, INPUT_PULLUP);
  pinMode(Config::kRightEncoderPins.channel_a_pin, INPUT_PULLUP);
  pinMode(Config::kRightEncoderPins.channel_b_pin, INPUT_PULLUP);

  stopAllMotorOutputs();

  // On many Arduino boards, only some pins support external interrupts.
  // The default pins 2 and 3 work on Arduino Uno, Nano, and Mega.
  attachInterrupt(
      digitalPinToInterrupt(Config::kLeftEncoderPins.channel_a_pin),
      onLeftEncoderAChange,
      CHANGE);
  attachInterrupt(
      digitalPinToInterrupt(Config::kRightEncoderPins.channel_a_pin),
      onRightEncoderAChange,
      CHANGE);
}

void updateSimulatedState(float dt_sec) {
  const float next_left_velocity = stepTowardTarget(
      g_state.left_velocity_rad_s,
      g_target_command.left_velocity_rad_s,
      Config::kSimulationAccelLimitRadS2,
      dt_sec);
  const float next_right_velocity = stepTowardTarget(
      g_state.right_velocity_rad_s,
      g_target_command.right_velocity_rad_s,
      Config::kSimulationAccelLimitRadS2,
      dt_sec);

  g_state.left_position_rad += 0.5f * (g_state.left_velocity_rad_s + next_left_velocity) * dt_sec;
  g_state.right_position_rad += 0.5f * (g_state.right_velocity_rad_s + next_right_velocity) * dt_sec;

  g_state.left_velocity_rad_s = next_left_velocity;
  g_state.right_velocity_rad_s = next_right_velocity;
  g_state.left_ticks = radToTicks(g_state.left_position_rad);
  g_state.right_ticks = radToTicks(g_state.right_position_rad);
}

float stepTowardTarget(float current_value, float target_value, float accel_limit, float dt_sec) {
  const float max_delta = accel_limit * dt_sec;
  float delta = target_value - current_value;

  if (delta > max_delta) {
    delta = max_delta;
  } else if (delta < -max_delta) {
    delta = -max_delta;
  }

  return current_value + delta;
}

long radToTicks(float position_rad) {
  const float revolutions = position_rad / Config::kTwoPi;
  return lroundf(revolutions * Config::kTicksPerRevolution);
}

float ticksToRad(long ticks) {
  return (static_cast<float>(ticks) / static_cast<float>(Config::kTicksPerRevolution)) * Config::kTwoPi;
}

float blendVelocity(float previous_velocity, float measured_velocity) {
  const float alpha = Config::kVelocityLowPassAlpha;
  return ((1.0f - alpha) * previous_velocity) + (alpha * measured_velocity);
}

void publishStateIfDue(unsigned long now_ms) {
  if ((now_ms - g_last_publish_ms) < Config::kStatePublishPeriodMs) {
    return;
  }

  g_last_publish_ms = now_ms;
  publishStatePacket(g_state);

  if (g_debug_stream_enabled) {
    publishDebugPacket();
  }
}

void publishStatePacket(const WheelState& state) {
  Serial.print("STATE,");
  Serial.print(state.left_position_rad, 4);
  Serial.print(",");
  Serial.print(state.right_position_rad, 4);
  Serial.print(",");
  Serial.print(state.left_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print(state.right_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print(state.left_ticks);
  Serial.print(",");
  Serial.println(state.right_ticks);
}

void applyMotorOutputs(const WheelCommand& command, float dt_sec) {
  const int left_signed_pwm = computeClosedLoopPwm(
      command.left_velocity_rad_s,
      g_state.left_velocity_rad_s,
      dt_sec,
      &g_left_pid_state);
  const int right_signed_pwm = computeClosedLoopPwm(
      command.right_velocity_rad_s,
      g_state.right_velocity_rad_s,
      dt_sec,
      &g_right_pid_state);

  driveMotor(
      Config::kLeftMotorPins,
      Config::kInvertLeftMotor ? -left_signed_pwm : left_signed_pwm);
  driveMotor(
      Config::kRightMotorPins,
      Config::kInvertRightMotor ? -right_signed_pwm : right_signed_pwm);
}

void applyEmergencyBrake() {
  g_manual_pwm_mode = false;
  g_manual_left_pwm = 0;
  g_manual_right_pwm = 0;
  resetVelocityControllerState();
  g_target_command.left_velocity_rad_s = 0.0f;
  g_target_command.right_velocity_rad_s = 0.0f;

  if (Config::kUseSimulation) {
    g_state.left_velocity_rad_s = 0.0f;
    g_state.right_velocity_rad_s = 0.0f;
    return;
  }

  stopAllMotorOutputs();
}

void applyCoastStop() {
  g_manual_pwm_mode = false;
  g_manual_left_pwm = 0;
  g_manual_right_pwm = 0;
  resetVelocityControllerState();
  g_target_command.left_velocity_rad_s = 0.0f;
  g_target_command.right_velocity_rad_s = 0.0f;
  stopAllMotorOutputs();
}

void resetTickCounters() {
  noInterrupts();
  g_left_encoder_ticks = 0;
  g_right_encoder_ticks = 0;
  interrupts();

  g_last_left_encoder_ticks = 0;
  g_last_right_encoder_ticks = 0;
  g_state.left_ticks = 0;
  g_state.right_ticks = 0;
  g_state.left_position_rad = 0.0f;
  g_state.right_position_rad = 0.0f;
}

void resetVelocityControllerState() {
  g_left_pid_state.integral_pwm = 0.0f;
  g_left_pid_state.previous_error_rad_s = 0.0f;
  g_left_pid_state.has_previous_error = false;

  g_right_pid_state.integral_pwm = 0.0f;
  g_right_pid_state.previous_error_rad_s = 0.0f;
  g_right_pid_state.has_previous_error = false;
}

void applyManualPwmOutputs() {
  driveMotor(
      Config::kLeftMotorPins,
      Config::kInvertLeftMotor ? -g_manual_left_pwm : g_manual_left_pwm);
  driveMotor(
      Config::kRightMotorPins,
      Config::kInvertRightMotor ? -g_manual_right_pwm : g_manual_right_pwm);
}

void updatePhysicalState(float dt_sec) {
  long left_ticks_snapshot = 0;
  long right_ticks_snapshot = 0;

  noInterrupts();
  left_ticks_snapshot = g_left_encoder_ticks;
  right_ticks_snapshot = g_right_encoder_ticks;
  interrupts();

  const long left_delta_ticks = left_ticks_snapshot - g_last_left_encoder_ticks;
  const long right_delta_ticks = right_ticks_snapshot - g_last_right_encoder_ticks;

  const float left_position_rad = ticksToRad(left_ticks_snapshot);
  const float right_position_rad = ticksToRad(right_ticks_snapshot);
  const float raw_left_velocity_rad_s = ticksToRad(left_delta_ticks) / dt_sec;
  const float raw_right_velocity_rad_s = ticksToRad(right_delta_ticks) / dt_sec;

  g_state.left_ticks = left_ticks_snapshot;
  g_state.right_ticks = right_ticks_snapshot;
  g_state.left_position_rad = left_position_rad;
  g_state.right_position_rad = right_position_rad;
  g_state.left_velocity_rad_s = blendVelocity(g_state.left_velocity_rad_s, raw_left_velocity_rad_s);
  g_state.right_velocity_rad_s = blendVelocity(g_state.right_velocity_rad_s, raw_right_velocity_rad_s);

  g_last_left_encoder_ticks = left_ticks_snapshot;
  g_last_right_encoder_ticks = right_ticks_snapshot;
}

void publishDebugPacket() {
  Serial.print("DEBUG,");
  Serial.print("target_left=");
  Serial.print(g_target_command.left_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print("target_right=");
  Serial.print(g_target_command.right_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print("left_vel=");
  Serial.print(g_state.left_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print("right_vel=");
  Serial.print(g_state.right_velocity_rad_s, 4);
  Serial.print(",");
  Serial.print("left_ticks=");
  Serial.print(g_state.left_ticks);
  Serial.print(",");
  Serial.print("right_ticks=");
  Serial.print(g_state.right_ticks);
  Serial.print(",");
  Serial.print("manual_pwm_mode=");
  Serial.print(g_manual_pwm_mode ? 1 : 0);
  Serial.print(",");
  Serial.print("manual_left_pwm=");
  Serial.print(g_manual_left_pwm);
  Serial.print(",");
  Serial.print("manual_right_pwm=");
  Serial.print(g_manual_right_pwm);
  Serial.print(",");
  Serial.print("kp=");
  Serial.print(g_velocity_kp_pwm_per_rad_s, 4);
  Serial.print(",");
  Serial.print("ki=");
  Serial.print(g_velocity_ki_pwm_per_rad, 4);
  Serial.print(",");
  Serial.print("kd=");
  Serial.print(g_velocity_kd_pwm_per_rad_per_sec, 4);
  Serial.print(",");
  Serial.print("left_i_pwm=");
  Serial.print(g_left_pid_state.integral_pwm, 4);
  Serial.print(",");
  Serial.print("right_i_pwm=");
  Serial.print(g_right_pid_state.integral_pwm, 4);
  Serial.print(",");
  Serial.print("sim=");
  Serial.println(Config::kUseSimulation ? 1 : 0);
}

void publishConfigPacket() {
  Serial.print("CONFIG,");
  Serial.print("ticks_per_rev=");
  Serial.print(Config::kTicksPerRevolution);
  Serial.print(",");
  Serial.print("max_rad_s=");
  Serial.print(Config::kMaxExpectedWheelVelocityRadS, 4);
  Serial.print(",");
  Serial.print("kp_pwm_per_rad_s=");
  Serial.print(g_velocity_kp_pwm_per_rad_s, 4);
  Serial.print(",");
  Serial.print("ki_pwm_per_rad=");
  Serial.print(g_velocity_ki_pwm_per_rad, 4);
  Serial.print(",");
  Serial.print("kd_pwm_per_rad_per_sec=");
  Serial.print(g_velocity_kd_pwm_per_rad_per_sec, 4);
  Serial.print(",");
  Serial.print("left_pins=");
  Serial.print(Config::kLeftMotorPins.input_a_pin);
  Serial.print("/");
  Serial.print(Config::kLeftMotorPins.input_b_pin);
  Serial.print(",");
  Serial.print("right_pins=");
  Serial.print(Config::kRightMotorPins.input_a_pin);
  Serial.print("/");
  Serial.print(Config::kRightMotorPins.input_b_pin);
  Serial.print(",");
  Serial.print("enc_left=");
  Serial.print(Config::kLeftEncoderPins.channel_a_pin);
  Serial.print("/");
  Serial.print(Config::kLeftEncoderPins.channel_b_pin);
  Serial.print(",");
  Serial.print("enc_right=");
  Serial.print(Config::kRightEncoderPins.channel_a_pin);
  Serial.print("/");
  Serial.print(Config::kRightEncoderPins.channel_b_pin);
  Serial.print(",");
  Serial.print("sim=");
  Serial.println(Config::kUseSimulation ? 1 : 0);
}

void publishPidPacket() {
  Serial.print("PID,");
  Serial.print("kp=");
  Serial.print(g_velocity_kp_pwm_per_rad_s, 4);
  Serial.print(",");
  Serial.print("ki=");
  Serial.print(g_velocity_ki_pwm_per_rad, 4);
  Serial.print(",");
  Serial.print("kd=");
  Serial.print(g_velocity_kd_pwm_per_rad_per_sec, 4);
  Serial.print(",");
  Serial.print("integral_limit_pwm=");
  Serial.println(Config::kIntegralClampPwm, 4);
}

int computeClosedLoopPwm(
    float target_velocity_rad_s,
    float measured_velocity_rad_s,
    float dt_sec,
    VelocityPidState* pid_state) {
  if (fabs(target_velocity_rad_s) < 0.01f) {
    pid_state->integral_pwm = 0.0f;
    pid_state->previous_error_rad_s = 0.0f;
    pid_state->has_previous_error = false;
    return 0;
  }

  if (dt_sec <= 0.0f) {
    return 0;
  }

  const float error_rad_s = target_velocity_rad_s - measured_velocity_rad_s;
  const float derivative_rad_s2 =
      pid_state->has_previous_error ? ((error_rad_s - pid_state->previous_error_rad_s) / dt_sec) : 0.0f;
  float candidate_integral_pwm =
      pid_state->integral_pwm + (error_rad_s * dt_sec * g_velocity_ki_pwm_per_rad);
  if (candidate_integral_pwm > Config::kIntegralClampPwm) {
    candidate_integral_pwm = Config::kIntegralClampPwm;
  } else if (candidate_integral_pwm < -Config::kIntegralClampPwm) {
    candidate_integral_pwm = -Config::kIntegralClampPwm;
  }

  const float feedforward_pwm =
      (target_velocity_rad_s / Config::kMaxExpectedWheelVelocityRadS) * static_cast<float>(Config::kPwmMax);
  const float proportional_pwm = error_rad_s * g_velocity_kp_pwm_per_rad_s;
  const float derivative_pwm = derivative_rad_s2 * g_velocity_kd_pwm_per_rad_per_sec;

  float signed_pwm = feedforward_pwm + proportional_pwm + candidate_integral_pwm + derivative_pwm;
  if ((signed_pwm > static_cast<float>(Config::kPwmMax) && error_rad_s > 0.0f) ||
      (signed_pwm < -static_cast<float>(Config::kPwmMax) && error_rad_s < 0.0f)) {
    candidate_integral_pwm = pid_state->integral_pwm;
    signed_pwm = feedforward_pwm + proportional_pwm + candidate_integral_pwm + derivative_pwm;
  }

  if (signed_pwm > static_cast<float>(Config::kPwmMax)) {
    signed_pwm = static_cast<float>(Config::kPwmMax);
  } else if (signed_pwm < -static_cast<float>(Config::kPwmMax)) {
    signed_pwm = -static_cast<float>(Config::kPwmMax);
  }

  pid_state->integral_pwm = candidate_integral_pwm;
  pid_state->previous_error_rad_s = error_rad_s;
  pid_state->has_previous_error = true;

  int pwm = static_cast<int>(lroundf(signed_pwm));
  if (pwm > 0 && pwm < Config::kMinEffectivePwm) {
    pwm = Config::kMinEffectivePwm;
  } else if (pwm < 0 && pwm > -Config::kMinEffectivePwm) {
    pwm = -Config::kMinEffectivePwm;
  }

  return pwm;
}

void driveMotor(const DriverChannelPins& pins, int signed_pwm) {
  const int pwm_magnitude = constrain(abs(signed_pwm), 0, Config::kPwmMax);

  if (pwm_magnitude == 0) {
    analogWrite(pins.input_a_pin, 0);
    analogWrite(pins.input_b_pin, 0);
    return;
  }

  if (signed_pwm > 0) {
    analogWrite(pins.input_a_pin, pwm_magnitude);
    analogWrite(pins.input_b_pin, 0);
  } else {
    analogWrite(pins.input_a_pin, 0);
    analogWrite(pins.input_b_pin, pwm_magnitude);
  }
}

void stopAllMotorOutputs() {
  driveMotor(Config::kLeftMotorPins, 0);
  driveMotor(Config::kRightMotorPins, 0);
}

void onLeftEncoderAChange() {
  const bool channel_a = digitalRead(Config::kLeftEncoderPins.channel_a_pin);
  const bool channel_b = digitalRead(Config::kLeftEncoderPins.channel_b_pin);
  long delta = (channel_a == channel_b) ? 1L : -1L;

  if (Config::kInvertLeftEncoder) {
    delta = -delta;
  }

  g_left_encoder_ticks += delta;
}

void onRightEncoderAChange() {
  const bool channel_a = digitalRead(Config::kRightEncoderPins.channel_a_pin);
  const bool channel_b = digitalRead(Config::kRightEncoderPins.channel_b_pin);
  long delta = (channel_a == channel_b) ? 1L : -1L;

  if (Config::kInvertRightEncoder) {
    delta = -delta;
  }

  g_right_encoder_ticks += delta;
}
