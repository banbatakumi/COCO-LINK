#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <esp_wifi.h>

#include <cmath>
#include <cstring>

#include "config.h"

namespace {

constexpr float PI_F = 3.14159265358979323846F;
constexpr float G_M_S2 = 9.80665F;
constexpr float ENCODER_COUNTS = 4096.0F;
constexpr float VELOCITY_LPF_ALPHA = 0.3F;
// 換算範囲の端に張り付いている間（ADC の頭打ちなどで角度が読めない区間）は角速度を保持する（spec §5.1）
constexpr int16_t ENC_EDGE_RAW = 40;           // 端とみなす幅 [count]（約 1%）
constexpr int16_t ENC_CLIP_MAX_STEP = 10;      // 端でこれ以下しか動かなければ「張り付き」[count/周期]
constexpr float ENC_LEARN_MIN_SPAN_MV = 1000;  // 観測範囲がこれ未満の間は既定の 10〜90% で換算する
constexpr uint32_t ENC_CLIP_HOLD_MS = 300;
constexpr float STOP_W_EPS = 0.05F;
constexpr float DEFAULT_BATTERY_V = 4.8F;
constexpr size_t MAX_DATAGRAM = 1400;
constexpr uint32_t FAULT_RECOVERY_HOLD_MS = 1000;
// エンコーダ固着検出（spec §5.3）: 大きな duty を出しているのに車輪が回っていないと判定する条件
constexpr float STALL_DUTY = 0.6F;
constexpr float STALL_OMEGA = 0.5F;       // [rad/s] これ未満を「回っていない」とみなす
constexpr float STALL_CLEAR_OMEGA = 1.0F; // [rad/s] これを超えたら固着解除
constexpr uint32_t STALL_HOLD_MS = 500;

struct Params {
  float robot_id = 1;
  float wheel_radius = 0.021F;
  float tread = 0.090F;
  float max_v = 0.40F;
  float max_w = 4.0F;
  float accel_limit = 2.0F;
  float kp = 0.02F;
  float ki = 0.4F;
  float kff = 0.04F;
  float tau_ff = 0.06F;
  float u_deadzone = 0.10F;
  float watchdog_ms = 300;
  float telemetry_hz = 50;
  float batt_nominal_v = DEFAULT_BATTERY_V;
  float batt_low_v = 4.2F;
  float batt_div_ratio = 2.0F;
  float motor_dir_l = 1;
  float motor_dir_r = 1;
  float enc_dir_l = 1;
  float enc_dir_r = 1;
  float wheel_fb = 1;  // 1: エンコーダで PI フィードバック, 0: フィードフォワードのみ（開ループ）
};

enum class RobotState { BOOT, IDLE, RUNNING, ESTOP, LOW_BATT, FAULT };
enum class ControlMode { NONE, VELOCITY, WHEEL };

struct ImuData {
  float ax = 0;
  float ay = 0;
  float az = 0;
  float gx = 0;
  float gy = 0;
  float gz = 0;
};

struct EncoderData {
  float theta = 0;
  float omega = 0;
  float filtered_omega = 0;
  int32_t count = 0;
  int16_t prev_raw = -1;
  bool fault = false;
  float min_mv = 0;  // 観測した電圧の最小・最大（min_mv > max_mv は未観測）
  float max_mv = -1;
  bool clipped = false;           // 換算範囲の端で値が動いていない
  uint32_t clip_since_ms = 0;     // clipped になった時刻（0 = 張り付いていない）
};

struct WheelController {
  float integral = 0;
  float ref_filtered = 0;
  uint32_t stall_since_ms = 0;  // 固着条件が成立し始めた時刻（0 = 不成立）
  bool stalled = false;         // エンコーダ固着と判定済み（ラッチ）
};

struct Note {
  float frequency;
  uint16_t duration_ms;
};

struct ParameterRange {
  const char* key;
  float Params::*member;
  float low;
  float high;
};

constexpr ParameterRange PARAMETER_RANGES[] = {
    {"robot_id", &Params::robot_id, 0, 29},
    {"wheel_radius", &Params::wheel_radius, 0.005F, 0.2F},
    {"tread", &Params::tread, 0.02F, 0.5F},
    {"max_v", &Params::max_v, 0, 2},
    {"max_w", &Params::max_w, 0, 20},
    {"accel_limit", &Params::accel_limit, 0.05F, 20},
    {"kp", &Params::kp, 0, 1},
    {"ki", &Params::ki, 0, 20},
    {"kff", &Params::kff, 0, 1},
    {"tau_ff", &Params::tau_ff, 0, 0.5F},
    {"u_deadzone", &Params::u_deadzone, 0, 0.6F},
    {"watchdog_ms", &Params::watchdog_ms, 50, 5000},
    {"telemetry_hz", &Params::telemetry_hz, 1, 100},
    {"batt_nominal_v", &Params::batt_nominal_v, 2, 12},
    {"batt_low_v", &Params::batt_low_v, 2, 12},
    {"batt_div_ratio", &Params::batt_div_ratio, 1, 10},
    {"motor_dir_l", &Params::motor_dir_l, -1, 1},
    {"motor_dir_r", &Params::motor_dir_r, -1, 1},
    {"enc_dir_l", &Params::enc_dir_l, -1, 1},
    {"enc_dir_r", &Params::enc_dir_r, -1, 1},
    {"wheel_fb", &Params::wheel_fb, 0, 1},
};

Preferences preferences;
WiFiUDP udp;
Params params;
RobotState state = RobotState::BOOT;
ControlMode control_mode = ControlMode::NONE;
EncoderData encoders[2];
WheelController wheel_controllers[2];
ImuData imu_data;
bool imu_fault = true;
bool motor_fault = false;
float wheel_target[2] = {0, 0};
float cmd_vx = 0;
float cmd_wz = 0;
float cmd_duty[2] = {0, 0};
float applied[2] = {0, 0};
float battery_voltage = 0;
uint32_t last_command_ms = 0;
uint32_t last_hello_ms = 0;
float telemetry_acc_s = 0;  // 前回の telemetry からの経過（制御周期で積算）
uint32_t last_control_us = 0;
uint32_t last_sensor_time_ms = 0;
uint32_t fault_recovery_since_ms = 0;
uint32_t next_control_us = 0;
uint32_t tx_seq = 0;
uint32_t rx_count = 0;
uint32_t loop_dt_us = config::CONTROL_PERIOD_US;
uint32_t last_wifi_attempt_ms = 0;
uint32_t wifi_associated_ms = 0;
bool wifi_online = false;      // IP 取得済み
bool wifi_associated = false;  // AP 接続済み・IP 待ち
bool dhcp_warned = false;
bool operator_known = false;
IPAddress operator_ip;
uint16_t operator_port = config::OPERATOR_PORT;
// 古い走行指令の破棄（spec §7）: 最後に受理した走行指令の送信元と seq
IPAddress command_src_ip;
uint16_t command_src_port = 0;
uint32_t command_seq = 0;
bool command_seq_valid = false;
String wifi_ssid;
String wifi_password;
String operator_host = "255.255.255.255";
String static_ip;  // 空なら DHCP
String static_gateway;
String static_mask;
String serial_line;

constexpr uint8_t PWM_CHANNEL_BUZZER = 0;
constexpr uint8_t PWM_CHANNEL_LEFT_A = 1;
constexpr uint8_t PWM_CHANNEL_LEFT_B = 2;
constexpr uint8_t PWM_CHANNEL_RIGHT_A = 3;
constexpr uint8_t PWM_CHANNEL_RIGHT_B = 4;

Note melody[3];
uint8_t melody_count = 0;
uint8_t melody_index = 0;
uint32_t note_deadline_ms = 0;
uint32_t single_tone_deadline_ms = 0;
bool single_tone_active = false;

float clampf(float value, float low, float high) {
  return value < low ? low : (value > high ? high : value);
}

uint32_t robotId() {
  return static_cast<uint32_t>(params.robot_id);
}

const char* stateName() {
  switch (state) {
    case RobotState::BOOT: return "BOOT";
    case RobotState::IDLE: return "IDLE";
    case RobotState::RUNNING: return "RUNNING";
    case RobotState::ESTOP: return "ESTOP";
    case RobotState::LOW_BATT: return "LOW_BATT";
    case RobotState::FAULT: return "FAULT";
  }
  return "FAULT";
}

bool stateIs(RobotState candidate) {
  return state == candidate;
}

void loadParams() {
  for (const auto& range : PARAMETER_RANGES) {
    params.*(range.member) = preferences.getFloat(range.key, params.*(range.member));
  }
  params.motor_dir_l = params.motor_dir_l < 0 ? -1 : 1;
  params.motor_dir_r = params.motor_dir_r < 0 ? -1 : 1;
  params.enc_dir_l = params.enc_dir_l < 0 ? -1 : 1;
  params.enc_dir_r = params.enc_dir_r < 0 ? -1 : 1;
  params.wheel_fb = params.wheel_fb < 0.5F ? 0 : 1;
}

bool setParam(const char* key, float value) {
  if (!std::isfinite(value)) return false;
  for (const auto& range : PARAMETER_RANGES) {
    if (strcmp(key, range.key) != 0) continue;
    value = clampf(value, range.low, range.high);
    if (strcmp(key, "motor_dir_l") == 0 || strcmp(key, "motor_dir_r") == 0 ||
        strcmp(key, "enc_dir_l") == 0 || strcmp(key, "enc_dir_r") == 0) {
      value = value < 0 ? -1 : 1;
    }
    params.*(range.member) = value;
    preferences.putFloat(key, value);
    return true;
  }
  return false;
}

void envelope(JsonObject root, const char* type, const char* source) {
  root["v"] = 1;
  root["type"] = type;
  root["src"] = source;
  root["seq"] = tx_seq++;
  root["t_ms"] = millis();
}

bool sendDocument(JsonDocument& doc, const IPAddress& ip, uint16_t port) {
  if (WiFi.status() != WL_CONNECTED || !udp.beginPacket(ip, port)) return false;
  const size_t written = serializeJson(doc, udp);
  const bool sent = udp.endPacket() == 1;
  return sent && written > 0;
}

bool sendDocument(JsonDocument& doc, const String& host, uint16_t port) {
  IPAddress ip;
  if (!ip.fromString(host)) return false;
  return sendDocument(doc, ip, port);
}

uint8_t pwmChannel(uint8_t pin) {
  if (pin == config::PIN_BUZZER) return PWM_CHANNEL_BUZZER;
  if (pin == config::PIN_MOTOR_LEFT_A) return PWM_CHANNEL_LEFT_A;
  if (pin == config::PIN_MOTOR_LEFT_B) return PWM_CHANNEL_LEFT_B;
  if (pin == config::PIN_MOTOR_RIGHT_A) return PWM_CHANNEL_RIGHT_A;
  return PWM_CHANNEL_RIGHT_B;
}

bool attachPwm(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(pin, config::PWM_FREQUENCY_HZ, config::PWM_RESOLUTION_BITS);
#else
  const uint8_t channel = pwmChannel(pin);
  if (ledcSetup(channel, config::PWM_FREQUENCY_HZ, config::PWM_RESOLUTION_BITS) == 0) return false;
  ledcAttachPin(pin, channel);
  return true;
#endif
}

void writePwm(uint8_t pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pwmChannel(pin), duty);
#endif
}

void writeBuzzerTone(uint32_t frequency) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(config::PIN_BUZZER, frequency);
#else
  ledcWriteTone(PWM_CHANNEL_BUZZER, frequency);
#endif
}

void sendLog(const char* level, const char* message) {
  if (!operator_known) return;
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  envelope(root, "log", ("robot:" + String(robotId())).c_str());
  root["level"] = level;
  root["msg"] = message;
  sendDocument(doc, operator_ip, operator_port);
}

void sendParams() {
  if (!operator_known) return;
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  envelope(root, "params", ("robot:" + String(robotId())).c_str());
  JsonObject values = root["values"].to<JsonObject>();
  for (const auto& range : PARAMETER_RANGES) {
    values[range.key] = params.*(range.member);
  }
  sendDocument(doc, operator_ip, operator_port);
}

void sendPong(uint32_t nonce) {
  if (!operator_known) return;
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  envelope(root, "pong", ("robot:" + String(robotId())).c_str());
  root["nonce"] = nonce;
  sendDocument(doc, operator_ip, operator_port);
}

void setMotorPwm(uint8_t pin_a, uint8_t pin_b, float duty) {
  duty = clampf(duty, -1, 1);
  const uint32_t value = static_cast<uint32_t>(fabsf(duty) * config::PWM_MAX);
  writePwm(pin_a, duty > 0 ? value : 0);
  writePwm(pin_b, duty < 0 ? value : 0);
}

void applyMotors(float left, float right) {
  applied[0] = clampf(left, -1, 1);
  applied[1] = clampf(right, -1, 1);
  setMotorPwm(config::PIN_MOTOR_LEFT_A, config::PIN_MOTOR_LEFT_B,
              applied[0] * params.motor_dir_l);
  setMotorPwm(config::PIN_MOTOR_RIGHT_A, config::PIN_MOTOR_RIGHT_B,
              applied[1] * params.motor_dir_r);
}

void resetMotion() {
  control_mode = ControlMode::NONE;
  cmd_vx = 0;
  cmd_wz = 0;
  cmd_duty[0] = 0;
  cmd_duty[1] = 0;
  wheel_target[0] = 0;
  wheel_target[1] = 0;
  for (auto& controller : wheel_controllers) {
    const bool stalled = controller.stalled;  // 固着判定は停止しても保持する
    controller = {};
    controller.stalled = stalled;
  }
  applyMotors(0, 0);
}

void stopBuzzer() {
  writeBuzzerTone(0);
  melody_count = 0;
  melody_index = 0;
  single_tone_active = false;
}

void playTone(float frequency, uint32_t duration_ms) {
  melody_count = 0;
  if (frequency <= 0) {
    stopBuzzer();
    return;
  }
  single_tone_active = duration_ms > 0;
  single_tone_deadline_ms = millis() + duration_ms;
  writeBuzzerTone(static_cast<uint32_t>(frequency));
  writePwm(config::PIN_BUZZER, 512);
}

void playMelody(const char* name) {
  static const Note startup[] = {{523.3F, 100}, {659.3F, 100}, {784.0F, 150}};
  static const Note ok[] = {{784.0F, 80}, {1046.5F, 120}};
  static const Note error[] = {{261.6F, 200}, {0, 50}, {261.6F, 200}};
  static const Note chime[] = {{659.3F, 150}, {523.3F, 300}};
  const Note* source = nullptr;
  uint8_t count = 0;
  if (strcmp(name, "startup") == 0) { source = startup; count = 3; }
  else if (strcmp(name, "ok") == 0) { source = ok; count = 2; }
  else if (strcmp(name, "error") == 0) { source = error; count = 3; }
  else if (strcmp(name, "chime") == 0) { source = chime; count = 2; }
  else return;
  memcpy(melody, source, count * sizeof(Note));
  melody_count = count;
  melody_index = 0;
  single_tone_active = false;
  note_deadline_ms = millis();
}

void updateBuzzer(uint32_t now_ms) {
  if (single_tone_active && static_cast<int32_t>(now_ms - single_tone_deadline_ms) >= 0) {
    stopBuzzer();
    return;
  }
  if (melody_count == 0 || static_cast<int32_t>(now_ms - note_deadline_ms) < 0) return;
  if (melody_index >= melody_count) {
    stopBuzzer();
    return;
  }
  const Note note = melody[melody_index++];
  if (note.frequency <= 0) {
    writeBuzzerTone(0);
  } else {
    writeBuzzerTone(static_cast<uint32_t>(note.frequency));
    writePwm(config::PIN_BUZZER, 512);
  }
  note_deadline_ms = now_ms + note.duration_ms;
}

bool writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(config::MPU6050_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initializeImu() {
  bool ok = writeMpuRegister(0x6B, 0x00);  // PWR_MGMT_1: wake
  ok &= writeMpuRegister(0x1A, 0x03);      // DLPF: 42 Hz
  ok &= writeMpuRegister(0x19, 9);         // sample rate: 100 Hz
  ok &= writeMpuRegister(0x1B, 0x08);      // gyro: +/-500 dps
  ok &= writeMpuRegister(0x1C, 0x08);      // accel: +/-4 g
  return ok;
}

bool readImu() {
  Wire.beginTransmission(config::MPU6050_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(static_cast<uint8_t>(config::MPU6050_ADDRESS), static_cast<uint8_t>(14)) != 14) {
    return false;
  }
  int16_t raw[7];
  for (auto& value : raw) {
    value = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  }
  // センサ基板のX/Y/Z軸がロボット前/左/上に合う向きで取り付ける。
  imu_data.ax = raw[0] * (G_M_S2 / 8192.0F);
  imu_data.ay = raw[1] * (G_M_S2 / 8192.0F);
  imu_data.az = raw[2] * (G_M_S2 / 8192.0F);
  imu_data.gx = raw[4] * (PI_F / (180.0F * 65.5F));
  imu_data.gy = raw[5] * (PI_F / (180.0F * 65.5F));
  imu_data.gz = raw[6] * (PI_F / (180.0F * 65.5F));
  return true;
}

bool readEncoder(EncoderData& encoder, uint8_t pin, float direction) {
  const uint16_t millivolts = analogReadMilliVolts(pin);
  if (millivolts < 100 || millivolts > config::AS5600_SUPPLY_MV - 100) {
    encoder.fault = true;
    return false;
  }
  encoder.fault = false;
  // 換算範囲の自動学習: 観測した電圧の最小〜最大を 0〜4095 に割り当てる（0〜100% 出力設定や ADC の頭打ちに追従）。
  // 1 回転して観測範囲が十分広がるまでは既定の 10〜90% を使う
  if (encoder.min_mv > encoder.max_mv) {
    encoder.min_mv = encoder.max_mv = millivolts;
  } else {
    encoder.min_mv = fminf(encoder.min_mv, millivolts);
    encoder.max_mv = fmaxf(encoder.max_mv, millivolts);
  }
  float lo = config::AS5600_SUPPLY_MV * config::AS5600_MIN_RATIO;
  float hi = config::AS5600_SUPPLY_MV * config::AS5600_MAX_RATIO;
  if (encoder.max_mv - encoder.min_mv >= ENC_LEARN_MIN_SPAN_MV) {
    lo = encoder.min_mv;
    hi = encoder.max_mv;
  }
  const float scaled = clampf((millivolts - lo) / (hi - lo), 0, 1);
  const int16_t raw = static_cast<int16_t>(lroundf(scaled * (ENCODER_COUNTS - 1)));
  const bool at_edge = raw <= ENC_EDGE_RAW || raw >= static_cast<int16_t>(ENCODER_COUNTS) - 1 - ENC_EDGE_RAW;
  encoder.clipped = encoder.prev_raw >= 0 && at_edge && abs(raw - encoder.prev_raw) <= ENC_CLIP_MAX_STEP;
  if (encoder.prev_raw >= 0) {
    int16_t delta = raw - encoder.prev_raw;
    if (delta > 2047) delta -= 4096;
    if (delta < -2048) delta += 4096;
    encoder.count += delta;
  }
  encoder.prev_raw = raw;
  encoder.theta = direction * encoder.count * (2.0F * PI_F / ENCODER_COUNTS);
  return true;
}

void updateEncoders(float dt) {
  const float previous_theta[2] = {encoders[0].theta, encoders[1].theta};
  readEncoder(encoders[0], config::PIN_ENC_LEFT, params.enc_dir_l);
  readEncoder(encoders[1], config::PIN_ENC_RIGHT, params.enc_dir_r);
  const uint32_t now = millis();
  for (size_t i = 0; i < 2; ++i) {
    EncoderData& encoder = encoders[i];
    if (!encoder.clipped) {
      encoder.clip_since_ms = 0;
    } else if (encoder.clip_since_ms == 0) {
      encoder.clip_since_ms = now == 0 ? 1 : now;
    }
    if (encoder.clip_since_ms != 0 && static_cast<uint32_t>(now - encoder.clip_since_ms) < ENC_CLIP_HOLD_MS) {
      continue;  // 角度が読めない区間: 直前の角速度を保持（0 に落とすと PI が誤って加速する）
    }
    const float raw_velocity = dt > 0 ? (encoders[i].theta - previous_theta[i]) / dt : 0;
    encoders[i].filtered_omega += VELOCITY_LPF_ALPHA * (raw_velocity - encoders[i].filtered_omega);
    encoders[i].omega = encoders[i].filtered_omega;
  }
}

bool feedbackEnabled() {
  return params.wheel_fb >= 0.5F && !wheel_controllers[0].stalled && !wheel_controllers[1].stalled;
}

// 指令の種類が変わるとき、加速度制限後の目標と PI を「いまの推定角速度」で初期化する（spec §5.3）。
// cmd_wheel の間は目標と PI が更新されないので、初期化しないと cmd_vel/stop/ウォッチドッグへ
// 切り替えた直後に古い目標速度からランプが始まり、止まるはずが急発進する。
// 開ループ（wheel_fb=0 または固着中）では推定角速度を信用できないので 0 から始める。
void switchControlMode(ControlMode mode) {
  if (mode == control_mode) return;
  control_mode = mode;
  const bool feedback = feedbackEnabled();
  for (size_t i = 0; i < 2; ++i) {
    const float omega = feedback ? encoders[i].omega : 0;
    wheel_target[i] = omega;
    wheel_controllers[i].integral = 0;
    wheel_controllers[i].ref_filtered = omega;
    wheel_controllers[i].stall_since_ms = 0;
  }
}

// 大きな duty なのに角速度がほぼ 0 の状態が続いたらエンコーダ固着と判定する（spec §5.3）。
void updateStallDetection(size_t index, float output) {
  auto& controller = wheel_controllers[index];
  const float measured = fabsf(encoders[index].omega);
  if (controller.stalled) {
    if (measured > STALL_CLEAR_OMEGA) {
      controller.stalled = false;
      controller.stall_since_ms = 0;
    }
    return;
  }
  if (params.wheel_fb < 0.5F || fabsf(output) < STALL_DUTY || measured >= STALL_OMEGA) {
    controller.stall_since_ms = 0;
    return;
  }
  const uint32_t now = millis();
  if (controller.stall_since_ms == 0) {
    controller.stall_since_ms = now == 0 ? 1 : now;
  } else if (static_cast<uint32_t>(now - controller.stall_since_ms) >= STALL_HOLD_MS) {
    controller.stalled = true;
  }
}

float updateWheelController(size_t index, float target, float dt, float target_accel) {
  auto& controller = wheel_controllers[index];
  const bool feedback = feedbackEnabled();
  const float measured = feedback ? encoders[index].omega : 0;
  controller.ref_filtered += VELOCITY_LPF_ALPHA * (target - controller.ref_filtered);
  if (fabsf(target) < STOP_W_EPS && fabsf(measured) < 0.2F) {
    controller.integral = 0;
    controller.ref_filtered = 0;
    controller.stall_since_ms = 0;
    return 0;
  }
  const float feed_forward = params.kff * (target + params.tau_ff * target_accel);
  const float deadzone = fabsf(target) >= STOP_W_EPS ? copysignf(params.u_deadzone, target) : 0;
  if (!feedback) {
    // 開ループ: モデルの逆系だけで duty を決める。エンコーダが無くても指令に比例した速度で走る
    controller.integral = 0;
    const float output = clampf(feed_forward + deadzone, -1, 1);
    updateStallDetection(index, output);
    return output;
  }
  const float error = controller.ref_filtered - measured;
  const float unconstrained = feed_forward + deadzone + params.kp * error + controller.integral;
  const float output = clampf(unconstrained, -1, 1);
  if (fabsf(output) < 1 || ((output > 0) != (error > 0))) {
    controller.integral += params.ki * error * dt;
  }
  updateStallDetection(index, output);
  return output;
}

bool encoderFaultBlocksMotion() {
  return params.wheel_fb >= 0.5F && (encoders[0].fault || encoders[1].fault);
}

void updateState() {
  if (state == RobotState::BOOT) {
    state = (motor_fault || encoderFaultBlocksMotion())
                ? RobotState::FAULT
                : RobotState::IDLE;
    return;
  }
  if (state == RobotState::FAULT) {
    const bool required_hardware_healthy = !motor_fault && !encoderFaultBlocksMotion();
    if (!required_hardware_healthy) {
      fault_recovery_since_ms = 0;
    } else if (fault_recovery_since_ms == 0) {
      fault_recovery_since_ms = millis();
    } else if (static_cast<uint32_t>(millis() - fault_recovery_since_ms) >=
               FAULT_RECOVERY_HOLD_MS) {
      resetMotion();
      state = RobotState::IDLE;
      fault_recovery_since_ms = 0;
    }
    return;
  }
  if (state == RobotState::RUNNING &&
      static_cast<uint32_t>(millis() - last_command_ms) > static_cast<uint32_t>(params.watchdog_ms)) {
    state = RobotState::IDLE;
    switchControlMode(ControlMode::VELOCITY);
    cmd_vx = 0;
    cmd_wz = 0;
  }
  if ((state == RobotState::IDLE || state == RobotState::RUNNING) && encoderFaultBlocksMotion()) {
    state = RobotState::FAULT;
    resetMotion();
    return;
  }
  // No battery divider pin was assigned. Never invent a battery reading or enter LOW_BATT.
}

void velocityControl(float dt, float& left, float& right) {
  const float vx = clampf(cmd_vx, -params.max_v, params.max_v);
  const float wz = clampf(cmd_wz, -params.max_w, params.max_w);
  float target[2] = {
      (vx - wz * params.tread / 2.0F) / params.wheel_radius,
      (vx + wz * params.tread / 2.0F) / params.wheel_radius,
  };
  const float max_wheel = params.max_v / params.wheel_radius;
  const float largest = fmaxf(fabsf(target[0]), fabsf(target[1]));
  if (largest > max_wheel && largest > 0) {
    const float ratio = max_wheel / largest;
    target[0] *= ratio;
    target[1] *= ratio;
  }
  const float max_step = params.accel_limit / params.wheel_radius * dt;
  float output[2];
  for (size_t i = 0; i < 2; ++i) {
    const float step = clampf(target[i] - wheel_target[i], -max_step, max_step);
    wheel_target[i] += step;
    output[i] = updateWheelController(i, wheel_target[i], dt, dt > 0 ? step / dt : 0);
  }
  left = output[0];
  right = output[1];
}

void controlTick(uint32_t now_us) {
  const uint32_t elapsed_us = now_us - last_control_us;
  last_control_us = now_us;
  last_sensor_time_ms = millis();
  loop_dt_us = elapsed_us;
  const float dt = elapsed_us / 1000000.0F;
  updateEncoders(dt);
  imu_fault = !readImu();
  updateState();

  if (state == RobotState::RUNNING && control_mode == ControlMode::WHEEL) {
    applyMotors(cmd_duty[0], cmd_duty[1]);
  } else if (state == RobotState::IDLE || state == RobotState::RUNNING) {
    float left = 0;
    float right = 0;
    velocityControl(dt, left, right);
    applyMotors(left, right);
  } else {
    applyMotors(0, 0);
  }
}

void appendFaults(JsonArray faults) {
  if (motor_fault) faults.add("motor");
  if (encoders[0].fault) faults.add("enc_l");
  if (encoders[1].fault) faults.add("enc_r");
  if (wheel_controllers[0].stalled) faults.add("enc_l_stall");
  if (wheel_controllers[1].stalled) faults.add("enc_r_stall");
  if (imu_fault) faults.add("imu");
}

void sendHello() {
  if (WiFi.status() != WL_CONNECTED) return;
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  envelope(root, "hello", ("robot:" + String(robotId())).c_str());
  root["robot_id"] = robotId();
  root["fw"] = config::FIRMWARE_VERSION;
  root["mac"] = WiFi.macAddress();
  JsonArray caps = root["caps"].to<JsonArray>();
  caps.add("buzzer");
  caps.add("imu");
  caps.add("enc");
  sendDocument(doc, operator_host, config::OPERATOR_PORT);
}

void sendTelemetry(uint32_t sensor_time_ms) {
  if (!operator_known) return;
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  envelope(root, "telemetry", ("robot:" + String(robotId())).c_str());
  root["t_ms"] = sensor_time_ms;
  root["robot_id"] = robotId();
  root["state"] = stateName();
  appendFaults(root["faults"].to<JsonArray>());
  root["batt_v"] = battery_voltage;
  root["us_front_m"] = nullptr;
  root["us_rear_m"] = nullptr;
  JsonObject imu = root["imu"].to<JsonObject>();
  imu["ax"] = imu_data.ax;
  imu["ay"] = imu_data.ay;
  imu["az"] = imu_data.az;
  imu["gx"] = imu_data.gx;
  imu["gy"] = imu_data.gy;
  imu["gz"] = imu_data.gz;
  JsonObject enc = root["enc"].to<JsonObject>();
  enc["left_rad"] = encoders[0].theta;
  enc["right_rad"] = encoders[1].theta;
  enc["wl"] = encoders[0].omega;
  enc["wr"] = encoders[1].omega;
  JsonObject duty = root["applied"].to<JsonObject>();
  duty["left"] = applied[0];
  duty["right"] = applied[1];
  root["rssi"] = WiFi.RSSI();
  root["loop_dt_us"] = loop_dt_us;
  root["rx_count"] = rx_count;
  if (measureJson(doc) <= MAX_DATAGRAM) sendDocument(doc, operator_ip, operator_port);
}

void handleBuzzer(JsonObjectConst root) {
  if (state == RobotState::LOW_BATT || state == RobotState::FAULT) return;
  const char* melody_name = root["melody"] | "";
  if (melody_name[0] != '\0') {
    playMelody(melody_name);
  } else {
    playTone(root["freq_hz"] | 0.0F, root["dur_ms"] | 0U);
  }
}

// 走行指令が、すでに受理したものより古い（または重複）なら true（spec §7）。
// 送信元が変わったとき（operator 再起動で seq が 0 に戻る）とウォッチドッグ時間以上空いたときは受理する。
bool isStaleCommand(uint32_t seq, const IPAddress& from_ip, uint16_t from_port) {
  if (!command_seq_valid || from_ip != command_src_ip || from_port != command_src_port) return false;
  if (static_cast<uint32_t>(millis() - last_command_ms) > static_cast<uint32_t>(params.watchdog_ms)) {
    return false;
  }
  return static_cast<int32_t>(seq - command_seq) <= 0;  // uint32 の巻き戻りを考慮
}

void handleMessage(JsonDocument& doc, const IPAddress& from_ip, uint16_t from_port) {
  if ((doc["v"] | 0) != 1 || !doc["type"].is<const char*>()) return;
  const char* type = doc["type"];
  const bool recognized =
      strcmp(type, "cmd_vel") == 0 || strcmp(type, "cmd_wheel") == 0 ||
      strcmp(type, "stop") == 0 || strcmp(type, "estop") == 0 ||
      strcmp(type, "clear_estop") == 0 || strcmp(type, "ping") == 0 ||
      strcmp(type, "get_params") == 0 || strcmp(type, "set_param") == 0 ||
      strcmp(type, "buzzer") == 0;
  if (!recognized) return;
  if (strcmp(type, "cmd_vel") == 0 &&
      (!doc["vx"].is<float>() || !doc["wz"].is<float>() ||
       !std::isfinite(doc["vx"].as<float>()) || !std::isfinite(doc["wz"].as<float>()))) return;
  if (strcmp(type, "cmd_wheel") == 0 &&
      (!doc["left"].is<float>() || !doc["right"].is<float>() ||
       !std::isfinite(doc["left"].as<float>()) || !std::isfinite(doc["right"].as<float>()))) return;
  if (strcmp(type, "set_param") == 0 &&
      (!doc["key"].is<const char*>() || !doc["value"].is<float>() ||
       !std::isfinite(doc["value"].as<float>()))) return;
  operator_ip = from_ip;
  operator_port = from_port;
  operator_known = true;
  ++rx_count;

  if (strcmp(type, "ping") == 0) {
    sendPong(doc["nonce"] | 0U);
  } else if (strcmp(type, "get_params") == 0) {
    sendParams();
  } else if (strcmp(type, "estop") == 0) {
    state = RobotState::ESTOP;
    resetMotion();
  } else if (strcmp(type, "clear_estop") == 0) {
    if (state == RobotState::ESTOP) state = RobotState::IDLE;
  } else if (strcmp(type, "set_param") == 0) {
    if (state == RobotState::IDLE || state == RobotState::RUNNING || state == RobotState::FAULT) {
      const char* key = doc["key"] | "";
      if (!setParam(key, doc["value"] | NAN)) sendLog("warn", "unknown or invalid parameter");
    }
    sendParams();
  } else if (strcmp(type, "buzzer") == 0) {
    handleBuzzer(doc.as<JsonObjectConst>());
  } else {  // stop / cmd_vel / cmd_wheel
    const bool has_seq = doc["seq"].is<uint32_t>();
    const uint32_t seq = doc["seq"] | 0U;
    if (has_seq && isStaleCommand(seq, from_ip, from_port)) return;
    if (has_seq) {
      command_src_ip = from_ip;
      command_src_port = from_port;
      command_seq = seq;
      command_seq_valid = true;
    }
    if (state != RobotState::IDLE && state != RobotState::RUNNING) return;
    if (strcmp(type, "stop") == 0) {
      switchControlMode(ControlMode::VELOCITY);
      cmd_vx = 0;
      cmd_wz = 0;
      last_command_ms = millis();
      state = RobotState::IDLE;
    } else if (strcmp(type, "cmd_vel") == 0) {
      switchControlMode(ControlMode::VELOCITY);
      cmd_vx = doc["vx"] | 0.0F;
      cmd_wz = doc["wz"] | 0.0F;
      last_command_ms = millis();
      state = RobotState::RUNNING;
    } else if (strcmp(type, "cmd_wheel") == 0) {
      switchControlMode(ControlMode::WHEEL);
      cmd_duty[0] = clampf(doc["left"] | 0.0F, -1, 1);
      cmd_duty[1] = clampf(doc["right"] | 0.0F, -1, 1);
      last_command_ms = millis();
      state = RobotState::RUNNING;
    }
  }
}

// 1 パケットを読んで処理する。読むものが無ければ false。
bool receiveOnePacket() {
  const int packet_size = udp.parsePacket();
  if (packet_size <= 0) return false;
  if (packet_size > static_cast<int>(MAX_DATAGRAM)) {
    while (udp.available()) udp.read();
    return true;
  }
  char buffer[MAX_DATAGRAM + 1];
  const int bytes_read = udp.read(buffer, packet_size);
  if (bytes_read <= 0) return true;
  buffer[bytes_read] = '\0';
  JsonDocument doc;
  if (deserializeJson(doc, buffer, bytes_read)) return true;
  handleMessage(doc, udp.remoteIP(), udp.remotePort());
  return true;
}

// Wi-Fi が一瞬詰まった後にまとめて届いたパケットを 1 周で処理し切る（spec §7）。
// 古い走行指令は isStaleCommand() で捨てるので、最新の指令がすぐ反映される。
void receiveUdp() {
  for (int i = 0; i < config::MAX_PACKETS_PER_LOOP && receiveOnePacket(); ++i) {
  }
}

// 固定IP設定（ip_addr が空なら DHCP）を解釈する。
bool parseStaticIp(IPAddress& ip, IPAddress& gateway, IPAddress& mask) {
  return ip.fromString(static_ip) && gateway.fromString(static_gateway) &&
         mask.fromString(static_mask);
}

// 次の updateWifi() ですぐ接続を開始させる。
void requestWifiRestart() {
  last_wifi_attempt_ms = millis() - config::WIFI_RETRY_MS;
  wifi_associated = false;
}

void startWifi(uint32_t now_ms) {
  last_wifi_attempt_ms = now_ms;
  IPAddress ip;
  IPAddress gateway;
  IPAddress mask;
  if (!static_ip.isEmpty()) {
    if (!parseStaticIp(ip, gateway, mask) || !WiFi.config(ip, gateway, mask)) {
      Serial.println("固定IPの設定に失敗しました。DHCPで接続します。");
    }
  }
  WiFi.begin(wifi_ssid.c_str(), wifi_password.c_str());
  Serial.printf("Wi-Fi接続を開始: SSID=%s IP=%s\n", wifi_ssid.c_str(),
                static_ip.isEmpty() ? "DHCP" : static_ip.c_str());
}

// AP に接続済み（IP 未取得を含む）か。WiFi.status() は IP 取得まで WL_CONNECTED にならない。
bool wifiAssociated() {
  wifi_ap_record_t ap_info;
  return esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK;
}

void updateWifi(uint32_t now_ms) {
  if (wifi_ssid.isEmpty()) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifi_online) {
      Serial.printf("Wi-Fi接続: %s\n", WiFi.localIP().toString().c_str());
      wifi_online = true;
      // 省電力（モデムスリープ）は受信を DTIM 間隔（100 ms 単位）まで遅らせるので、接続後にも明示的に切る。
      // setSleep(false) は begin() 前の設定で、再接続後に効いているかをここで確かめる。
      esp_wifi_set_ps(WIFI_PS_NONE);
      wifi_ps_type_t ps_type = WIFI_PS_MIN_MODEM;
      esp_wifi_get_ps(&ps_type);
      Serial.printf("Wi-Fi省電力: %s, RSSI %d dBm, ch %d\n", ps_type == WIFI_PS_NONE ? "無効" : "有効(遅延の原因)",
                    WiFi.RSSI(), WiFi.channel());
    }
    return;
  }
  if (wifi_online) {
    Serial.println("Wi-Fiが切断されました。");
    wifi_online = false;
    wifi_associated = false;
  }
  if (wifiAssociated()) {
    // AP 接続済みで DHCP 応答待ち。ここで WiFi.begin() し直すと自分で切断して DHCP が
    // 最初からやり直しになり、応答の遅いネットワークでは永久に IP を取れない。
    if (!wifi_associated) {
      wifi_associated = true;
      wifi_associated_ms = now_ms;
      dhcp_warned = false;
    }
    if (!dhcp_warned && static_cast<uint32_t>(now_ms - wifi_associated_ms) >=
                            config::DHCP_WARN_MS) {
      Serial.println("APに接続済みですがDHCPでIPを取得できません。"
                     "ルータのDHCP空きを確認するか、ip <IPv4> で固定IPを設定してください。");
      dhcp_warned = true;
    }
    return;
  }
  wifi_associated = false;
  if (static_cast<uint32_t>(now_ms - last_wifi_attempt_ms) < config::WIFI_RETRY_MS) return;
  startWifi(now_ms);
}

void printParams() {
  Serial.printf("robot_id=%u ssid=%s host=%s state=%s\n", robotId(),
                wifi_ssid.c_str(), operator_host.c_str(), stateName());
  if (static_ip.isEmpty()) {
    Serial.print("ip=dhcp");
  } else {
    Serial.printf("ip=%s gw=%s mask=%s", static_ip.c_str(), static_gateway.c_str(),
                  static_mask.c_str());
  }
  Serial.printf(" current=%s\n",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str()
                                              : "未接続");
  for (const auto& range : PARAMETER_RANGES) {
    Serial.printf("%s=%.5g\n", range.key, params.*(range.member));
  }
}

void handleSerialLine(String line) {
  line.trim();
  if (line.startsWith("wifi ")) {
    const String args = line.substring(5);
    const int separator = args.indexOf(' ');
    if (separator <= 0 || separator == static_cast<int>(args.length()) - 1) {
      Serial.println("使い方: wifi <SSID> <PASSWORD>");
      return;
    }
    wifi_ssid = args.substring(0, separator);
    wifi_password = args.substring(separator + 1);
    preferences.putString("wifi_ssid", wifi_ssid);
    preferences.putString("wifi_pass", wifi_password);
    WiFi.disconnect();
    requestWifiRestart();
    Serial.println("Wi-Fi設定をNVSに保存しました。");
  } else if (line == "ip dhcp") {
    static_ip = "";
    static_gateway = "";
    static_mask = "";
    preferences.remove("ip_addr");
    preferences.remove("ip_gw");
    preferences.remove("ip_mask");
    WiFi.disconnect();
    WiFi.config(IPAddress(static_cast<uint32_t>(0)), IPAddress(static_cast<uint32_t>(0)),
                IPAddress(static_cast<uint32_t>(0)));  // 0.0.0.0 で DHCP クライアント再開
    requestWifiRestart();
    Serial.println("DHCPに戻しました。");
  } else if (line.startsWith("ip ")) {
    // ip <IPv4> [gateway] [mask]。gateway 省略時は同じサブネットの .1、mask 省略時は /24。
    String args = line.substring(3);
    args.trim();
    String tokens[3];
    int count = 0;
    while (!args.isEmpty() && count < 3) {
      const int space = args.indexOf(' ');
      tokens[count++] = space < 0 ? args : args.substring(0, space);
      args = space < 0 ? "" : args.substring(space + 1);
      args.trim();
    }
    IPAddress ip;
    IPAddress gateway;
    IPAddress mask(255, 255, 255, 0);
    if (!args.isEmpty() || !ip.fromString(tokens[0])) {
      Serial.println("使い方: ip <IPv4> [gateway] [mask] / ip dhcp");
      return;
    }
    gateway = IPAddress(ip[0], ip[1], ip[2], 1);
    if ((count >= 2 && !gateway.fromString(tokens[1])) ||
        (count >= 3 && !mask.fromString(tokens[2]))) {
      Serial.println("gateway / mask はIPv4形式で指定してください。");
      return;
    }
    static_ip = ip.toString();
    static_gateway = gateway.toString();
    static_mask = mask.toString();
    preferences.putString("ip_addr", static_ip);
    preferences.putString("ip_gw", static_gateway);
    preferences.putString("ip_mask", static_mask);
    WiFi.disconnect();
    requestWifiRestart();
    Serial.printf("固定IPを保存しました: ip=%s gw=%s mask=%s\n", static_ip.c_str(),
                  static_gateway.c_str(), static_mask.c_str());
  } else if (line.startsWith("host ")) {
    operator_host = line.substring(5);
    IPAddress address;
    if (!address.fromString(operator_host)) {
      Serial.println("IPv4アドレスを指定してください。");
      operator_host = preferences.getString("operator_host", "255.255.255.255");
      return;
    }
    preferences.putString("operator_host", operator_host);
    Serial.println("operator_hostを保存しました。");
  } else if (line.startsWith("id ")) {
    setParam("robot_id", line.substring(3).toFloat());
    Serial.printf("robot_id=%u\n", robotId());
  } else if (line.startsWith("param ")) {
    const String args = line.substring(6);
    const int separator = args.indexOf(' ');
    if (separator <= 0 || !setParam(args.substring(0, separator).c_str(),
                                    args.substring(separator + 1).toFloat())) {
      Serial.println("不明なパラメータです。");
    }
  } else if (line == "show") {
    printParams();
  } else if (line == "enc") {
    // 配線・換算レンジ確認用。ADC電圧は制御ループとは別に読み直した値。
    const uint8_t pins[2] = {config::PIN_ENC_LEFT, config::PIN_ENC_RIGHT};
    const char* names[2] = {"L", "R"};
    for (size_t i = 0; i < 2; ++i) {
      Serial.printf("enc_%s mv=%u range=%.0f-%.0f raw=%d count=%ld theta=%.4f omega=%.3f fault=%d stall=%d\n",
                    names[i], analogReadMilliVolts(pins[i]), encoders[i].min_mv, encoders[i].max_mv,
                    encoders[i].prev_raw,
                    static_cast<long>(encoders[i].count), encoders[i].theta, encoders[i].omega,
                    encoders[i].fault ? 1 : 0, wheel_controllers[i].stalled ? 1 : 0);
    }
    Serial.printf("wheel_fb=%d feedback=%s\n", params.wheel_fb >= 0.5F ? 1 : 0,
                  feedbackEnabled() ? "on" : "off(開ループ)");
  } else if (line == "reboot") {
    ESP.restart();
  } else if (!line.isEmpty()) {
    Serial.println("コマンド: wifi, ip, host, id, param, show, enc, reboot");
  }
}

void updateSerial() {
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (!serial_line.isEmpty()) handleSerialLine(serial_line);
      serial_line = "";
    } else if (serial_line.length() < 160) {
      serial_line += ch;
    }
  }
}

void setupPwm() {
  const uint8_t pins[] = {
      config::PIN_BUZZER, config::PIN_MOTOR_LEFT_A, config::PIN_MOTOR_LEFT_B,
      config::PIN_MOTOR_RIGHT_A, config::PIN_MOTOR_RIGHT_B};
  for (uint8_t pin : pins) {
    if (!attachPwm(pin)) {
      Serial.printf("LEDC初期化失敗: GPIO%u\n", pin);
      if (pin != config::PIN_BUZZER) motor_fault = true;
    }
    writePwm(pin, 0);
  }
  pinMode(config::PIN_ENC_LEFT, INPUT);
  pinMode(config::PIN_ENC_RIGHT, INPUT);
  analogReadResolution(12);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t serial_started = millis();
  while (!Serial && millis() - serial_started < 1500) {}

  preferences.begin("coco", false);
  loadParams();
  wifi_ssid = preferences.getString("wifi_ssid", "");
  wifi_password = preferences.getString("wifi_pass", "");
  operator_host = preferences.getString("operator_host", "255.255.255.255");
  static_ip = preferences.getString("ip_addr", "");
  static_gateway = preferences.getString("ip_gw", "");
  static_mask = preferences.getString("ip_mask", "");

  setupPwm();
  Wire.begin(config::PIN_I2C_SDA, config::PIN_I2C_SCL);
  Wire.setClock(400000);
  imu_fault = !initializeImu();
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  requestWifiRestart();
  if (!udp.begin(config::UDP_PORT)) {
    Serial.println("UDPポートの初期化に失敗しました。");
  }

  applyMotors(0, 0);
  playMelody("startup");
  last_control_us = micros();
  next_control_us = last_control_us + config::CONTROL_PERIOD_US;
  last_hello_ms = millis() - config::HELLO_PERIOD_MS;
  Serial.println("COCO-LINK firmware ready. Wi-Fi: wifi <SSID> <PASSWORD>");
  if (wifi_ssid.isEmpty()) Serial.println("Wi-Fi未設定です。シリアルからwifiコマンドを入力してください。");
}

void loop() {
  const uint32_t now_ms = millis();
  const uint32_t now_us = micros();
  updateSerial();
  updateWifi(now_ms);
  receiveUdp();
  updateBuzzer(now_ms);

  if (static_cast<int32_t>(now_us - next_control_us) >= 0) {
    controlTick(now_us);
    // telemetry はセンサを読んだ直後に送る（センサ取得から送信までの遅れを最小にする, spec §7）
    const float telemetry_period_s = 1.0F / params.telemetry_hz;
    telemetry_acc_s += config::CONTROL_PERIOD_US * 1e-6F;
    if (telemetry_acc_s >= telemetry_period_s - 1e-4F) {
      telemetry_acc_s = fmodf(telemetry_acc_s, telemetry_period_s);
      if (telemetry_acc_s > telemetry_period_s - 1e-4F) telemetry_acc_s = 0;
      sendTelemetry(last_sensor_time_ms);
    }
    next_control_us += config::CONTROL_PERIOD_US;
    if (static_cast<int32_t>(now_us - next_control_us) >=
        static_cast<int32_t>(config::CONTROL_PERIOD_US)) {
      next_control_us = now_us + config::CONTROL_PERIOD_US;
    }
  }

  if (static_cast<uint32_t>(now_ms - last_hello_ms) >= config::HELLO_PERIOD_MS) {
    last_hello_ms = now_ms;
    sendHello();
  }
}
