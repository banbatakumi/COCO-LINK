#pragma once

#include <Arduino.h>

namespace config {

constexpr uint8_t PIN_BUZZER = 2;  // D0
constexpr uint8_t PIN_ENC_LEFT = 3;  // D1, AS5600 analog OUT
constexpr uint8_t PIN_ENC_RIGHT = 4;  // D2, AS5600 analog OUT
constexpr uint8_t PIN_I2C_SDA = 6;  // D4
constexpr uint8_t PIN_I2C_SCL = 7;  // D5
constexpr uint8_t PIN_MOTOR_LEFT_A = 20;  // D7
constexpr uint8_t PIN_MOTOR_LEFT_B = 8;  // D8
constexpr uint8_t PIN_MOTOR_RIGHT_A = 9;  // D9
constexpr uint8_t PIN_MOTOR_RIGHT_B = 10;  // D10

constexpr uint32_t UDP_PORT = 50100;
constexpr uint16_t OPERATOR_PORT = 50000;
constexpr uint32_t CONTROL_PERIOD_US = 10000;
constexpr int MAX_PACKETS_PER_LOOP = 8;  // loop 1 周で処理する UDP パケットの上限
constexpr uint32_t HELLO_PERIOD_MS = 1000;
constexpr uint32_t WIFI_RETRY_MS = 10000;  // AP未接続時の再接続間隔
constexpr uint32_t DHCP_WARN_MS = 15000;  // AP接続後この時間IPが取れなければ警告
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 10;
constexpr uint16_t PWM_MAX = (1U << PWM_RESOLUTION_BITS) - 1;
constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint8_t AS5600_ANGLE_BITS = 12;

// AS5600の既定アナログ出力範囲は電源電圧の10〜90%。
constexpr float AS5600_SUPPLY_MV = 3300.0F;
constexpr float AS5600_MIN_RATIO = 0.10F;
constexpr float AS5600_MAX_RATIO = 0.90F;
// 実機の出力範囲が上と違っても読めるよう、観測した mV の最小・最大で換算範囲を広げる（spec §5.1）。
// 上の 10〜90% は学習の初期値。

constexpr char FIRMWARE_VERSION[] = "xiao-c3-1.0.0";

}  // namespace config
