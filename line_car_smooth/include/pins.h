#pragma once

#include <Arduino.h>

// ===========================================================================
// 本工程沿用你当前小车的接线，接线不需要改动。
// [仅在接线变化时修改] 下面所有引脚必须与实际插线一一对应。
// ---------------------------------------------------------------------------
// 四路红外（黑线低电平有效）：
//   左外 X4 -> A4
//   左内 X3 -> A3
//   右内 X2 -> A2
//   右外 X1 -> A1
//
// 前轮 L298N #1：
//   ENA -> D3，IN1 -> D5，IN2 -> D6
//   ENB -> D11，IN3 -> D9，IN4 -> D10
//
// 投放 L298N #2 A 通道：
//   ENA -> 5V 跳线帽，IN1 -> A0，IN2 -> D12
// ===========================================================================

// [仅在接线变化时修改] 四路红外循迹传感器
constexpr uint8_t PIN_LINE_LEFT_OUTER  = A4;
constexpr uint8_t PIN_LINE_LEFT_INNER  = A3;
constexpr uint8_t PIN_LINE_RIGHT_INNER = A2;
constexpr uint8_t PIN_LINE_RIGHT_OUTER = A1;

// [仅在接线变化时修改] 前轮 PWM 差速驱动
constexpr uint8_t PIN_DRIVE_LEFT_EN   = 3;   // ENA，PWM
constexpr uint8_t PIN_DRIVE_LEFT_IN1  = 5;
constexpr uint8_t PIN_DRIVE_LEFT_IN2  = 6;

constexpr uint8_t PIN_DRIVE_RIGHT_EN  = 11;  // ENB，PWM
constexpr uint8_t PIN_DRIVE_RIGHT_IN3 = 9;
constexpr uint8_t PIN_DRIVE_RIGHT_IN4 = 10;

// [仅在接线变化时修改] 投放机构方向引脚。
// ENA 已通过跳线帽接 5V，代码不控制投放 PWM。
constexpr uint8_t PIN_DELIVERY_IN1 = A0;
constexpr uint8_t PIN_DELIVERY_IN2 = 12;

// [通常不要改] Uno 板载 LED
constexpr uint8_t PIN_STATUS_LED = LED_BUILTIN;
