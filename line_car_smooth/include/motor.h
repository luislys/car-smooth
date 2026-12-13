#pragma once

#include <Arduino.h>

void motor_begin();
void motor_stop();

// left_pwm/right_pwm 为带符号 PWM，正数正转、负数反转。
void motor_set_pwm(int left_pwm, int right_pwm);
