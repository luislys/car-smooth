#include "motor.h"

#include "config.h"
#include "pins.h"

namespace {

void setChannelPwm(uint8_t en, uint8_t in1, uint8_t in2, int pwm) {
  if (pwm > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(en, static_cast<uint8_t>(min(pwm, 255)));
  } else if (pwm < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(en, static_cast<uint8_t>(min(-pwm, 255)));
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(en, 0);
  }
}

}  // namespace

void motor_begin() {
  pinMode(PIN_DRIVE_LEFT_EN, OUTPUT);
  pinMode(PIN_DRIVE_LEFT_IN1, OUTPUT);
  pinMode(PIN_DRIVE_LEFT_IN2, OUTPUT);
  pinMode(PIN_DRIVE_RIGHT_EN, OUTPUT);
  pinMode(PIN_DRIVE_RIGHT_IN3, OUTPUT);
  pinMode(PIN_DRIVE_RIGHT_IN4, OUTPUT);
  motor_stop();
}

void motor_stop() {
  analogWrite(PIN_DRIVE_LEFT_EN, 0);
  analogWrite(PIN_DRIVE_RIGHT_EN, 0);
  digitalWrite(PIN_DRIVE_LEFT_IN1, LOW);
  digitalWrite(PIN_DRIVE_LEFT_IN2, LOW);
  digitalWrite(PIN_DRIVE_RIGHT_IN3, LOW);
  digitalWrite(PIN_DRIVE_RIGHT_IN4, LOW);
}

void motor_set_pwm(int left_pwm, int right_pwm) {
  if (LEFT_MOTOR_INVERT) {
    left_pwm = -left_pwm;
  }
  if (RIGHT_MOTOR_INVERT) {
    right_pwm = -right_pwm;
  }

  setChannelPwm(PIN_DRIVE_LEFT_EN, PIN_DRIVE_LEFT_IN1,
                PIN_DRIVE_LEFT_IN2, left_pwm);
  setChannelPwm(PIN_DRIVE_RIGHT_EN, PIN_DRIVE_RIGHT_IN3,
                PIN_DRIVE_RIGHT_IN4, right_pwm);
}
