#include "delivery.h"

#include "config.h"
#include "pins.h"

void delivery_begin() {
  pinMode(PIN_DELIVERY_IN1, OUTPUT);
  pinMode(PIN_DELIVERY_IN2, OUTPUT);
  delivery_stop();
}

void delivery_stop() {
  digitalWrite(PIN_DELIVERY_IN1, LOW);
  digitalWrite(PIN_DELIVERY_IN2, LOW);
}

void delivery_pulse(uint16_t ms) {
  if (DELIVERY_MOTOR_INVERT) {
    digitalWrite(PIN_DELIVERY_IN1, LOW);
    digitalWrite(PIN_DELIVERY_IN2, HIGH);
  } else {
    digitalWrite(PIN_DELIVERY_IN1, HIGH);
    digitalWrite(PIN_DELIVERY_IN2, LOW);
  }

  delay(ms);
  delivery_stop();
}
