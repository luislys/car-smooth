#include <Arduino.h>
#include <math.h>

#include "config.h"
#include "delivery.h"
#include "line_sensor.h"
#include "motor.h"
#include "pins.h"

namespace {

// [通常不要改] 车辆任务状态。
// 投放点数量、任务模式等参数请优先修改 include/config.h。
enum class CarState : uint8_t {
  STARTUP,
  OUTBOUND,
  TURNING,
  RETURNING,
  FINISHED,
};

CarState state = CarState::STARTUP;

int currentBaseSpeed = 0;
int appliedBaseSpeed = 0;
int appliedAdjust = 0;

float lastValidError = 0.0f;
bool hasValidLine = false;

uint32_t lastControlTime = 0;
uint32_t lastAccelTime = 0;
uint32_t lostSince = 0;
bool lostTimerActive = false;

uint32_t prepareHoldUntil = 0;
uint32_t curveHoldUntil = 0;

uint8_t allBlackCount = 0;
bool markerLatched = false;

uint8_t oneWayDropCount = 0;
uint8_t outboundCrossCount = 0;
uint8_t returnCrossCount = 0;

int lastLeftPwm = 0;
int lastRightPwm = 0;

bool timerIsActive(uint32_t until, uint32_t now) {
  return static_cast<int32_t>(until - now) > 0;
}

int slewToward(int current, int target, int decreaseStep, int increaseStep) {
  const int difference = target - current;
  if (difference < 0) {
    return current + max(difference, -decreaseStep);
  }
  return current + min(difference, increaseStep);
}

const char* stateName() {
  switch (state) {
    case CarState::STARTUP:
      return "STARTUP";
    case CarState::OUTBOUND:
      return "OUTBOUND";
    case CarState::TURNING:
      return "TURNING";
    case CarState::RETURNING:
      return "RETURNING";
    case CarState::FINISHED:
      return "FINISHED";
  }
  return "?";
}

void selfTest() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  for (uint8_t i = 0; i < 3; ++i) {
    digitalWrite(PIN_STATUS_LED, HIGH);
    delay(120);
    digitalWrite(PIN_STATUS_LED, LOW);
    delay(120);
  }
}

void debugPrint(const LineReading& reading) {
  if (!ENABLE_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrint = 0;
  const uint32_t now = millis();
  if (now - lastPrint < DEBUG_PERIOD_MS) {
    return;
  }
  lastPrint = now;

  Serial.print("mask=");
  Serial.print(reading.mask, BIN);
  Serial.print(" n=");
  Serial.print(reading.activeCount);
  Serial.print(" err=");
  Serial.print(reading.error, 2);
  Serial.print(" L=");
  Serial.print(lastLeftPwm);
  Serial.print(" R=");
  Serial.print(lastRightPwm);
  Serial.print(" state=");
  Serial.println(stateName());
}

void stopCar() {
  motor_stop();
  lastLeftPwm = 0;
  lastRightPwm = 0;
}

void trackLine(const LineReading& reading, uint32_t now,
               int cruiseSpeed) {
  bool usingLostGrace = false;
  float controlError = 0.0f;

  // [可调效果] 丢线宽限的逻辑顺序：
  //   第一次丢线 -> 记录时间 -> 用最后误差低速找线 -> 超时停车。
  // 时间和速度请修改 config.h：
  //   LINE_LOST_GRACE_MS、LINE_LOST_SPEED
  if (reading.lost) {
    if (!hasValidLine) {
      stopCar();
      digitalWrite(PIN_STATUS_LED, HIGH);
      return;
    }

    if (!lostTimerActive) {
      lostTimerActive = true;
      lostSince = now;
    }

    if (now - lostSince > LINE_LOST_GRACE_MS) {
      stopCar();
      digitalWrite(PIN_STATUS_LED, HIGH);
      return;
    }

    // 丢线宽限：沿用最后一次有效误差，低速继续寻找黑线。
    usingLostGrace = true;
    controlError = lastValidError;
    cruiseSpeed = LINE_LOST_SPEED;
  } else {
    lostTimerActive = false;

    if (reading.allBlack) {
      // [通常不要改] 四路全黑是横向投放标记，不做左右修正。
      controlError = 0.0f;
    } else {
      hasValidLine = true;

      // 不使用误差低通滤波，避免给弯道响应增加额外延迟。
      // 转向量仍由 ADJUST_SLEW_STEP 逐渐变化，防止 PWM 突变。
      controlError = reading.error;
      lastValidError = reading.error;

      // [可调效果] 内侧传感器看到线就提前进入弯道准备。
      // 触发误差数值请修改 config.h 的 PREPARE_ERROR。
      if (fabsf(reading.error) >= PREPARE_ERROR) {
        prepareHoldUntil = now + CURVE_HOLD_MS;
      }

      // [可调效果] 大偏差时进入强转向并保持一段时间。
      // 触发误差请修改 CURVE_ERROR，保持时间请修改 CURVE_HOLD_MS。
      if (fabsf(reading.error) >= CURVE_ERROR) {
        curveHoldUntil = now + CURVE_HOLD_MS;
      }
    }
  }

  const bool prepareMode =
      usingLostGrace ||
      (!reading.lost && fabsf(reading.error) >= PREPARE_ERROR) ||
      timerIsActive(prepareHoldUntil, now);

  const bool curveMode =
      (!reading.lost && fabsf(reading.error) >= CURVE_ERROR) ||
      timerIsActive(curveHoldUntil, now);

  int targetBaseSpeed = cruiseSpeed;
  // [可调效果] 进入弯道准备后降低基础速度。
  // 想更早或更晚减速，请修改 PREPARE_ERROR 和 PREPARE_SPEED。
  if (prepareMode) {
    targetBaseSpeed = min(targetBaseSpeed, static_cast<int>(PREPARE_SPEED));
  }
  if (curveMode || usingLostGrace) {
    // [可调效果] 急弯阶段进一步降低速度。
    // 修改 CURVE_SPEED；不要在这里直接写新数字，统一到 config.h。
    targetBaseSpeed = min(targetBaseSpeed, static_cast<int>(CURVE_SPEED));
  }
  if (usingLostGrace) {
    targetBaseSpeed = min(targetBaseSpeed, static_cast<int>(LINE_LOST_SPEED));
  }

  // 入弯时允许较快减速，出弯时缓慢恢复，减少车身前后冲击。
  appliedBaseSpeed =
      slewToward(appliedBaseSpeed, targetBaseSpeed,
                 BASE_SPEED_DOWN_STEP, BASE_SPEED_UP_STEP);

  const float activeKp = curveMode ? KP_CURVE : KP_STRAIGHT;
  int targetAdjust = static_cast<int>(activeKp * controlError);

  // [可调效果] 限制转向输出的最大值。
  // 弯道仍不够时修改 MAX_TURN_ADJUST，但应先降低 CURVE_SPEED。
  targetAdjust = constrain(targetAdjust, -MAX_TURN_ADJUST, MAX_TURN_ADJUST);

  // [可调效果] 让转向量逐渐变化，避免 PWM 突然跳变。
  // 修改 ADJUST_SLEW_STEP：越小越顺滑，越大响应越快。
  const int adjustDifference = targetAdjust - appliedAdjust;
  appliedAdjust += constrain(adjustDifference,
                             -ADJUST_SLEW_STEP,
                             ADJUST_SLEW_STEP);

  int leftPwm = appliedBaseSpeed + appliedAdjust;
  int rightPwm = appliedBaseSpeed - appliedAdjust;
  leftPwm = constrain(leftPwm, -MAX_SPEED, MAX_SPEED);
  rightPwm = constrain(rightPwm, -MAX_SPEED, MAX_SPEED);

  motor_set_pwm(leftPwm, rightPwm);
  lastLeftPwm = leftPwm;
  lastRightPwm = rightPwm;
  digitalWrite(PIN_STATUS_LED, LOW);
}

void doingTurn() {
  // [可调效果] 固定时间掉头，只有 OUT_AND_BACK 模式才会执行。
  // 掉头角度不足时增加 TURN_SPIN_MS；转头过度时减小 TURN_SPIN_MS。
  digitalWrite(PIN_STATUS_LED, HIGH);

  motor_set_pwm(-SPIN_SPEED, -SPIN_SPEED);
  delay(TURN_BACK_MS);

  motor_set_pwm(-SPIN_SPEED, SPIN_SPEED);
  delay(TURN_SPIN_MS);

  motor_set_pwm(SPIN_SPEED - 50, SPIN_SPEED);
  delay(TURN_SETTLE_MS);

  motor_stop();
  appliedAdjust = 0;
  lastValidError = 0.0f;
  hasValidLine = false;
  lostTimerActive = false;
  prepareHoldUntil = 0;
  curveHoldUntil = 0;
  allBlackCount = 0;
  markerLatched = false;
  digitalWrite(PIN_STATUS_LED, LOW);
}

uint16_t dropTime(uint8_t index) {
  // [可调效果] 这里只选择第几个投放点的脉冲时长。
  // 实际时长在 config.h 的 DROP1_MS、DROP2_MS、DROP3_MS。
  if (index == 1) {
    return DROP1_MS;
  }
  if (index == 2) {
    return DROP2_MS;
  }
  return DROP3_MS;
}

void finishRun() {
  stopCar();
  state = CarState::FINISHED;
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD);
  selfTest();

  line_sensor_begin();
  motor_begin();
  delivery_begin();

  Serial.println();
  Serial.println("line_car_smooth ready");
  Serial.println("Starting in 2 s...");
  delay(START_DELAY_MS);

  lastControlTime = millis();
  lastAccelTime = millis();
}

void loop() {
  const uint32_t now = millis();
  if (now - lastControlTime < CONTROL_PERIOD_MS) {
    return;
  }
  lastControlTime = now;

  // 每个控制周期只读取一次传感器，状态判断和循迹使用同一份数据。
  const LineReading reading = line_sensor_read();

  if (reading.allBlack) {
    if (allBlackCount < 255) {
      allBlackCount++;
    }
  } else {
    allBlackCount = 0;
    markerLatched = false;
  }

  const bool confirmedMarker =
      allBlackCount >= ALL_BLACK_CONFIRM_COUNT;

  switch (state) {
    case CarState::STARTUP:
      // [可调效果] 起步加速。
      // 修改 ACCEL_STEP、ACCEL_INTERVAL_MS；最终直道速度由 BASE_SPEED 决定。
      if (now - lastAccelTime >= ACCEL_INTERVAL_MS) {
        lastAccelTime = now;
        currentBaseSpeed += ACCEL_STEP;

        if (currentBaseSpeed >= BASE_SPEED) {
          currentBaseSpeed = BASE_SPEED;
          state = CarState::OUTBOUND;
        }
      }
      trackLine(reading, now, currentBaseSpeed);
      break;

    case CarState::OUTBOUND:
      if (confirmedMarker && !markerLatched) {
        markerLatched = true;

        // [可调任务流程] 单程模式：每经过一条横线投放一次。
        // 投放总次数由 ONE_WAY_DROP_COUNT 控制。
        if (ROUTE_MODE == RouteMode::ONE_WAY) {
          oneWayDropCount++;
          Serial.print("DROP POINT=");
          Serial.println(oneWayDropCount);
          delivery_pulse(dropTime(oneWayDropCount));

          if (oneWayDropCount >= ONE_WAY_DROP_COUNT) {
            finishRun();
          } else {
            trackLine(reading, now, BASE_SPEED);
          }
        } else {
          // [可调任务流程] 往返模式：去程只计数，不投放。
          // 去程目标横线数由 FORWARD_CROSS_TARGET 控制。
          outboundCrossCount++;
          Serial.print("CROSS OUT=");
          Serial.println(outboundCrossCount);

          if (outboundCrossCount >= FORWARD_CROSS_TARGET) {
            state = CarState::TURNING;
          } else {
            trackLine(reading, now, BASE_SPEED);
          }
        }
      } else {
        trackLine(reading, now, BASE_SPEED);
      }
      break;

    case CarState::TURNING:
      doingTurn();
      state = CarState::RETURNING;
      break;

    case CarState::RETURNING:
      // [可调任务流程] 往返模式的返程投放顺序：
      // 第 1、2、3 条横线分别使用 DROP1、DROP2、DROP3。
      if (confirmedMarker && !markerLatched) {
        markerLatched = true;
        returnCrossCount++;
        Serial.print("CROSS RETURN=");
        Serial.println(returnCrossCount);

        if (returnCrossCount <= 3) {
          delivery_pulse(dropTime(returnCrossCount));
          trackLine(reading, now, BASE_SPEED);
        } else if (returnCrossCount >= RETURN_CROSS_FINISH) {
          finishRun();
        } else {
          trackLine(reading, now, BASE_SPEED);
        }
      } else {
        trackLine(reading, now, BASE_SPEED);
      }
      break;

    case CarState::FINISHED:
      stopCar();
      digitalWrite(PIN_STATUS_LED, HIGH);
      break;
  }

  debugPrint(reading);
}
