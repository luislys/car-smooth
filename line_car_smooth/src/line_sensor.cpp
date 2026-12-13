#include "line_sensor.h"

#include "config.h"
#include "pins.h"

namespace {

constexpr uint8_t kSensorCount = 4;

const uint8_t kSensorPins[kSensorCount] = {
    PIN_LINE_LEFT_OUTER,
    PIN_LINE_LEFT_INNER,
    PIN_LINE_RIGHT_INNER,
    PIN_LINE_RIGHT_OUTER,
};

// [可调，谨慎] 四路传感器位置权重。
// 必须保持左右对称，推荐保持下面两种比例之一：
//   {-1.5, -0.5, 0.5, 1.5}  外侧响应更强
//   {-1.0, -0.333, 0.333, 1.0} 传感器近似等距
// 修改权重后必须重新调整 KP_STRAIGHT 和 KP_CURVE。
const float kWeights[kSensorCount] = {-1.5f, -0.5f, 0.5f, 1.5f};

}  // namespace

void line_sensor_begin() {
  for (uint8_t i = 0; i < kSensorCount; ++i) {
    // 黑线低有效时使用内部上拉：悬空读到 HIGH，不会被误判为黑线。
    pinMode(kSensorPins[i], LINE_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
  }
}

LineReading line_sensor_read() {
  LineReading reading;
  float sum = 0.0f;

  for (uint8_t i = 0; i < kSensorCount; ++i) {
    const int value = digitalRead(kSensorPins[i]);
    const bool active =
        LINE_ACTIVE_LOW ? (value == LOW) : (value == HIGH);

    if (!active) {
      continue;
    }

    reading.mask |= static_cast<uint8_t>(1u << i);
    reading.activeCount++;
    sum += kWeights[i];
  }

  reading.allBlack = (reading.activeCount == kSensorCount);
  reading.lost = (reading.activeCount == 0);

  // 只让看到黑线的传感器参与平均，避免白色背景把误差拉偏。
  if (!reading.lost) {
    reading.error = sum / static_cast<float>(reading.activeCount);
  }

  return reading;
}
