#pragma once

#include <Arduino.h>

struct LineReading {
  uint8_t mask = 0;         // bit0=左外，bit1=左内，bit2=右内，bit3=右外
  uint8_t activeCount = 0;  // 检测到黑线的传感器数量
  bool allBlack = false;    // 四路全部检测到黑线
  bool lost = false;        // 四路全部没有检测到黑线
  float error = 0.0f;       // 负值=线在左侧，正值=线在右侧
};

void line_sensor_begin();
LineReading line_sensor_read();
