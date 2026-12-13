# line_car_smooth

这是一个独立的新 PlatformIO 工程，没有修改原来的 `line_Car` 仓库。

## 代码中的调参标记

参数和关键逻辑旁边使用了三种标记：

```text
[可调]       可以根据实车表现直接修改
[谨慎调整]   可以改，但一次只改一个并测试
[通常不要改] 除非明确知道原因，否则保持默认
```

大部分参数集中在 `include/config.h`。建议先只修改那里，不要直接改
`main.cpp` 中的计算公式。

常见问题的修改顺序：

```text
直道抖动：
  ADJUST_SLEW_STEP 10 -> 8
  KP_STRAIGHT 40 -> 36

弯道仍然转不过来：
  CURVE_SPEED 60 -> 55
  KP_CURVE 60 -> 65
  MAX_TURN_ADJUST 80 -> 85

转弯刚开始就停车：
  LINE_LOST_GRACE_MS 80 -> 100

出弯以后左右摆动：
  BASE_SPEED_UP_STEP 2 -> 1
  ADJUST_SLEW_STEP 10 -> 8
```

每次只修改一项。参数效果会受电池电压、地面摩擦和轮胎状态影响，因此
测试时应尽量使用相同的场地和电量。

## 接线

代码沿用当前小车接线：

```text
四路红外：
左外 X4 -> A4
左内 X3 -> A3
右内 X2 -> A2
右外 X1 -> A1
黑线低电平有效

前轮 L298N #1：
ENA -> D3，IN1 -> D5，IN2 -> D6
ENB -> D11，IN3 -> D9，IN4 -> D10

投放 L298N #2：
ENA -> 5V 跳线帽
IN1 -> A0，IN2 -> D12
```

## 当前默认任务

`include/config.h` 默认设置：

```cpp
constexpr RouteMode ROUTE_MODE = RouteMode::ONE_WAY;
```

即从停车区出发，按顺序经过三个投放点，每次经过一条已确认的横线时执行对应投放，第三次投放后停车。

如果比赛实际要求“到达终点后掉头，返程再投放”，把该行改为：

```cpp
constexpr RouteMode ROUTE_MODE = RouteMode::OUT_AND_BACK;
```

掉头模式沿用原工程的横线计数和固定时间掉头动作。

## 新的循迹策略

- 直道保持 `BASE_SPEED=100` 和 `KP_STRAIGHT=40`；
- 任一内侧传感器看到线后，提前减速到 `PREPARE_SPEED=82`；
- 大偏差时减速到 `CURVE_SPEED=60`，并使用 `KP_CURVE=60`；
- 不使用误差低通滤波，避免给弯道响应增加延迟；
- 转向量最多为 80 PWM，并通过斜坡限制逐渐变化；
- 四路短暂丢线时，按最后一次误差方向低速寻找最多 80 ms；
- 同一控制周期只读取一次传感器；
- 实际输出使用 `MAX_SPEED=200` 限幅；
- 投放横线需要连续 3 个 2 ms 周期确认。

## 第一次测试

1. 架空小车，只接 USB；
2. 打开串口监视器，波特率设为 115200；
3. 手遮传感器，确认 `mask` 和数值方向；
4. 接电机电源，确认两轮前进方向；
5. 放到直道测试，确认直道不抖；
6. 再测试第一处弯，观察是否在丢线前减速并增强转向；
7. 最后测试三个投放标记和停车位置。

如果直道抖动：

```text
ADJUST_SLEW_STEP: 10 -> 8
KP_STRAIGHT:      40 -> 36
```

如果弯道仍然转不过来：

```text
CURVE_SPEED: 60 -> 55
KP_CURVE:    60 -> 65
LINE_LOST_GRACE_MS: 80 -> 100
```

每次只改一个参数并使用相同电池电压测试。
