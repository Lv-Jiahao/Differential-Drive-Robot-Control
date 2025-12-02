# 差分驱动机器人控制系统

## 项目概述

基于 ESP32 的差分驱动机器人控制系统，实现 PID 速度控制和运动学解算。

## 核心模块

### 1. PID 速度控制 (PidController)

离散 PID 控制器，独立控制左右两个轮子的速度。

**PID 公式**：
$$output = K_p \cdot e + K_i \cdot \sum e + K_d \cdot \Delta e$$

- 积分饱和保护（防止积分溢出）
- 输出限制范围

### 2. 运动学模型 (Kinematics)

**正运动学**（电机速度 → 机器人速度）：
$$v = \frac{v_l + v_r}{2}$$
$$\omega = \frac{v_r - v_l}{l}$$

**逆运动学**（目标速度 → 电机速度）：
$$v_l = v - \frac{l \cdot \omega}{2}$$
$$v_r = v + \frac{l \cdot \omega}{2}$$

其中 $l$ 为左右轮间距

**里程计更新**：
$$\theta(t) = \theta(t-1) + \omega \cdot \Delta t$$
   $$x(t) = x(t-1) + v \cdot \cos(\theta) \cdot \Delta t$$
   $$y(t) = y(t-1) + v \cdot \sin(\theta) \cdot \Delta t$$

### 3. 硬件驱动

**电机驱动** - `Esp32McpwmMotor`

- 两个直流电机 PWM 控制
- 支持正转、反转、停止

**编码器反馈** - `Esp32PcntEncoder`

- 硬件脉冲计数器
- 读取编码盘转速

## 工作流程

```
目标速度 (v, ω)
    ↓
[逆运动学] → 左右轮目标速度
    ↓
[PID控制] × 2 → PWM 信号
    ↓
[电机驱动] → 机器人运动
    ↓
[编码器反馈] → 实际电机速度
    ↓
[正运动学] → 机器人速度 (v, ω)
    ↓
[里程计更新] → 位置 (x, y, θ)
```

## 依赖库

| 库名               | 功能               |
| ------------------ | ------------------ |
| `Esp32McpwmMotor`  | 直流电机 PWM 控制  |
| `Esp32PcntEncoder` | 硬件脉冲计数       |
| `Arduino.h`        | ESP32 Arduino 框架 |

## 类接口

### PidController

```cpp
float update(float current);           // 输入反馈值，返回控制量
void update_target(float target);      // 设置目标值
void update_pid(float kp, float ki, float kd);  // 配置PID参数
void out_limit(float min, float max);  // 设置输出限制
void reset();                          // 重置控制器
```

### Kinematics

```cpp
void Kinematics_forward(float vl, float vr, float* v, float* w);   // 正解
void Kinematics_inverse(float v, float w, float* vl, float* vr);   // 逆解
void update_motor_speed(uint64_t t, int32_t ticks_l, int32_t ticks_r);  // 更新速度
odom_param_t& get_odom();              // 获取里程计数据
void set_whell_distance(float l);      // 设置轮间距
void set_motor_param(uint8_t id, float mm_per_pulse);  // 设置脉冲距离
```

## 开发环境

- 微控制器：ESP32 Dev Module
- 开发工具：PlatformIO
- 语言：C++11
- 框架：Arduino (Espressif32)



一圈 1930 个脉冲数
轮子直径 65mm
轮子转一圈 65*PI
那么一个脉冲数，相当于走了 65*PI/1930 = 0.105805 mm
