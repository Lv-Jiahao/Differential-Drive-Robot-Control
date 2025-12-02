#include <Arduino.h>
#include <Esp32McpwmMotor.h>
#include <Esp32PcntEncoder.h> // 脉冲计数器）硬件模块: 电机转动 → 编码盘 → 光电/霍尔传感器 → 脉冲信号 → ESP32计数
#include "PidController.h"
#include "Kinematics.h"
Esp32PcntEncoder encoders[2]; // 创建一个数组用于存储两个编码器
Esp32McpwmMotor motor;        // 创建一个名为motor的对象，用于控制电机
PidController PID_controller[2];   // 两个轮子使用pid
// 局部变量 只有在堆上 创建会被清0
Kinematics kinematics;  // 全局对象在程序启动时会被自动初始化 没有初始化的变量全部初始化为 0


float target_linear_speed = 20.0;  // 单位 mm/s
float target_angular_speed = 0.1;  // 单位 弧度/s

float out_left_speed = 0.0;//输出的左右轮速度，不是反馈的左右轮速度
float out_right_speed = 0.0;//输出的左右轮速度，不是反馈的左右轮速度

void setup()
{
    // 1.初始化串口
    Serial.begin(115200); // 初始化串口通信，波特率为115200

    // 直流电机，需要两根线控制。
    // ①两根线 gpioIn0：高，gpioIn1：低 ->正转
    // ②两根线 gpioIn0：低，gpioIn1：高 ->反转
    // ③两根线 gpioIn0：低，gpioIn1：低 ->停止
    motor.attachMotor(0, 22, 23); // 将电机0连接到引脚33和引脚25
    motor.attachMotor(1, 12, 13); // 将电机1连接到引脚26和引脚27

      // 2.设置编码器 用于读取脉冲
    encoders[0].init(0, 32, 33); // 初始化第一个编码器，使用GPIO 32和33连接
    encoders[1].init(1, 26, 25); // 初始化第二个编码器，使用GPIO 26和25连接

    
    // 初始化PID的参数
    PID_controller[0].update_pid(0.625, 0.125, 0.0);
    PID_controller[1].update_pid(0.625, 0.125, 0.0);

    PID_controller[0].out_limit(-100, 100);
    PID_controller[1].out_limit(-100, 100);
    PID_controller[0].update_target(100);   // 使用mm为单位，为提高精度 0.1m/s
    PID_controller[1].update_target(100);   // 使用mm为单位，为提高精度 0.1m/s

    // 初始化运动学 参数
    kinematics.set_whell_distance(175);  // 设置 l
    kinematics.set_motor_param(0, 0.105805);  //这是左电机，1脉冲走多少 mm
    kinematics.set_motor_param(1, 0.105805);  //这是右电机，1脉冲走多少 mm
    
    // 运动学逆解
    kinematics.Kinematics_inverse(target_linear_speed,target_angular_speed,&out_left_speed,&out_right_speed);

    PID_controller[0].update_target(out_left_speed);
    PID_controller[1].update_target(out_right_speed);
}

void loop()
{
    delay(10); // 等待10毫秒


    kinematics.update_motor_speed(millis(),encoders[0].getTicks(),encoders[1].getTicks());
    motor.updateMotorSpeed(0,PID_controller[0].update(kinematics.get_motor_speed(0)));
    motor.updateMotorSpeed(1,PID_controller[1].update(kinematics.get_motor_speed(1)));
    
    Serial.printf("x,y,yaw=%f,%f,%f\n",kinematics.get_odom().x,kinematics.get_odom().y,kinematics.get_odom().angle);
    // Serial.printf("speed1=%f,speed=%f\n",current_speed[0],current_speed[1]);


}