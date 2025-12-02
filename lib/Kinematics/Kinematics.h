#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__
#include "Arduino.h"

// 电机参数信息
typedef struct{
    float per_pulse_distance;    // 每个脉冲的前进的距离
    int16_t motor_speed;         // 1脉冲 = 单位用mm/s  左右轮 速度
    int64_t last_encoder_ticks;  // 上次电机的编码器读数
}motor_param_t;

// odom里程计信息
typedef struct{
    float x;
    float y;
    float angle; // yaw
    float linear_speed; // 线速度 v
    float angular_speed; // 角速度 w
}odom_param_t;

class Kinematics
{
private:
    /* data */
    motor_param_t motor_param[2];
    uint64_t last_update_time = 0;
    float wheel_distance = 0.0;   
    int64_t delta_ticks[2] = {0, 0};   //用于存储的编码器两次的 差值
    odom_param_t odom; // 用于存储里程计信息

public:
    
    Kinematics(/* args */)=default;
    ~Kinematics()=default;

    odom_param_t &get_odom();
    void update_odom(uint16_t dt);
    void TransAngleInPI(float angle,float &out_angle); // 这里是引用，out_angle的值是一定更改的


    void set_whell_distance(float distance); //设置轮子的距离

    void set_motor_param(uint8_t id,float per_pulse_distance);

    //运动学正解  左轮速度、右轮速度 --->  小车的线速度和角速度
    void Kinematics_forward(float left_speed,float right_speed,float* out_linear_speed,float* out_angular_speed);
    
    //运动学逆解
    void Kinematics_inverse(float out_linear_speed,float out_angular_speed, float *left_speed, float *right_speed);

    //更新电机编码器速度
    void update_motor_speed(u_int64_t current_time, int32_t left_tick, int32_t right_tick);
    // 获取电机速度
    int16_t get_motor_speed(u_int8_t id);

};
#endif // __KINEMATICS_H