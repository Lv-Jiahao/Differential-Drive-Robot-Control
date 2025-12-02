#include "Arduino.h"
#include "Kinematics.h"

// 外部设置轮间距
void Kinematics::set_whell_distance(float distance){
    wheel_distance = distance;
}

void Kinematics::set_motor_param(uint8_t id,float per_pulse_distance){
    // 每个脉冲的前进的距离
    motor_param[id].per_pulse_distance = per_pulse_distance;

}
//运动学正解  左轮速度、右轮速度 --->  小车的线速度和角速度
void Kinematics::Kinematics_forward(float left_speed,float right_speed,float* out_linear_speed,float* out_angular_speed){
    
    //  v=(v_l+v_r)/2
    *out_linear_speed = (left_speed + right_speed) / 2;
    //  w = (v_r-v_l)/l
    *out_angular_speed = (left_speed - right_speed)/wheel_distance;

}    
//运动学逆解
void Kinematics::Kinematics_inverse(float out_linear_speed,float out_angular_speed, float *left_speed, float *right_speed){
    // v_l = v-(1/2)w*l
    *left_speed = out_linear_speed - (wheel_distance * out_angular_speed / 2);
    // v_r = v+(1/2)w*l
    *right_speed = out_linear_speed + (wheel_distance * out_angular_speed / 2);
}


// 输入：左右轮脉冲数，当前时间，输出更新电机速度和编码器数据
void Kinematics::update_motor_speed(u_int64_t current_time, int32_t left_tick, int32_t right_tick){

  
    // 计算 两次编码器 delta 时间内的差值
    int64_t dt = current_time - last_update_time;  // millis()单片机从启动到现在的毫秒数
    delta_ticks[0] = left_tick - motor_param[0].last_encoder_ticks;
    delta_ticks[1] = right_tick - motor_param[1].last_encoder_ticks;

    motor_param[0].motor_speed = (delta_ticks[0]*105.805)/ dt; //mm/s
    motor_param[1].motor_speed = (delta_ticks[1]*105.805)/ dt; //mm/s
     
    motor_param[0].last_encoder_ticks = left_tick ;
    motor_param[1].last_encoder_ticks = right_tick ;

    last_update_time = current_time;   
    // 更新完 电机 1脉冲 走多少 mm， 调用odom，-->运动学正解 --->机器人 v、w 
    this->update_odom(current_time); //单位 mm
                                                                                  
}

// 获取电机速度
int16_t Kinematics::get_motor_speed(u_int8_t id){
    if(id < 0||id > 1){
        return -1;
    }
    return motor_param[id].motor_speed;
}

odom_param_t &Kinematics::get_odom(){
    return odom;
}
void Kinematics::update_odom(uint16_t dt){
    // dt 为毫秒数
    float dt_s = float(dt)/1000.0;

    // 通过 正运动学 将两个电机的转速 更新 机器人的角速度 和线速度
    this->Kinematics_forward(motor_param[0].motor_speed,motor_param[1].motor_speed,&odom.linear_speed, &odom.angular_speed);


    //通过更新的 v、w 去更新 odom信息
    odom.linear_speed = odom.linear_speed/1000.0;   //  单位转换 m/s

    odom.angle = odom.angle + odom.angular_speed * dt_s;// yaw(t+1) = yaw(t)+ w*t
    this->TransAngleInPI(odom.angle,odom.angle);
    odom.x = odom.x + odom.linear_speed * dt_s* std::cos(odom.angle);
    odom.y = odom.y + odom.linear_speed * dt_s* std::sin(odom.angle);
}

// 将angle 限制在 (-π，π) 之间
void Kinematics::TransAngleInPI(float angle,float &out_angle){
    if(angle > PI){   // angle > 180
        out_angle -= 2*PI;
    }else if(angle < -PI){
        out_angle += 2*PI;
    }

}