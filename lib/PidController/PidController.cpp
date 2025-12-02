#include "PidController.h"
#include "Arduino.h"

PidController::PidController(float kp,float ki,float kd){
    
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

float PidController::update(float current){
    error_ = target_ - current; // 计算error

    error_sum_ += error_; // 计算error_sum
    if(error_sum_>intergral_up_)
        error_sum_ = intergral_up_;

    if (error_sum_< -1*intergral_up_)
            error_sum_=-1*intergral_up_;

    derror_ = prev_error_-error_;
    prev_error_ = error_; 

    // PID 公式
    float output = kp_*error_ + ki_*error_sum_ + kd_*derror_; 
    
    // 输出限制
    if(output > out_max_)
        output = out_max_;
    if(output < out_min_)
        output = out_min_;

    return output;
}
void PidController::update_target(float target){
    target_ = target;
}
void PidController::update_pid(float kp,float ki,float kd){

    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}
void PidController::reset(){

    kp_=0;
    ki_=0;
    kd_=0;
    out_min_=0;
    out_max_=0;
    intergral_up_=2500;
    error_=0;
    error_sum_=0;
    prev_error_=0;
    derror_=0;

}
void PidController::out_limit(float min,float max){

    out_min_=min;
    out_max_=max;
}