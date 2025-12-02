#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

class PidController
{
private:
    /* data */
    //PID 参数
    float target_;
    float kp_,ki_,kd_;
    float out_min_;
    float out_max_;

    float error_;
    float error_sum_;
    float derror_;
    float prev_error_;
    float intergral_up_ = 2500; //积分上限


public:
    PidController() = default;
    PidController(float kp,float ki,float kd);
    ~PidController() = default;

    float update(float current); //提供当前值，返回下次输出值，即PID的结果
    void update_target(float target); //更新目标值
    void update_pid(float kp,float ki,float kd);
    void reset();
    void out_limit(float min,float max); //设置输出限制
    
};

#endif // __PID_CONTROLLER_H