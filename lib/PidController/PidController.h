#ifndef __PIDCONTROLLER_H__
#define __PIDCONTROLLER_H__

class PidController {
public:
    PidController() = default;
    PidController(float kp, float ki, float kd) ;

public:
    float target_{0.0f};
    float out_mix_{0.0f};
    float out_max_{0.0f};
    float kp_{0.0f};
    float ki_{0.0f};
    float kd_{0.0f};
    float last_output_{0.0f};
    // pid
    float error_sum_{0.0f};
    float derror_{0.0f};
    float error_pre_{0.0f};
    float error_last_{0.0f};
    float intergral_up_ = 2500;

public:
    float update(float control);
    void reset();
    void reset_state();
    void update_pid(float kp, float ki, float kd);
    void update_target(float target);
    void out_limit(float out_mix, float out_max);
};


#endif // __PIDCONTROLLER_H__
