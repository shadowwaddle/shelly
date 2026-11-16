#pragma once

class Pid {
public:
    Pid(float kp, float ki, float kd, float outLimit = 1.0f, float integralLimit = 1.0f);
    
    float update(float error, float dt);
    void reset();
    void setGains(float kp, float ki, float kd);

private:
    float kp_, ki_, kd_;
    float outLimit_;
    float integralLimit_;

    float integral_ = 0.0f;
    float prevError_ = 0.0f;
    bool first_ = true;
};