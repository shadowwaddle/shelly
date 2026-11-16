#include "pid/Pid.hpp"
#include <algorithm>

Pid::Pid(float kp, float ki, float kd, float outLimit, float integralLimit) :
    kp_(kp), ki_(ki), kd_(kd), outLimit_(outLimit), integralLimit_(integralLimit) {}

float Pid::update(float error, float dt) {
    float proportional = 0.0f;
    float derivative = 0.0f;
    
    if (dt <= 0) {
        return 0;
    }
    proportional = kp_ * error;
    integral_ += (std::clamp(ki_ * (error * dt), -integralLimit_, integralLimit_));

    if (first_) {
        first_ = false;
    } else {
        derivative = (((error - prevError_) / dt) * kd_);
    }

    prevError_ = error;
    return std::clamp(proportional + integral_ + derivative, -outLimit_, outLimit_);
}

void Pid::reset() {
    integral_ = 0;
    prevError_ = 0;
    first_ = true;
}

void Pid::setGains(float kp, float ki, float kd) {
    kp_ = kp;
    kd_ = kd;
    ki_ = ki;
}