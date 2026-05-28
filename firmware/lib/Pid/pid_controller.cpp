#include "pid_controller.h"

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

PIDController::PIDController(float kp, float ki, float kd,
                             float integral_limit, float output_limit)
    : kp_(kp), ki_(ki), kd_(kd),
      integral_limit_(integral_limit), output_limit_(output_limit),
      integral_(0.f), last_measured_(0.f), have_last_(false) {}

void PIDController::setGains(float kp, float ki, float kd) {
    kp_ = kp; ki_ = ki; kd_ = kd;
}

void PIDController::setLimits(float integral_limit, float output_limit) {
    integral_limit_ = integral_limit;
    output_limit_ = output_limit;
}

void PIDController::reset() {
    integral_ = 0.f;
    have_last_ = false;
}

float PIDController::compute(float setpoint, float measured, float dt) {
    float error = setpoint - measured;
    float p = kp_ * error;

    integral_ += error * dt;
    integral_ = clampf(integral_, -integral_limit_, integral_limit_);  // anti-windup
    float i = ki_ * integral_;

    // Derivative on measurement (not error) to avoid setpoint-change kick.
    if (!have_last_) { last_measured_ = measured; have_last_ = true; }
    float d_measured = (measured - last_measured_) / dt;
    float d = -kd_ * d_measured;
    last_measured_ = measured;

    return clampf(p + i + d, -output_limit_, output_limit_);
}
