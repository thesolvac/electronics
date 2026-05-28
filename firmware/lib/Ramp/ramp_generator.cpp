#include "ramp_generator.h"

RampGenerator::RampGenerator(float max_accel)
    : max_accel_(max_accel), current_(0.f) {}

void RampGenerator::setMaxAccel(float a) { max_accel_ = a; }

void RampGenerator::reset(float value) { current_ = value; }

float RampGenerator::update(float target, float dt) {
    float dv = max_accel_ * dt;
    if (target > current_) {
        current_ += dv;
        if (current_ > target) current_ = target;
    } else {
        current_ -= dv;
        if (current_ < target) current_ = target;
    }
    return current_;
}
