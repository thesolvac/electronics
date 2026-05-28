#pragma once

// Trapezoidal velocity profile: ramps the current value toward a target at a
// bounded acceleration, so commanded wheel speed never steps discontinuously.
class RampGenerator {
public:
    explicit RampGenerator(float max_accel = 0.f);
    void  setMaxAccel(float a);
    void  reset(float value = 0.f);
    float update(float target, float dt);
    float current() const { return current_; }

private:
    float max_accel_, current_;
};
