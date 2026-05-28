#pragma once

// PID with integral anti-windup and derivative-on-measurement (book §15.3.4).
// Self-contained (no Arduino dependency) so it is host-testable.
class PIDController {
public:
    PIDController(float kp = 0.f, float ki = 0.f, float kd = 0.f,
                  float integral_limit = 0.f, float output_limit = 0.f);

    void setGains(float kp, float ki, float kd);
    void setLimits(float integral_limit, float output_limit);
    void reset();

    // Returns the control output for one timestep.
    float compute(float setpoint, float measured, float dt);

private:
    float kp_, ki_, kd_;
    float integral_limit_, output_limit_;
    float integral_, last_measured_;
    bool  have_last_;
};
