#pragma once

// Wheel-slip detector: if the gap between commanded and measured wheel speed
// exceeds a threshold continuously for min_duration, report a slip.
class SlipDetector {
public:
    SlipDetector(float gap_threshold = 0.f, float min_duration_s = 0.f);
    void configure(float gap_threshold, float min_duration_s);
    void reset();
    bool update(float setpoint, float measured, float dt);

private:
    float gap_threshold_, min_duration_, accum_;
};
