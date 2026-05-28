#include "slip_detector.h"

#include <cmath>

SlipDetector::SlipDetector(float gap_threshold, float min_duration_s)
    : gap_threshold_(gap_threshold), min_duration_(min_duration_s), accum_(0.f) {}

void SlipDetector::configure(float gap_threshold, float min_duration_s) {
    gap_threshold_ = gap_threshold;
    min_duration_ = min_duration_s;
}

void SlipDetector::reset() { accum_ = 0.f; }

bool SlipDetector::update(float setpoint, float measured, float dt) {
    if (std::fabs(setpoint - measured) > gap_threshold_) {
        accum_ += dt;
    } else {
        accum_ = 0.f;
    }
    return accum_ >= min_duration_;
}
