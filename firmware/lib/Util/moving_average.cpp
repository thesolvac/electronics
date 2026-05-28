#include "moving_average.h"

MovingAverage::MovingAverage(int window)
    : window_(window < 1 ? 1 : (window > kMax ? kMax : window)),
      count_(0), idx_(0), sum_(0.f) {
    for (int i = 0; i < kMax; ++i) buf_[i] = 0.f;
}

void MovingAverage::reset() {
    count_ = 0;
    idx_ = 0;
    sum_ = 0.f;
}

float MovingAverage::push(float x) {
    if (count_ < window_) {
        sum_ += x;
        buf_[idx_] = x;
        ++count_;
    } else {
        sum_ += x - buf_[idx_];   // evict oldest in the ring
        buf_[idx_] = x;
    }
    idx_ = (idx_ + 1) % window_;
    return value();
}

float MovingAverage::value() const {
    return count_ == 0 ? 0.f : sum_ / count_;
}
