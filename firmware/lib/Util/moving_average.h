#pragma once

// Fixed-capacity moving average for smoothing noisy sensor reads.
class MovingAverage {
public:
    explicit MovingAverage(int window = 5);
    void  reset();
    float push(float x);          // add a sample, return the new average
    float value() const;

private:
    static const int kMax = 32;
    float buf_[kMax];
    int   window_, count_, idx_;
    float sum_;
};
