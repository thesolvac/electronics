#include "as5600.h"

#include <Arduino.h>
#include <Wire.h>

AS5600::AS5600() : initialized_(false), last_raw_(0), cumulative_(0) {}

uint16_t AS5600::readRaw() {
    Wire.beginTransmission(kAddr);
    Wire.write(0x0C);                 // RAW ANGLE high byte register
    Wire.endTransmission(false);      // repeated start
    Wire.requestFrom((int)kAddr, 2);
    if (Wire.available() < 2) return last_raw_;
    uint16_t hi = Wire.read();
    uint16_t lo = Wire.read();
    return ((hi << 8) | lo) & 0x0FFF; // 12-bit
}

long AS5600::unwrap() {
    uint16_t raw = readRaw();
    if (!initialized_) {
        last_raw_ = raw;
        cumulative_ = 0;
        initialized_ = true;
        return cumulative_;
    }
    int diff = (int)raw - (int)last_raw_;
    if (diff > (int)kCounts / 2) diff -= kCounts;        // wrapped backward
    else if (diff < -(int)kCounts / 2) diff += kCounts;  // wrapped forward
    cumulative_ += diff;
    last_raw_ = raw;
    return cumulative_;
}
