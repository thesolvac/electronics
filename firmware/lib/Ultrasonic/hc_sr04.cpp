#include "hc_sr04.h"

#include <Arduino.h>

// Speed of sound ~0.0343 cm/us; divide by 2 for the round trip.
static const float kCmPerUs = 0.0343f / 2.0f;

HCSR04::HCSR04(uint8_t trig_pin, uint8_t echo_pin, float max_distance_cm)
    : trig_(trig_pin), echo_(echo_pin), max_cm_(max_distance_cm) {
    timeout_us_ = (uint32_t)(max_distance_cm / kCmPerUs);
}

void HCSR04::begin() {
    pinMode(trig_, OUTPUT);
    pinMode(echo_, INPUT);
    digitalWrite(trig_, LOW);
}

float HCSR04::readCm() {
    digitalWrite(trig_, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_, HIGH);
    delayMicroseconds(10);          // 10 us trigger pulse
    digitalWrite(trig_, LOW);

    uint32_t echo_us = pulseIn(echo_, HIGH, timeout_us_);
    if (echo_us == 0) return max_cm_;          // timeout -> nothing in range
    float dist = echo_us * kCmPerUs;
    return dist > max_cm_ ? max_cm_ : dist;
}
