#pragma once
#include <stdint.h>

// HC-SR04 ultrasonic range finder, time-of-flight (deliverable #2, ESP32 side).
//
// WIRING: ECHO outputs 5V but the ESP32 GPIOs used (34/35) are input-only and
// 3.3V-tolerant only, so ECHO MUST go through a 5V->3.3V voltage divider.
// TRIG is a normal 3.3V output.
class HCSR04 {
public:
    HCSR04(uint8_t trig_pin, uint8_t echo_pin, float max_distance_cm = 400.f);
    void  begin();
    float readCm();   // returns max_distance_cm on echo timeout

private:
    uint8_t  trig_, echo_;
    float    max_cm_;
    uint32_t timeout_us_;
};
