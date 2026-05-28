#pragma once
#include <stdint.h>

#include "driver/rmt.h"

// Continuous STEP pulse train for a TMC2209 via the ESP32 RMT peripheral.
// (Arduino-ESP32 core 2.0.x RMT API — pinned in platformio.ini.)
//
// A single RMT item (half-period high, half-period low) is written in loop mode
// so the pulse train repeats without CPU involvement. Changing the frequency
// rewrites that item.
class StepGen {
public:
    void begin(rmt_channel_t channel, int gpio);
    void setFrequency(float hz);   // <= 1 Hz stops the train
    void stop();

private:
    rmt_channel_t ch_;
    bool          running_ = false;
};
