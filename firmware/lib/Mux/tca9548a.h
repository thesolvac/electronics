#pragma once
#include <stdint.h>

// TCA9548A 1-to-8 I2C multiplexer. Select a channel before talking to the
// AS5600 on that channel (left = 0, right = 1).
class TCA9548A {
public:
    explicit TCA9548A(uint8_t addr = 0x70);
    void selectChannel(uint8_t channel);   // 0..7
    void disableAll();

private:
    uint8_t addr_;
};
