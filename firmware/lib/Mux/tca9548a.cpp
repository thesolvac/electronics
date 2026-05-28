#include "tca9548a.h"

#include <Wire.h>

TCA9548A::TCA9548A(uint8_t addr) : addr_(addr) {}

void TCA9548A::selectChannel(uint8_t channel) {
    if (channel > 7) return;
    Wire.beginTransmission(addr_);
    Wire.write(1 << channel);   // one-hot channel enable
    Wire.endTransmission();
}

void TCA9548A::disableAll() {
    Wire.beginTransmission(addr_);
    Wire.write(0x00);
    Wire.endTransmission();
}
