#pragma once
#include <stdint.h>

// AS5600 12-bit magnetic encoder (4096 counts/rev). Its I2C address is fixed at
// 0x36, so multiple encoders MUST sit behind a TCA9548A mux: select the channel
// before calling read functions here.
class AS5600 {
public:
    static const uint8_t  kAddr   = 0x36;
    static const uint16_t kCounts = 4096;

    AS5600();
    uint16_t readRaw();        // 0..4095 from RAW ANGLE registers (0x0C/0x0D)
    long     unwrap();         // cumulative counts, handling 12-bit wraparound

private:
    bool     initialized_;
    uint16_t last_raw_;
    long     cumulative_;
};
