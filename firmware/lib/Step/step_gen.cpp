#include "step_gen.h"

// 1 RMT tick = 1 us with this divider (APB 80 MHz / 80).
static const uint32_t kUsPerHalfPeriodMax = 32767;  // 15-bit duration field

void StepGen::begin(rmt_channel_t channel, int gpio) {
    ch_ = channel;
    rmt_config_t cfg = RMT_DEFAULT_CONFIG_TX((gpio_num_t)gpio, channel);
    cfg.clk_div = 80;                       // -> 1 us per tick
    rmt_config(&cfg);
    rmt_driver_install(channel, 0, 0);
    rmt_set_tx_loop_mode(channel, true);    // repeat the written item forever
    running_ = false;
}

void StepGen::setFrequency(float hz) {
    if (hz <= 1.0f) {                       // too slow -> treat as stopped
        stop();
        return;
    }
    uint32_t half_us = (uint32_t)(500000.0f / hz);   // half period, microseconds
    if (half_us < 1) half_us = 1;
    if (half_us > kUsPerHalfPeriodMax) half_us = kUsPerHalfPeriodMax;

    rmt_item32_t item;
    item.level0 = 1; item.duration0 = half_us;
    item.level1 = 0; item.duration1 = half_us;

    rmt_tx_stop(ch_);
    rmt_write_items(ch_, &item, 1, false);  // loop mode keeps it running
    running_ = true;
}

void StepGen::stop() {
    if (running_) {
        rmt_tx_stop(ch_);
        running_ = false;
    }
}
