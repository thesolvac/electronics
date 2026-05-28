#pragma once
// Mirror of config/hardware_pins.yaml — the book p.48 connection table, which
// is authoritative over the p.45 schematic. Keep the two files in sync.

// --- Motors (TMC2209) ---
#define MOTOR_EN     25   // shared enable, active-low
#define MS1          32   // microstep select (both drivers)
#define MS2          33
#define LEFT_STEP    26
#define LEFT_DIR     27
#define RIGHT_STEP   14
#define RIGHT_DIR    12

// --- I2C: AS5600 encoders behind a TCA9548A mux ---
#define I2C_SDA      21
#define I2C_SCL      22
#define MUX_ADDR     0x70 // TCA9548A
#define AS5600_ADDR  0x36 // fixed; left = channel 0, right = channel 1

// --- Ultrasonic HC-SR04 (ECHO input-only, via 5V->3.3V voltage divider) ---
#define US_FRONT_TRIG 5
#define US_FRONT_ECHO 34
#define US_REAR_TRIG  4
#define US_REAR_ECHO  35

// --- UART2 to Raspberry Pi (8N1) ---
#define UART_RX2  16   // <- Pi GPIO14 (TXD)
#define UART_TX2  17   // -> Pi GPIO15 (RXD)
#define UART_BAUD 115200
