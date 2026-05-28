#pragma once

// ASCII, line-based UART protocol (book §"פרוטוקולי תקשורת").
// Pure C++ (no Arduino) so it builds and unit-tests on the host (env:native).
//
//   RPi -> ESP32:  MOVE <vL> <vR> | STOP | CFG <key> <val>
//   ESP32 -> RPi:  TEL <encL> <encR> <distFront> <distRear> | EVT ...

enum CmdType { CMD_NONE, CMD_MOVE, CMD_STOP, CMD_CFG };

struct Command {
    CmdType type;
    float   v_left;     // MOVE
    float   v_right;    // MOVE
    char    key[24];    // CFG
    float   value;      // CFG
};

// Parse one received line. NOTE: mutates `line` (uses strtok).
Command parse_command(char* line);

// Format a TEL line into `buf`; returns the number of bytes written.
int format_telemetry(char* buf, int n, long enc_l, long enc_r,
                     float dist_front_m, float dist_rear_m);
