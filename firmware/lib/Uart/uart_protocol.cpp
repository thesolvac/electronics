#include "uart_protocol.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

static const char* kDelim = " \t\r\n";

Command parse_command(char* line) {
    Command cmd;
    cmd.type = CMD_NONE;
    cmd.v_left = cmd.v_right = cmd.value = 0.f;
    cmd.key[0] = '\0';

    char* tok = strtok(line, kDelim);
    if (tok == nullptr) return cmd;

    if (strcmp(tok, "MOVE") == 0) {
        char* a = strtok(nullptr, kDelim);
        char* b = strtok(nullptr, kDelim);
        if (a && b) {
            cmd.type = CMD_MOVE;
            cmd.v_left = (float)strtod(a, nullptr);
            cmd.v_right = (float)strtod(b, nullptr);
        }
    } else if (strcmp(tok, "STOP") == 0) {
        cmd.type = CMD_STOP;
    } else if (strcmp(tok, "CFG") == 0) {
        char* k = strtok(nullptr, kDelim);
        char* v = strtok(nullptr, kDelim);
        if (k && v) {
            cmd.type = CMD_CFG;
            strncpy(cmd.key, k, sizeof(cmd.key) - 1);
            cmd.key[sizeof(cmd.key) - 1] = '\0';
            cmd.value = (float)strtod(v, nullptr);
        }
    }
    return cmd;
}

int format_telemetry(char* buf, int n, long enc_l, long enc_r,
                     float dist_front_m, float dist_rear_m) {
    return snprintf(buf, n, "TEL %ld %ld %.3f %.3f\n",
                    enc_l, enc_r, dist_front_m, dist_rear_m);
}
