// Host-side (env:native) unit test for the UART parser/formatter.
#include <unity.h>
#include <cstring>

#include "uart_protocol.h"

void setUp() {}
void tearDown() {}

void test_parse_move() {
    char line[] = "MOVE 0.15 -0.20";
    Command c = parse_command(line);
    TEST_ASSERT_EQUAL(CMD_MOVE, c.type);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.15f, c.v_left);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.20f, c.v_right);
}

void test_parse_stop() {
    char line[] = "STOP";
    Command c = parse_command(line);
    TEST_ASSERT_EQUAL(CMD_STOP, c.type);
}

void test_parse_cfg() {
    char line[] = "CFG kp 2.5";
    Command c = parse_command(line);
    TEST_ASSERT_EQUAL(CMD_CFG, c.type);
    TEST_ASSERT_EQUAL_STRING("kp", c.key);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.5f, c.value);
}

void test_parse_garbage() {
    char line[] = "HELLO world";
    Command c = parse_command(line);
    TEST_ASSERT_EQUAL(CMD_NONE, c.type);
}

void test_parse_move_missing_arg() {
    char line[] = "MOVE 0.1";   // only one operand -> not a valid MOVE
    Command c = parse_command(line);
    TEST_ASSERT_EQUAL(CMD_NONE, c.type);
}

void test_format_telemetry() {
    char buf[64];
    int n = format_telemetry(buf, sizeof(buf), 100, -50, 1.234f, 0.500f);
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_EQUAL_STRING("TEL 100 -50 1.234 0.500\n", buf);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_parse_move);
    RUN_TEST(test_parse_stop);
    RUN_TEST(test_parse_cfg);
    RUN_TEST(test_parse_garbage);
    RUN_TEST(test_parse_move_missing_arg);
    RUN_TEST(test_format_telemetry);
    return UNITY_END();
}
