#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rcv_cmd.h"
#include "console_send.h"
#include "parse_args.h"
#include "console_u8.inc"

static unsigned requests;
static uint8_t last_target, last_flag, last_axis;
static uint16_t last_value;
static int16_t last_sens[3];
static uint8_t forced_status;
static uint32_t forced_overridden;
static char console_reply[256];

int printk(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int size = vsnprintf(console_reply, sizeof(console_reply), fmt, args);
    va_end(args);
    return size;
}

uint8_t rcv_cmd_remote_flag(uint8_t target, uint8_t flag)
{
    assert(rcv_hid_opcode_is_pong_flag(flag));
    requests++;
    last_target = target;
    last_flag = flag;
    return forced_status ? forced_status : RCV_HID_ST_QUEUED;
}
uint8_t rcv_cmd_tracker_channel_all(uint8_t channel)
{
    requests++;
    last_value = channel;
    return forced_status ? forced_status : RCV_HID_ST_STARTED;
}
uint8_t rcv_cmd_tracker_channel_clear_all(void)
{
    return forced_status ? forced_status : RCV_HID_ST_STARTED;
}
uint8_t rcv_cmd_remote_sens_set(uint8_t target, int16_t x, int16_t y, int16_t z, uint32_t *overridden)
{
    requests++;
    last_target = target;
    last_sens[0] = x;
    last_sens[1] = y;
    last_sens[2] = z;
    *overridden = forced_overridden;
    return forced_status ? forced_status : RCV_HID_ST_QUEUED;
}
uint8_t rcv_cmd_remote_sens_auto(uint8_t target, uint8_t axis, uint16_t rev)
{
    requests++;
    last_target = target;
    last_axis = axis;
    last_value = rev;
    return forced_status ? forced_status : RCV_HID_ST_QUEUED;
}
uint8_t rcv_cmd_remote_test_on(uint8_t target, uint16_t tps)
{
    requests++;
    last_target = target;
    last_value = tps;
    return RCV_HID_ST_STARTED;
}
uint8_t rcv_cmd_remote_test_off(uint8_t target) { assert(false); return 0; }
static uint16_t last_minutes;
uint8_t rcv_cmd_remote_wom_command(uint8_t target, uint16_t minutes)
{
    requests++;
    last_target = target;
    last_minutes = minutes;
    return RCV_HID_ST_STARTED;
}

static void test_wom_commands(void)
{
    char *targets[] = {"0", "all"};
    char *invalid[] = {"", "-0", "-1", "+1", " 1", "1 ", "1.5", "1m", "0+1",
                       "35792", "65534", "65535", "99999999999999999999"};
    for (unsigned i = 0; i < 2; i++) {
        requests = 0;
        console_handle_send(targets[i], "wom", "timeout", NULL, NULL);
        assert(requests == 1 && last_minutes == 0 && last_target == (i ? 255 : 0));
        console_handle_send(targets[i], "wom", "timeout", "1", NULL);
        assert(requests == 2 && last_minutes == 1);
        console_handle_send(targets[i], "wom", "timeout", "35791", NULL);
        assert(requests == 3 && last_minutes == 35791);
        console_handle_send(targets[i], "wom", "timeout", "00035791", NULL);
        assert(requests == 4 && last_minutes == 35791);
        console_handle_send(targets[i], "wom", "timeout", "0", NULL);
        assert(requests == 5 && last_minutes == ESB_WOM_TIMEOUT_CLEAR);
        for (unsigned j = 0; j < sizeof(invalid) / sizeof(invalid[0]); j++) {
            console_handle_send(targets[i], "wom", "timeout", invalid[j], NULL);
        }
        console_handle_send(targets[i], "wom", NULL, NULL, NULL);
        console_handle_send(targets[i], "wom", "off", NULL, NULL);
        console_handle_send(targets[i], "wom", "timeout", "1", "extra");
        assert(requests == 5);
        console_handle_send(targets[i], "wom", "enter", NULL, NULL);
        assert(requests == 6 && last_minutes == ESB_WOM_ENTER && last_target == (i ? 255 : 0));
        console_handle_send(targets[i], "wom", "enter", "0", NULL);
        console_handle_send(targets[i], "wom", "enter", "", NULL);
        console_handle_send(targets[i], "wom", "enter", NULL, "extra");
        console_handle_send(targets[i], "wom", "enter", "1", "extra");
        assert(requests == 6);
    }
}

static void test_calibration_commands(void)
{
    char *targets[] = {"0", "7", "all"};
    for (unsigned i = 0; i < 3; i++) {
        uint8_t target = i == 2 ? RCV_HID_TARGET_ALL : (i == 1 ? 7 : 0);
        requests = 0;
        console_handle_send(targets[i], "calibrate", NULL, NULL, NULL);
        assert(requests == 1 && last_target == target && last_flag == 0x02);
        console_handle_send(targets[i], "calibrate", "acc", NULL, NULL);
        assert(requests == 2 && last_target == target && last_flag == 0x03);
        console_handle_send(targets[i], "6-side", NULL, NULL, NULL);
        assert(requests == 3 && last_target == target && last_flag == 0x03);

        console_handle_send(targets[i], "calibrate", "gyro", NULL, NULL);
        console_handle_send(targets[i], "calibrate", "acc", "extra", NULL);
        console_handle_send(targets[i], "calibrate", "acc", "extra", "more");
        console_handle_send(targets[i], "6-side", "extra", NULL, NULL);
        assert(requests == 3);
    }
    puts("console: calibration aliases select existing wire operations; invalid args never queue");
}

static void test_u8_decimal(void)
{
    uint8_t value = 91;
    assert(parse_u8_arg("254", &value) && value == 254);
    assert(parse_u8_arg("+255", &value) && value == 255);
    assert(parse_u8_arg("-0", &value) && value == 0);
    char wrapped[4 * sizeof(unsigned long) + 4];
    snprintf(wrapped, sizeof(wrapped), "-%lu", ULONG_MAX);
    assert(parse_u8_arg(wrapped, &value) && value == 1);
    assert(!parse_u8_arg("256", &value) && value == 1);
    assert(!parse_u8_arg("", &value) && value == 1);
}

static void test_bounded_decimal(void)
{
    long value = -99;
    errno = ERANGE;
    assert(parse_long_bounded("+100", 0, 100, &value) && value == 100);
    assert(parse_long_bounded("-0", 0, 255, &value) && value == 0);
    assert(parse_long_bounded("010", 0, 255, &value) && value == 10);
    assert(parse_long_bounded("86400", 0, 86400, &value) && value == 86400);
    const char *invalid[] = {NULL, "", " 1", "1 ", "1x", "0x10", "-1",
                             "86401", "999999999999999999999999999999999"};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        value = -99;
        assert(!parse_long_bounded(invalid[i], 0, 86400, &value));
        assert(value == -99);
    }
    assert(!parse_long_bounded("0", 1, 100, &value));
    assert(!parse_long_bounded("101", 1, 100, &value));
}

static void test_double_triplet(void)
{
    double values[3];
    errno = ERANGE;
    assert(parse_double_triplet("1.25,-2.5,5e-1", values));
    assert(values[0] == 1.25 && values[1] == -2.5 && values[2] == 0.5);
    assert(!parse_double_triplet("1e-1000,2,3", values));
    assert(!parse_double_triplet("1,1e1000,3", values));
    assert(!parse_double_triplet("1,2,nan", values));
    assert(!parse_double_triplet("1,2,-inf", values));
}

static void test_send_decimal(void)
{
    requests = 0;
    console_handle_send("+255", "shutdown", NULL, NULL, NULL);
    assert(requests == 1 && last_target == 255 && last_flag == ESB_PONG_FLAG_SHUTDOWN);
    console_handle_send("-0", "shutdown", NULL, NULL, NULL);
    assert(requests == 2 && last_target == 0);
    console_handle_send("010", "shutdown", NULL, NULL, NULL);
    assert(requests == 3 && last_target == 10);
    char *invalid_ids[] = {"", " 1", "1 ", "-1", "256", "0x10",
                           "999999999999999999999999999999999"};
    for (unsigned i = 0; i < sizeof(invalid_ids) / sizeof(invalid_ids[0]); i++) {
        console_handle_send(invalid_ids[i], "shutdown", NULL, NULL, NULL);
        assert(requests == 3);
    }

    char line[] = "send all channel +100 ignored ignored";
    char *argv[8];
    assert(parse_args(line, argv, 8) == 6);
    console_handle_send(argv[1], argv[2], argv[3], argv[4], argv[5]);
    assert(requests == 4 && last_value == 100);
    console_handle_send("all", "channel", "-0", NULL, NULL);
    assert(requests == 5 && last_value == 0);
    console_handle_send("all", "channel", "101", NULL, NULL);
    console_handle_send("7", "channel", "1", NULL, NULL);
    assert(requests == 5);

    console_handle_send("7", "sens", "auto", "y", NULL);
    assert(requests == 6 && last_target == 7 && last_axis == 1 && last_value == 0);
    console_handle_send("7", "sens", "auto", "y", "");
    assert(requests == 7 && last_value == 0);
    console_handle_send("7", "sens", "auto", "z", "+100");
    assert(requests == 8 && last_axis == 2 && last_value == 100);
    console_handle_send("7", "sens", "auto", "x", "0");
    console_handle_send("7", "sens", "auto", "x", "101");
    assert(requests == 8);

    console_handle_send("all", "test", "on", NULL, NULL);
    assert(requests == 9 && last_target == 255 && last_value == 0);
    console_handle_send("all", "test", "on", "", NULL);
    assert(requests == 10 && last_value == 0);
    console_handle_send("0", "test", "on", "+1000", NULL);
    assert(requests == 11 && last_target == 0 && last_value == 1000);
    console_handle_send("0", "test", "on", "-0", NULL);
    assert(requests == 12 && last_value == 0);
    console_handle_send("0", "test", "on", "-1", NULL);
    console_handle_send("0", "test", "on", "1001", NULL);
    assert(requests == 12);
}

static void run_send_line(char *line)
{
    char *argv[8] = {NULL};
    assert(parse_args(line, argv, 8) >= 4);
    console_handle_send(argv[1], argv[2], argv[3], argv[4], argv[5]);
}

static void test_manual_sens_set(void)
{
    requests = 0;
    char single[] = "send 7 sens +1.25,-2.5,5e-1 \t";
    run_send_line(single);
    assert(requests == 1 && last_target == 7);
    assert(last_sens[0] == 125 && last_sens[1] == -250 && last_sens[2] == 50);
    char all[] = "send all sens .5,+1,-2e1";
    run_send_line(all);
    assert(requests == 2 && last_target == RCV_HID_TARGET_ALL);
    assert(last_sens[0] == 50 && last_sens[1] == 100 && last_sens[2] == -2000);
    char limits[] = "send 7 sens -327.68,327.67,0";
    run_send_line(limits);
    assert(requests == 3 && last_sens[0] == INT16_MIN && last_sens[1] == INT16_MAX && last_sens[2] == 0);
    char rounded[] = "send 7 sens 0.53,-0.53,-0.004";
    run_send_line(rounded);
    assert(requests == 4 && last_sens[0] == 53 && last_sens[1] == -53 && last_sens[2] == 0);
    assert(strstr(console_reply, "(0.53,-0.53,0.00) queued for tracker 7"));
    char edges[] = "send all sens -327.685,327.674,-0.135";
    run_send_line(edges);
    assert(requests == 5 && last_sens[0] == INT16_MIN && last_sens[1] == INT16_MAX && last_sens[2] == -14);
    assert(strstr(console_reply, "(-327.68,327.67,-0.14) queued for all active trackers"));
    char ties[] = "send 7 sens 0.125,0.135,-0.125";
    run_send_line(ties);
    assert(requests == 6 && last_sens[0] == 12 && last_sens[1] == 14 && last_sens[2] == -12);
    assert(strstr(console_reply, "(0.12,0.14,-0.12)"));

    char invalid[][40] = {
        "send 7 sens 1,2",          "send 7 sens ,1,2,3",
        "send 7 sens 1,,2,3",      "send 7 sens 1,2,",
        "send 7 sens 1,2,3,",      "send 7 sens 1,2,3,4",
        "send 7 sens 1,2,3x",      "send 7 sens 1,2,+",
        "send 7 sens nan,2,3",     "send 7 sens 1,inf,3",
        "send 7 sens 1,2,-inf",    "send 7 sens 1e308,2,3",
        "send 7 sens 1, 2,3",      "send 7 sens 0.53,-0.53,-1e-1000",
        "send 7 sens 1,2,3 extra", "send all sens 1,2,3 extra more",
        "send 7 sens -327.686,0,0", "send 7 sens 0,327.675,0",
        "send all sens 0,0,400",
    };
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        run_send_line(invalid[i]);
        assert(requests == 6);
    }
}

static void test_send_failure_output(void)
{
    forced_status = RCV_HID_ST_EBUSY;
    console_handle_send("all", "channel", "30", NULL, NULL);
    assert(strstr(console_reply, "Channel change failed: status"));
    console_handle_send("all", "clearchannel", NULL, NULL, NULL);
    assert(strstr(console_reply, "Clear channel failed: status"));
    forced_status = RCV_HID_ST_EINVAL;
    console_handle_send("16", "sens", "1,2,3", NULL, NULL);
    assert(strstr(console_reply, "Sens set failed: status"));

    forced_status = RCV_HID_ST_ENOENT;
    console_handle_send("all", "meow", NULL, NULL, NULL);
    assert(strstr(console_reply, "not queued: no active trackers"));
    console_handle_send("all", "sens", "auto", "z", NULL);
    assert(strstr(console_reply, "Sens auto request not queued: no active trackers"));
    console_handle_send("all", "sens", "1,2,3", NULL, NULL);
    assert(strstr(console_reply, "Sens set request not queued: no active trackers"));
    forced_overridden = 0x0010;
    forced_status = RCV_HID_ST_EBUSY;
    console_handle_send("all", "sens", "1,2,3", NULL, NULL);
    assert(strstr(console_reply, "not queued: newer requests") && strstr(console_reply, "0x0010"));
    forced_status = RCV_HID_ST_QUEUED;
    console_handle_send("all", "sens", "1,2,3", NULL, NULL);
    assert(strstr(console_reply, "(1.00,2.00,3.00) queued; skipped trackers") &&
           !strstr(console_reply, "all active trackers"));
    forced_overridden = 0;
    forced_status = RCV_HID_ST_EBUSY;
    console_handle_send("all", "sens", "1,2,3", NULL, NULL);
    assert(strstr(console_reply, "another all-target scan is in progress"));
    forced_status = 0;
}

int main(void)
{
    test_bounded_decimal();
    test_double_triplet();
    test_u8_decimal();
    test_send_decimal();
    test_manual_sens_set();
    test_send_failure_output();
    test_calibration_commands();
    test_wom_commands();
    char *targets[] = {"0", "all"};
    for (unsigned i = 0; i < 2; i++) {
        requests = 0;
        console_handle_send(targets[i], "tcal", "heat", NULL, NULL);
        console_handle_send(targets[i], "tcal", "heat", "stop", NULL);
        console_handle_send(targets[i], "tcal", "heat", "status", NULL);
        console_handle_send(targets[i], "tcal", "heat", "44", NULL);
        console_handle_send(targets[i], "tcal", "heat", "start", "44");
        console_handle_send(targets[i], "tcal", "heat", "start", "nan");
        assert(requests == 0);
        console_handle_send(targets[i], "tcal", "heat", "start", NULL);
        assert(requests == 1 && last_target == (i ? RCV_HID_TARGET_ALL : 0));
        assert(last_flag == ESB_PONG_FLAG_TCAL_HEATED_START);
        console_handle_send(targets[i], "tcal", "auto", "on", NULL);
        assert(requests == 2 && last_flag == ESB_PONG_FLAG_TCAL_AUTO_ON);
        console_handle_send(targets[i], "tcal", "off", NULL, NULL);
        assert(requests == 3 && last_flag == ESB_PONG_FLAG_TCAL_OFF);
    }
    puts("console: heated start rejects unsupported controls/targets without queuing");
    return 0;
}
