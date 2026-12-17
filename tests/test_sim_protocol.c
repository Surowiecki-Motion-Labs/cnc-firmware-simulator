#include "test_util.h"
#include "sim_firmware.h"
#include "version.h"

#include <string.h>

static const char *sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
    return sim_usb_tx_data();
}

static void make_expected(char *out, size_t out_size, const char *format)
{
    snprintf(out, out_size, format, FW_VERSION_STRING);
}

static void version_command(void)
{
    char expected[64];

    /* the simulator targets firmware 1.1.x (final STEP pulse fix included) */
    CHECK(strncmp(FW_VERSION_STRING, "1.1.", 4) == 0);

    sim_reset();
    make_expected(expected, sizeof(expected), "VER:%s\r\n");
    CHECK_STR_EQ(sim_cmd("VER;"), expected);
}

static void status_idle(void)
{
    sim_reset();
    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=0 FREE=32\r\n");
}

static void rtstatus_contains_expected_fields(void)
{
    char needle[64];

    sim_reset();
    const char *out = sim_cmd("RTSTATUS;");

    CHECK(strncmp(out, "RTSTATUS:", 9) == 0);
    CHECK(strstr(out, "XU=0;YU=0;ZU=0;") != 0);
    CHECK(strstr(out, "BUSY=0;") != 0);
    CHECK(strstr(out, "ALARM=0;ESTOP=0;") != 0);
    CHECK(strstr(out, "HX=0;HY=0;HZ=0;ALL=0;") != 0);
    CHECK(strstr(out, "SPON=0;SBRPM=0;SERPM=0;SOVR=100;SDIR=1;") != 0);
    CHECK(strstr(out, "BF=0;EF=0;FOVR=100;") != 0);

    make_expected(needle, sizeof(needle), "VER=%s\r\n");
    CHECK(strstr(out, needle) != 0);
}

static void add_clear_and_run_errors(void)
{
    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 F600;"), "OK:ADD [G1 X1000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G28;"), "OK:ADD [G28;]\r\n");
    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=2 INDEX=0 FREE=30\r\n");

    CHECK_STR_EQ(sim_cmd("CLEAR;"), "OK:CLEAR\r\n");
    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=0 FREE=32\r\n");

    /* RUN with an empty buffer */
    CHECK_STR_EQ(sim_cmd("RUN;"), "ERR:STATE [RUN;]\r\n");
    /* STOP in IDLE is allowed since firmware 1.1.0 */
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
}

static void gc_and_error_responses(void)
{
    sim_reset();
    CHECK_STR_EQ(sim_cmd("GC:G90;"), "OK:GC [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G2 X1;"), "ERR:PARSE [G2 X1;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:M3;"), "ERR:NO_SP [M3;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G1 X1000;"), "ERR:NO_FEED [G1 X1000;]\r\n");
    CHECK_STR_EQ(sim_cmd("FOO;"), "ERR:UNKNOWN [FOO;]\r\n");
    CHECK_STR_EQ(sim_cmd("FOVR:50;"), "OK:FOVR [50]\r\n");
    CHECK_STR_EQ(sim_cmd("FOVR:1;"), "OK:FOVR [5]\r\n");
    CHECK_STR_EQ(sim_cmd("SOVR:150;"), "OK:SOVR [150]\r\n");
}

static void multiple_lines_in_one_usb_packet(void)
{
    char expected[128];

    sim_reset();
    sim_usb_tx_clear();

    const char packet[] = "VER;\r\nSTATUS;\r\n";
    sim_usb_receive((const uint8_t *)packet, (uint32_t)strlen(packet));
    sim_advance_us(5000);

    make_expected(expected, sizeof(expected), "VER:%s\r\n");
    strncat(expected, "STATUS:IDLE COUNT=0 INDEX=0 FREE=32\r\n",
            sizeof(expected) - strlen(expected) - 1);
    CHECK_STR_EQ(sim_usb_tx_data(), expected);
}

static void line_fragmented_across_usb_packets(void)
{
    char expected[64];

    sim_reset();
    sim_usb_tx_clear();

    sim_usb_receive((const uint8_t *)"VER", 3);
    sim_advance_us(1000);
    CHECK_EQ(sim_usb_tx_len(), 0);

    sim_usb_receive((const uint8_t *)";\r\n", 3);
    sim_advance_us(2000);

    make_expected(expected, sizeof(expected), "VER:%s\r\n");
    CHECK_STR_EQ(sim_usb_tx_data(), expected);
}

static void overlong_line_reports_err_ovf_and_recovers(void)
{
    char expected[64];
    char big[200];
    char packet[210];

    sim_reset();
    sim_usb_tx_clear();

    memset(big, 'A', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    snprintf(packet, sizeof(packet), "%s\r\n", big);

    sim_usb_receive((const uint8_t *)packet, (uint32_t)strlen(packet));
    sim_advance_us(2000);
    CHECK_STR_EQ(sim_usb_tx_data(), "ERR:OVF\r\n");

    make_expected(expected, sizeof(expected), "VER:%s\r\n");
    CHECK_STR_EQ(sim_cmd("VER;"), expected);
}

int main(void)
{
    RUN_TEST(version_command);
    RUN_TEST(status_idle);
    RUN_TEST(rtstatus_contains_expected_fields);
    RUN_TEST(add_clear_and_run_errors);
    RUN_TEST(gc_and_error_responses);
    RUN_TEST(multiple_lines_in_one_usb_packet);
    RUN_TEST(line_fragmented_across_usb_packets);
    RUN_TEST(overlong_line_reports_err_ovf_and_recovers);

    return test_summary("sim_protocol");
}
