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

/* F600 mm/min -> 10 mm/s -> 12800 steps/s -> period round(1e6/12800) = 78 us */
#define F600_PERIOD_US 78ULL

/*
 * Cold start: drivers are disabled after reset, so the first motion starts
 * after the enable settle (500 ms) + DIR setup (2 ms) and then runs at feed.
 */
static void g1_linear_move_timing_and_pulses(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* 100 ms: still in the 500 ms enable settle, drivers enabled, no pulses yet */
    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(sim_ena_active(), 1);
    CHECK_EQ(sim_step_edges(0), 0);

    /* 480 ms: still no STEP pulse */
    sim_advance_us(380000);
    CHECK_EQ(sim_step_edges(0), 0);

    /* 510 ms: settle (500 ms) + DIR setup (2 ms) elapsed, pulses are running */
    sim_advance_us(30000);
    CHECK(sim_step_edges(0) > 0);

    const uint64_t first_rise = sim_step_first_rise_us(0);
    CHECK(first_rise >= 500000ULL);
    CHECK(first_rise <= 510000ULL);

    /* ~400 ms into the move: position matches virtual elapsed time */
    sim_advance_us(400000);
    const uint64_t elapsed = sim_now_us() - first_rise;
    const int32_t exp_steps = (int32_t)(elapsed / F600_PERIOD_US);
    const int32_t exp_um = (int32_t)(((int64_t)exp_steps * 5000LL + 3200LL) / 6400LL);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK(st.position_um[AXIS_X] >= exp_um - 80 && st.position_um[AXIS_X] <= exp_um + 80);
    CHECK_EQ(st.base_feed, 12800);
    CHECK_EQ(st.effective_feed, 12800);
    CHECK_EQ(st.feed_override_percent, 100);

    /* RTSTATUS over USB while moving */
    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strncmp(rt, "RTSTATUS:", 9) == 0);
    CHECK(strstr(rt, "BUSY=1;") != 0);
    CHECK(strstr(rt, "FOVR=100;") != 0);
    char verNeedle[32];
    snprintf(verNeedle, sizeof(verNeedle), "VER=%s\r\n", FW_VERSION_STRING);
    CHECK(strstr(rt, verNeedle) != 0);

    /* finish the move */
    sim_advance_us(700000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 10000);
    CHECK_EQ(st.position_steps[AXIS_X], 12800);
    CHECK_EQ(sim_step_edges(0), 12800);
    CHECK_EQ(sim_step_edges(1), 0);
    CHECK_EQ(sim_step_edges(2), 0);

    /* every STEP pulse, including the last one, is 10 us wide */
    CHECK_EQ(sim_step_last_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_max_pulse_width_us(0), 10);

    CHECK_EQ(sim_dir_level(0), 1);
    CHECK_EQ(sim_ena_active(), 1); /* still enabled until idle timeout */
    CHECK_EQ(sim_hal.delay_calls, 0); /* no blocking HAL_Delay in stepgen */
}

/* G0 = 2000 mm/min -> 42667 steps/s -> period 23 us (1280 major steps = 29.4 ms) */
static void rapid_move_interpolates_xy(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G0 X1000 Y500;"), "OK:ADD [G0 X1000 Y500;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    const uint64_t first_rise = sim_step_first_rise_us(0);
    CHECK(first_rise >= 500000ULL);

    sim_advance_us(60000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 1000);
    CHECK_EQ(st.position_um[AXIS_Y], 500);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 640);
    CHECK_EQ(sim_step_edges(0), 1280);
    CHECK_EQ(sim_step_edges(1), 640);
    CHECK_EQ(sim_step_edges(2), 0);
    CHECK_EQ(sim_step_last_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_last_pulse_width_us(1), 10);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_min_pulse_width_us(1), 10);

    /* straight-line lookahead: one trapezoidal ramp (accel 200000 mm/s^2 adds
       ~0.17 ms) plus quantized 23 us step periods 1279 * 23 us = 29.4 ms */
    const uint64_t duration = sim_hal.gpioe_trace[8].last_rise_us - first_rise;
    CHECK(duration >= 29000ULL && duration <= 31500ULL);
    CHECK_EQ(sim_dir_level(0), 1);
    CHECK_EQ(sim_dir_level(1), 1);
}

static void negative_relative_move(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-1000 F600;"), "OK:ADD [G1 X-1000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(504000);
    CHECK(sim_step_edges(0) > 0);
    CHECK_EQ(sim_dir_level(0), 0); /* negative direction */

    sim_advance_us(150000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], -1000);
    CHECK_EQ(st.position_steps[AXIS_X], -1280);
    CHECK_EQ(sim_step_edges(0), 1280);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
}

static void feed_override_50_and_150_change_duration(void)
{
    rt_status_t st;

    /* 50 % of F600 = 5 mm/s -> 6400 steps/s -> period 156 us; 7680 steps = 1.198 s */
    sim_reset();
    CHECK_STR_EQ(sim_cmd("FOVR:50;"), "OK:FOVR [50]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X6000 F600;"), "OK:ADD [G1 X6000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    sim_advance_us(600000); /* ~600 ms into the move: ~3 mm done */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_EQ(st.feed_override_percent, 50);
    CHECK_EQ(st.base_feed, 12800);
    CHECK_EQ(st.effective_feed, 6400);
    CHECK(st.position_um[AXIS_X] >= 2800 && st.position_um[AXIS_X] <= 3300);

    sim_advance_us(700000); /* 1.3 s total: finished */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 6000);
    CHECK_EQ(sim_step_edges(0), 7680);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);

    /* 150 % of F600 = 15 mm/s -> 19200 steps/s -> period 52 us; 7680 steps = 0.399 s */
    sim_reset();
    CHECK_STR_EQ(sim_cmd("FOVR:150;"), "OK:FOVR [150]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X6000 F600;"), "OK:ADD [G1 X6000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    sim_advance_us(150000); /* ~150 ms into the move: still running, feed effective 150 % */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_EQ(st.feed_override_percent, 150);
    CHECK_EQ(st.base_feed, 12800);
    CHECK_EQ(st.effective_feed, 19200);

    sim_advance_us(300000); /* ~450 ms total: finished */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 6000);
    CHECK_EQ(sim_step_edges(0), 7680);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
}

static void drivers_disable_after_idle_timeout(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X100 F600;"), "OK:ADD [G1 X100 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    sim_advance_us(20000); /* 128 steps * 78 us ~ 10 ms -> done */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 1); /* drivers stay enabled after the move */

    sim_advance_ms(59000);
    CHECK_EQ(sim_ena_active(), 1); /* 59 s idle: still enabled */

    sim_advance_ms(2000);
    CHECK_EQ(sim_ena_active(), 0); /* > 60 s idle: drivers disabled */
}

int main(void)
{
    RUN_TEST(g1_linear_move_timing_and_pulses);
    RUN_TEST(rapid_move_interpolates_xy);
    RUN_TEST(negative_relative_move);
    RUN_TEST(feed_override_50_and_150_change_duration);
    RUN_TEST(drivers_disable_after_idle_timeout);

    return test_summary("sim_motion");
}
