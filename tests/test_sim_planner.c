#include "test_util.h"
#include "sim_firmware.h"

#include <string.h>

static const char *sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
    return sim_usb_tx_data();
}

/*
 * Issue #31: trapezoidal speed profile on a long fast move.
 * 20 mm @ F12000 = 25600 steps at 256000 steps/s (period rounded to 4 us).
 * The first and last step intervals are longer than the cruise period
 * (acceleration from rest / deceleration before stop), positions are exact,
 * STEP pulses keep their width and the total duration is within tolerance.
 */
static void ramp_profile_long_fast_move(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X20000 F12000;"), "OK:ADD [G1 X20000 F12000;]\r\n");
    sim_step_trace_reset(0);
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* settle (500 ms) + DIR setup (2 ms) elapsed, move is in progress */
    sim_advance_us(510000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK(sim_step_edges(0) > 0);

    sim_advance_us(150000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 20000);
    CHECK_EQ(st.position_steps[AXIS_X], 25600);
    CHECK_EQ(sim_step_edges(0), 25600);

    /* speed profile: slow start and slow end, fast cruise in between */
    CHECK_EQ(sim_step_min_period_us(0), 4); /* cruise: 1e6 / 256000 */
    CHECK(sim_step_first_period_us(0) > sim_step_min_period_us(0) * 2ULL);
    CHECK(sim_step_last_period_us(0) > sim_step_min_period_us(0) * 2ULL);
    CHECK(sim_step_max_period_us(0) >= sim_step_last_period_us(0));

    /* pulse widths stay valid at high feed and the final pulse is full width */
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK_EQ(sim_step_last_pulse_width_us(0), 10);

    /* duration: 25600 steps with 4 us cruise ~= 102.4 ms + ramps */
    const uint64_t duration =
        sim_hal.gpioe_trace[8].last_rise_us - sim_step_first_rise_us(0);
    CHECK(duration >= 99000ULL && duration <= 108000ULL);
    CHECK_EQ(sim_hal.delay_calls, 0);
}

/* Feed override slows the active ramp target without jumps or lost steps. */
static void feed_override_mid_move_scales_speed(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X12000 F12000;"), "OK:ADD [G1 X12000 F12000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000); /* motion just started (~3 ms in) */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    CHECK_STR_EQ(sim_cmd("FOVR:50;"), "OK:FOVR [50]\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.feed_override_percent, 50);
    CHECK_EQ(st.base_feed, 256000);
    CHECK_EQ(st.effective_feed, 128000);

    /* 80 ms later at 128000 steps/s the 12 mm move is still running */
    sim_advance_us(80000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_EQ(st.effective_feed, 128000);

    sim_advance_us(50000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 12000);
    CHECK_EQ(st.position_steps[AXIS_X], 15360);
    CHECK_EQ(sim_step_edges(0), 15360);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);

    CHECK_STR_EQ(sim_cmd("FOVR:100;"), "OK:FOVR [100]\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.feed_override_percent, 100);
    CHECK_EQ(st.effective_feed, 0); /* idle: no active feed */
}

/* Lookahead corner: exact final position after X -> Y -> reverse X moves. */
static void corner_program_ends_at_exact_position(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 F6000;"), "OK:ADD [G1 X1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 Y1000 F6000;"), "OK:ADD [G1 Y1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-1000 F6000;"), "OK:ADD [G1 X-1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(600000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 1000);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);
    CHECK_EQ(sim_step_edges(0), 2560); /* 1280 out + 1280 back */
    CHECK_EQ(sim_step_edges(1), 1280);
    CHECK_EQ(sim_step_edges(2), 0);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 8);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

int main(void)
{
    RUN_TEST(ramp_profile_long_fast_move);
    RUN_TEST(feed_override_mid_move_scales_speed);
    RUN_TEST(corner_program_ends_at_exact_position);

    return test_summary("sim_planner");
}
