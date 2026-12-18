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

static void quarter_circle_g3_exact_position(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    /* center (0,0), start (1000,0) -> CCW quarter circle to (0,1000) */
    CHECK_STR_EQ(sim_cmd("ADD:G3 X0 Y1000 I-1000 J0 F6000;"),
                 "OK:ADD [G3 X0 Y1000 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_ms(700);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 1000);

    /* G1 X 1280 steps + arc back 1280 on X; arc raises Y by 1280 */
    CHECK_EQ(sim_step_edges(0), 2560);
    CHECK_EQ(sim_step_edges(1), 1280);
    CHECK_EQ(sim_step_edges(2), 0);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 8);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void full_circle_g2_returns_to_start(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    /* full CW circle: center (0,0), endpoint equals start */
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_ms(800);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(st.position_um[AXIS_X], 1000);
    CHECK_EQ(st.position_um[AXIS_Y], 0);

    /* full circle varies X and Y by 4*r steps (plus G1 on X) */
    CHECK_EQ(sim_step_edges(0), 1280 + 5120);
    CHECK_EQ(sim_step_edges(1), 5120);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 8);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void manual_gc_arc_and_invalid_arc_errors(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("GC:G90;"), "OK:GC [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G1 X1000 Y0 F6000;"), "OK:GC [G1 X1000 Y0 F6000;]\r\n");
    sim_advance_ms(600); /* let the G1 finish and RT status update */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);

    CHECK_STR_EQ(sim_cmd("GC:G3 X0 Y1000 I-1000 J0 F6000;"),
                 "OK:GC [G3 X0 Y1000 I-1000 J0 F6000;]\r\n");
    sim_advance_ms(200);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);

    /* missing radius / invalid parameter combinations are rejected */
    CHECK(strstr(sim_cmd("GC:G2 X1000 Y0 F600;"), "ERR:PARSE") != 0);
    CHECK(strstr(sim_cmd("GC:G2 X1000 Y0 I0 J0 F600;"), "ERR:PARSE") != 0);
    /* radius mismatch: endpoint not on the circle */
    CHECK(strstr(sim_cmd("GC:G2 X1000 Y500 I500 J0 F600;"), "ERR:BUILD") != 0);
}

int main(void)
{
    RUN_TEST(quarter_circle_g3_exact_position);
    RUN_TEST(full_circle_g2_returns_to_start);
    RUN_TEST(manual_gc_arc_and_invalid_arc_errors);

    return test_summary("sim_arcs");
}
