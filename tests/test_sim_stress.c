#include "test_util.h"
#include "sim_firmware.h"
#include "test_sim_homing.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * Heavy integration / stress scenarios for the current firmware (v1.6):
 * mixed arcs + G90/G91 chains, streaming refill (lines appended while RUNNING),
 * pause/resume and STOP mid-arc, safety fault mid-arc and recovery, feed
 * override during arcs, long buffered programs and parser fuzzing.
 */

static const char *sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
    return sim_usb_tx_data();
}

static int wait_program_idle(int max_ms, int *elapsed_ms)
{
    for (int ms = 0; ms < max_ms; ms++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        const char *tx = sim_usb_tx_data();
        if (strstr(tx, "STATUS:IDLE") != 0)
        {
            if (elapsed_ms != 0)
            {
                *elapsed_ms = ms + 1;
            }
            return 1;
        }
        if (strstr(tx, "STATUS:ERROR") != 0)
        {
            if (elapsed_ms != 0)
            {
                *elapsed_ms = ms + 1;
            }
            return -1;
        }
    }
    return 0;
}

static int32_t um_to_steps_ref(int32_t um)
{
    const int64_t num = (int64_t)um * 6400LL;
    if (num >= 0)
    {
        return (int32_t)((num + 2500LL) / 5000LL);
    }
    return (int32_t)((num - 2500LL) / 5000LL);
}

static void mixed_arcs_g90_g91_exact_path(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    /* CW half circle (1000,0) -> (-1000,0), center (0,0) */
    CHECK_STR_EQ(sim_cmd("ADD:G2 X-1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X-1000 Y0 I-1000 J0 F6000;]\r\n");
    /* incremental 270 deg CCW arc from (-1000,0) to (0,1000), center (0,0) */
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G3 X1000 Y1000 I1000 J0 F6000;"),
                 "OK:ADD [G3 X1000 Y1000 I1000 J0 F6000;]\r\n");
    /* full CW circle centered (0,0) from top (0,1000) back to (0,1000) */
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X0 Y1000 I0 J-1000 F6000;"),
                 "OK:ADD [G2 X0 Y1000 I0 J-1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y1000 F6000;"), "OK:ADD [G1 X1000 Y1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-1000 Y0 F6000;"), "OK:ADD [G1 X-1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.estop, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);
    CHECK_EQ(st.position_steps[AXIS_Z], 0);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 1000);
    CHECK(sim_step_edges(0) > 10000U);
    CHECK(sim_step_edges(1) > 8000U);
    CHECK(sim_step_edges(2) == 0U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void streaming_arc_line_appended_while_running(void)
{
    rt_status_t st;
    char line[64];

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    for (int i = 0; i < 29; i++)
    {
        CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    }
    /* final buffered line: move from (1000,0) to (-1000,0) */
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-1000 Y0 F6000;"), "OK:ADD [G1 X-1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=32 INDEX=0 FREE=0\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* 500 ms enable settle + 2 ms DIR setup + 8 ms into the first move:
       both buffered moves are queued, program is still running */
    sim_advance_us(510000);
    const char *status = sim_cmd("STATUS;");
    CHECK(strstr(status, "STATUS:RUNNING") != 0);
    CHECK(strstr(status, "COUNT=1 ") != 0);

    /* append a valid quarter arc starting at the logical end (-1000, 0);
       the feed modal (F6000) from the buffered program is preserved */
    snprintf(line, sizeof(line), "ADD:G3 X0 Y-1000 I1000 J0;");
    CHECK_STR_EQ(sim_cmd(line), "OK:ADD [G3 X0 Y-1000 I1000 J0;]\r\n");

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], -1280);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], -1000);
    CHECK_EQ(sim_step_edges(0), 5120U);
    CHECK_EQ(sim_step_edges(1), 1280U);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 8);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void program_ending_with_modal_line_waits_for_motion(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(600000); /* motion in progress, trailing G90 is modal */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    const char *status = sim_cmd("STATUS;");
    CHECK(strstr(status, "STATUS:RUNNING") != 0);
    CHECK(strstr(status, "COUNT=1 ") != 0);
    CHECK(strstr(status, "INDEX=1 ") != 0);

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 12800);
    CHECK_EQ(st.position_um[AXIS_X], 10000);
    CHECK_EQ(sim_step_edges(0), 12800U);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_max_pulse_width_us(0), 10);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=2") != 0);
}

static void streaming_multi_chunk_arc_program(void)
{
    enum { PAIRS = 60, TOTAL_LINES = 1 + PAIRS * 2 };
    static char lines[TOTAL_LINES][64];
    rt_status_t st;
    int next = 0;
    int errors = 0;

    sim_reset();
    snprintf(lines[0], sizeof(lines[0]), "ADD:G91;");
    for (int i = 0; i < PAIRS; i++)
    {
        snprintf(lines[1 + i * 2], sizeof(lines[0]), "ADD:G1 X500 F6000;");
        snprintf(lines[2 + i * 2], sizeof(lines[0]), "ADD:G3 X-500 Y500 I-500 J0;");
    }

    /* initial chunk (32 lines) while IDLE */
    for (; next < 32; next++)
    {
        const char *r = sim_cmd(lines[next]);
        if (strstr(r, "OK:ADD") == 0)
        {
            errors++;
            break;
        }
    }
    CHECK_EQ(errors, 0);
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* stream the remaining 89 lines while RUNNING (arc lines included) */
    for (int ms = 0; ms < 8000; ms++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        const char *tx = sim_usb_tx_data();

        if (strstr(tx, "STATUS:ERROR") != 0)
        {
            errors++;
            break;
        }
        if (strstr(tx, "STATUS:IDLE") != 0 && next >= TOTAL_LINES)
        {
            break;
        }
        if (next < TOTAL_LINES)
        {
            for (int k = 0; k < 4 && next < TOTAL_LINES; k++)
            {
                sim_usb_tx_clear();
                sim_usb_send_line(lines[next]);
                sim_advance_us(1000);
                const char *add_tx = sim_usb_tx_data();
                if (strstr(add_tx, "OK:ADD") != 0)
                {
                    next++;
                }
                else if (strstr(add_tx, "ERR:FULL") != 0)
                {
                    break;
                }
                else
                {
                    errors++;
                    break;
                }
            }
        }
        if (errors != 0)
        {
            break;
        }
    }

    CHECK_EQ(errors, 0);
    CHECK_EQ(next, TOTAL_LINES);
    CHECK_EQ(wait_program_idle(2000, 0), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], PAIRS * 640);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], PAIRS * 500);
    CHECK_EQ(sim_step_edges(0), (uint64_t)PAIRS * 1280U);
    CHECK_EQ(sim_step_edges(1), (uint64_t)PAIRS * 640U);
    CHECK_EQ(sim_step_edges(2), 0U);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 8);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void pause_then_stop_while_paused_recovers(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(600000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    CHECK_STR_EQ(sim_cmd("PAUSE;"), "OK:PAUSE\r\n");
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:PAUSED") != 0);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(sim_ena_active(), 0);
    const int32_t stopped_x = st.position_steps[AXIS_X];
    CHECK(stopped_x > 0 && stopped_x < 12800);

    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0") != 0);
    CHECK_STR_EQ(sim_cmd("RESUME;"), "ERR:STATE [RESUME;]\r\n");

    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], stopped_x);

    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X0 Y0 F6000;"), "OK:ADD [G1 X0 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
}

static void estop_mid_arc_latches_and_stop_recovers(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(540000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    sim_set_fault(SIM_FAULT_ESTOP, 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK(strstr(sim_cmd("RTSTATUS;"), "FLT=1;") != 0);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:ERROR") != 0);

    sim_set_fault(SIM_FAULT_ESTOP, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 0);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0") != 0);

    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X500 Y0 F6000;"), "OK:ADD [G1 X500 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 640);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
}

static void trailing_modal_line_then_appended_move_while_running(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(600000); /* G1 running, trailing modal G90 pending */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    /* append a new line while RUNNING after the trailing modal line */
    CHECK_STR_EQ(sim_cmd("ADD:G1 X0 Y1000 F6000;"),
                 "OK:ADD [G1 X0 Y1000 F6000;]\r\n");

    CHECK_EQ(wait_program_idle(5000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 1000);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=3") != 0);
}

static void large_radius_quarter_arc_exact(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X30000 Y0 F12000;"), "OK:ADD [G1 X30000 Y0 F12000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G3 X0 Y30000 I-30000 J0 F12000;"),
                 "OK:ADD [G3 X0 Y30000 I-30000 J0 F12000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(5000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 38400);
    CHECK_EQ(st.position_steps[AXIS_Z], 0);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 30000);
    CHECK_EQ(sim_step_edges(0), 76800U); /* 38400 linear + 38400 arc back */
    CHECK_EQ(sim_step_edges(1), 38400U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void full_circle_with_only_i_word(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    /* J omitted -> 0, I=-1000 defines the full circle center */
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(sim_step_edges(0), 1280U + 5120U);
    CHECK_EQ(sim_step_edges(1), 5120U);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
}

static void homing_resets_program_position_for_incremental_moves(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    /* move away from machine zero before homing */
    CHECK_STR_EQ(sim_cmd("GC:G90;"), "OK:GC [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G1 X1000 Y0 F6000;"), "OK:GC [G1 X1000 Y0 F6000;]\r\n");
    sim_advance_us(600000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);

    for (int axis = 0; axis < 3; axis++)
    {
        sim_step_trace_reset(axis);
    }
    sim_usb_tx_clear();

    CHECK_STR_EQ(sim_cmd("ADD:G28;"), "OK:ADD [G28;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X500 F6000;"), "OK:ADD [G1 X500 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    CHECK(sim_run_physical_homing());
    CHECK_EQ(wait_program_idle(5000, &elapsed), 1);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.all_homed, 1);
    /* after homing coordinates are (0,0,0); G91 X500 must move exactly 500 um */
    CHECK_EQ(st.position_steps[AXIS_X], 640);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(st.position_steps[AXIS_Z], 0);
    CHECK_EQ(st.position_um[AXIS_X], 500);
    CHECK_EQ(st.position_um[AXIS_Y], 0);
}

static void homing_then_incremental_arc(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    for (int axis = 0; axis < 3; axis++)
    {
        sim_step_trace_reset(axis);
    }
    sim_usb_tx_clear();

    CHECK_STR_EQ(sim_cmd("ADD:G28;"), "OK:ADD [G28;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G3 X-500 Y500 I-500 J0 F6000;"),
                 "OK:ADD [G3 X-500 Y500 I-500 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    CHECK(sim_run_physical_homing());
    CHECK_EQ(wait_program_idle(5000, &elapsed), 1);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], -640);
    CHECK_EQ(st.position_steps[AXIS_Y], 640);
    CHECK_EQ(st.position_steps[AXIS_Z], 0);
    CHECK_EQ(st.position_um[AXIS_X], -500);
    CHECK_EQ(st.position_um[AXIS_Y], 500);
    CHECK(sim_step_edges(0) >= 640U);
    CHECK(sim_step_edges(1) >= 640U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void feed_override_minimum_mid_move(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F6000;"), "OK:ADD [G1 X10000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(520000); /* move in progress */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_STR_EQ(sim_cmd("FOVR:5;"), "OK:FOVR [5]\r\n");
    CHECK(strstr(sim_cmd("RTSTATUS;"), "FOVR=5;") != 0);

    CHECK_EQ(wait_program_idle(8000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 12800);
    CHECK_EQ(st.position_um[AXIS_X], 10000);
    CHECK_EQ(sim_step_edges(0), 12800U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(strstr(sim_cmd("RTSTATUS;"), "FOVR=5;") != 0);
    CHECK_STR_EQ(sim_cmd("FOVR:100;"), "OK:FOVR [100]\r\n");
}

static void streaming_m3_uses_modal_speed_after_run(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:S6000;"), "OK:ADD [S6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(510000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    /* M3 without S relies on modal S6000 from the buffered program */
    CHECK_STR_EQ(sim_cmd("ADD:M3;"), "OK:ADD [M3;]\r\n");
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);

    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=1;SBRPM=6000;SERPM=6000;SOVR=100;SDIR=1;") != 0);
    CHECK(strstr(rt, "SPWM=300;SENA=1;") != 0);

    CHECK_STR_EQ(sim_cmd("GC:M5;"), "OK:GC [M5;]\r\n");
    rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=0;") != 0);
    CHECK(strstr(rt, "SPWM=0;SENA=0;") != 0);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
}

static void failed_arc_add_does_not_pollute_modal_feed(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y500 I500 J0 F9999;"),
                 "ERR:BUILD [G2 X1000 Y500 I500 J0 F9999;]\r\n");
    /* rejected arc must not leak F9999 into validation state */
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000;"), "ERR:NO_FEED [G1 X1000;]\r\n");
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=1 INDEX=0 FREE=31") != 0);

    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 F6000;"), "OK:ADD [G1 X1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
}

static void manual_gc_move_then_programmed_arc(void)
{
    rt_status_t st;
    int elapsed = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("GC:G90;"), "OK:GC [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G1 X1000 Y0 F6000;"), "OK:GC [G1 X1000 Y0 F6000;]\r\n");
    sim_advance_us(550000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);

    /* program starts with an arc relative to the live machine position */
    CHECK_STR_EQ(sim_cmd("ADD:G3 X0 Y1000 I-1000 J0 F6000;"),
                 "OK:ADD [G3 X0 Y1000 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 1280);
    CHECK_EQ(sim_step_edges(0), 2560U);
    CHECK_EQ(sim_step_edges(1), 1280U);
    CHECK(sim_step_min_pulse_width_us(0) >= 8);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
}

static void stop_succeeds_at_any_arc_phase(void)
{
    static const int offsets_ms[] = { 520, 530, 534, 535, 536, 537, 538, 540, 545, 550 };

    for (unsigned k = 0; k < sizeof(offsets_ms) / sizeof(offsets_ms[0]); k++)
    {
        rt_status_t st;

        sim_reset();
        CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
        CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
        CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                     "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
        CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

        sim_advance_us((uint64_t)offsets_ms[k] * 1000ULL);
        CHECK_EQ(sim_get_status(&st), 1);
        CHECK_EQ(st.busy, 1);

        CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
        CHECK_EQ(sim_get_status(&st), 1);
        CHECK_EQ(st.busy, 0);
        CHECK_EQ(st.alarm, 0);
        CHECK_EQ(sim_ena_active(), 0);
        CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0") != 0);

        const int32_t x = st.position_steps[AXIS_X];
        const int32_t y = st.position_steps[AXIS_Y];
        const uint64_t edges = sim_step_edges(0);
        sim_advance_us(20000);
        CHECK_EQ(sim_get_status(&st), 1);
        CHECK_EQ(st.position_steps[AXIS_X], x);
        CHECK_EQ(st.position_steps[AXIS_Y], y);
        CHECK_EQ(sim_step_edges(0), edges);
    }
}

static void pause_resume_mid_arc_keeps_exact_position(void)
{
    rt_status_t st;
    int32_t paused_x;
    int32_t paused_y;
    uint64_t paused_edges_x;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* settle 502 ms, G1 10 ms, then ~25 ms into the full circle */
    sim_advance_us(537000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    paused_x = st.position_steps[AXIS_X];
    paused_y = st.position_steps[AXIS_Y];
    paused_edges_x = sim_step_edges(0);

    CHECK_STR_EQ(sim_cmd("PAUSE;"), "OK:PAUSE\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_EQ(sim_ena_active(), 0);
    const int32_t held_x = st.position_steps[AXIS_X];
    const int32_t held_y = st.position_steps[AXIS_Y];
    const uint64_t held_edges = sim_step_edges(0);
    CHECK(held_x > -1280 && held_x < 1280);
    CHECK(held_y > -1280 && held_y < 0); /* CW half/full goes through negative Y */
    CHECK(held_edges >= paused_edges_x);
    CHECK(held_x != paused_x || held_y != paused_y || held_edges == paused_edges_x);

    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], held_x);
    CHECK_EQ(st.position_steps[AXIS_Y], held_y);
    CHECK_EQ(sim_step_edges(0), held_edges);

    CHECK_STR_EQ(sim_cmd("RESUME;"), "OK:RESUME\r\n");
    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK(st.position_steps[AXIS_X] != held_x || st.position_steps[AXIS_Y] != held_y);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(st.position_um[AXIS_X], 1000);
    CHECK_EQ(st.position_um[AXIS_Y], 0);
    CHECK_EQ(sim_step_edges(0), 1280U + 5120U);
    CHECK_EQ(sim_step_edges(1), 5120U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void stop_and_restart_mid_arc_recovers(void)
{
    rt_status_t st;
    int32_t stopped_x;
    int32_t stopped_y;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(540000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    stopped_x = st.position_steps[AXIS_X];
    stopped_y = st.position_steps[AXIS_Y];
    CHECK(stopped_x > -1280 && stopped_x < 1280);
    CHECK(stopped_y >= -1280 && stopped_y < 0);
    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], stopped_x);
    CHECK_EQ(st.position_steps[AXIS_Y], stopped_y);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0") != 0);

    /* new program after aborted arc: absolute move back to origin */
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X0 Y0 F6000;"), "OK:ADD [G1 X0 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(st.position_um[AXIS_X], 0);
    CHECK_EQ(st.position_um[AXIS_Y], 0);
}

static void alarm_mid_arc_latches_and_stop_recovers(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(545000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    sim_set_fault(SIM_FAULT_ALARM_Y, 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "FLT=4;") != 0); /* SAFETY_FAULT_ALARM_Y */
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:ERROR") != 0);

    const int32_t frozen_x = st.position_steps[AXIS_X];
    const int32_t frozen_y = st.position_steps[AXIS_Y];
    sim_advance_us(50000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], frozen_x);
    CHECK_EQ(st.position_steps[AXIS_Y], frozen_y);

    sim_set_fault(SIM_FAULT_ALARM_Y, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);
    CHECK(strstr(sim_cmd("RTSTATUS;"), "FLT=0;") != 0);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0") != 0);

    /* after STOP the machine must accept a fresh program and reach exact target */
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
}

static uint32_t parse_status_field(const char *text, const char *key)
{
    const char *p = strstr(text, key);
    if (p == 0)
    {
        return UINT32_MAX;
    }
    p += strlen(key);
    return (uint32_t)strtoul(p, 0, 10);
}

static void feed_override_during_full_circle(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G2 X1000 Y0 I-1000 J0 F6000;"),
                 "OK:ADD [G2 X1000 Y0 I-1000 J0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(537000); /* at a chord dispatch point: race-prone phase */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK_STR_EQ(sim_cmd("FOVR:50;"), "OK:FOVR [50]\r\n");
    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "FOVR=50;") != 0);
    const uint32_t bf = parse_status_field(rt, "BF=");
    const uint32_t ef = parse_status_field(rt, "EF=");
    CHECK(bf > 0U && bf <= 128000U);
    CHECK_EQ(ef, bf / 2U);

    sim_advance_us(10000);
    CHECK_STR_EQ(sim_cmd("FOVR:150;"), "OK:FOVR [150]\r\n");
    CHECK(strstr(sim_cmd("RTSTATUS;"), "FOVR=150;") != 0);

    int elapsed = 0;
    CHECK_EQ(wait_program_idle(6000, &elapsed), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    CHECK_EQ(sim_step_edges(0), 1280U + 5120U);
    CHECK_EQ(sim_step_edges(1), 5120U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
    CHECK_STR_EQ(sim_cmd("FOVR:100;"), "OK:FOVR [100]\r\n");
}

static void streaming_refill_long_linear_program(void)
{
    rt_status_t st;
    int added = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    for (int i = 0; i < 31; i++)
    {
        CHECK_STR_EQ(sim_cmd("ADD:G1 X500 F6000;"), "OK:ADD [G1 X500 F6000;]\r\n");
        added++;
    }
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* pump STATUS and refill while program keeps running (streaming HMI pattern) */
    int refill_rounds = 0;
    for (int ms = 0; ms < 6000; ms++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        const char *tx = sim_usb_tx_data();

        if (strstr(tx, "STATUS:IDLE") != 0 && added >= 95)
        {
            break;
        }
        if (strstr(tx, "STATUS:ERROR") != 0)
        {
            CHECK(0);
            break;
        }
        if (added < 95 && (ms % 2) == 0)
        {
            /* try adding up to 8 lines; stop on FULL and retry later */
            for (int k = 0; k < 8 && added < 95; k++)
            {
                sim_usb_tx_clear();
                sim_usb_send_line("ADD:G1 X500 F6000;");
                sim_advance_us(1000);
                const char *add_tx = sim_usb_tx_data();
                if (strstr(add_tx, "OK:ADD") != 0)
                {
                    added++;
                    refill_rounds++;
                }
                else if (strstr(add_tx, "ERR:FULL") != 0)
                {
                    break;
                }
                else
                {
                    CHECK(0);
                    break;
                }
            }
        }
    }

    CHECK_EQ(added, 95);
    CHECK(refill_rounds > 0);
    CHECK_EQ(wait_program_idle(2000, 0), 1);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 95 * 640);
    CHECK_EQ(st.position_um[AXIS_X], 95 * 500);
    CHECK_EQ(sim_step_edges(0), 95U * 640U);
    CHECK_EQ(sim_step_edges(1), 0U);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
}

static void random_absolute_linear_program_exact(void)
{
    static const int32_t xs[30] = {
        1000, 2500, 500, 3200, 0, 1800, 2600, 900, 4100, 1500,
        3000, 450, 2200, 700, 3800, 1200, 2800, 100, 3500, 2000,
        600, 3100, 800, 2400, 1300, 3900, 400, 2700, 1600, 2100
    };
    static const int32_t ys[30] = {
        0, 1200, 2800, 700, 3500, 500, 2000, 3900, 1000, 2600,
        300, 3400, 1500, 4200, 800, 3000, 400, 2200, 1700, 3600,
        900, 2500, 4100, 600, 3200, 1100, 2900, 200, 3800, 1400
    };
    rt_status_t st;
    char line[64];
    int32_t prev_x = 0;
    int32_t prev_y = 0;
    uint64_t exp_edges_x = 0;
    uint64_t exp_edges_y = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    for (int i = 0; i < 30; i++)
    {
        const int feed = (i % 3 == 0) ? 6000 : ((i % 3 == 1) ? 12000 : 3000);
        snprintf(line, sizeof(line), "ADD:G1 X%d Y%d F%d;", (int)xs[i], (int)ys[i], feed);
        sim_usb_tx_clear();
        sim_usb_send_line(line);
        sim_advance_us(2000);
        CHECK(strstr(sim_usb_tx_data(), "OK:ADD") != 0);

        const int32_t sx = um_to_steps_ref(xs[i]);
        const int32_t sy = um_to_steps_ref(ys[i]);
        exp_edges_x += (uint64_t)((sx > prev_x) ? (sx - prev_x) : (prev_x - sx));
        exp_edges_y += (uint64_t)((sy > prev_y) ? (sy - prev_y) : (prev_y - sy));
        prev_x = sx;
        prev_y = sy;
    }
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    int elapsed = 0;
    CHECK_EQ(wait_program_idle(5000, &elapsed), 1);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], um_to_steps_ref(2100));
    CHECK_EQ(st.position_steps[AXIS_Y], um_to_steps_ref(1400));
    CHECK_EQ(st.position_um[AXIS_X], 2100);
    CHECK_EQ(st.position_um[AXIS_Y], 1400);
    CHECK_EQ(sim_step_edges(0), exp_edges_x);
    CHECK_EQ(sim_step_edges(1), exp_edges_y);
    CHECK_EQ(sim_step_edges(2), 0U);
    /* fastest feed is F12000 -> min period 4 us -> pulse width clipped to 4..10 us */
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK(sim_step_min_pulse_width_us(1) >= 4);
    CHECK(sim_step_max_pulse_width_us(1) <= 10);
}

static void spindle_program_sequencing(void)
{
    rt_status_t st;
    int saw_spOn = 0;
    int saw_reverse = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 Y0 F6000;"), "OK:ADD [G1 X1000 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:M3 S6000;"), "OK:ADD [M3 S6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X0 Y1000 F6000;"), "OK:ADD [G1 X0 Y1000 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:M4 S8000;"), "OK:ADD [M4 S8000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X0 Y0 F6000;"), "OK:ADD [G1 X0 Y0 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:M5;"), "OK:ADD [M5;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    for (int ms = 0; ms < 3000; ms++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("RTSTATUS;");
        sim_advance_us(1000);
        const char *rt = sim_usb_tx_data();
        if (strstr(rt, "SPON=1;") != 0)
        {
            if (strstr(rt, "SDIR=0;") != 0)
            {
                saw_reverse = 1;
            }
            else if (strstr(rt, "SPWM=300;") != 0)
            {
                saw_spOn = 1;
            }
        }
        if (strstr(rt, "BUSY=0;") != 0 && ms > 100 &&
            strstr(sim_cmd("STATUS;"), "STATUS:IDLE") != 0)
        {
            break;
        }
    }

    CHECK(saw_spOn);
    CHECK(saw_reverse);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 0);
    CHECK_EQ(st.position_steps[AXIS_Y], 0);
    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=0;") != 0);
    CHECK(strstr(rt, "SPWM=0;SENA=0;") != 0);
    CHECK_EQ(sim_spindle_ena_active(), 0);
    CHECK_EQ(sim_spindle_pwm_compare(), 0U);
}

static void parser_fuzz_and_recovery(void)
{
    static const char *const garbage[] = {
        "G1;", "G2;", "G3 I0 J0 F600;", "G2 X1 Y1 I;", "G1 X10 Y20 Z;",
        "G1 X100000000000 F600;", "ADD:;", "ADD:G1 X10 Y20 F;", "GC:;",
        "ADD:M3 S100 S200;", "ADD:G2 X1000 Y0 I500 J0 F600;",
        "ADD:G2 X1000 Y0 I500 J0 Z5 F600;", "ADD:G28 X1;",
        "ADD:G1 X10 F-5;", "ADD:G1 X10 F0;", "ADD:G4 P1;",
        "ADD:G1 X10 Y10 F600;", "ADD:G91;", "ADD:G90;",
        "ADD:G1 X10 I5 F600;", "ADD:G2 X10 I-5 J0 F600;",
        "M5 S100;", "S;", "FOVR:abc;", "SOVR:abc;", "GC:G2 X1000 Y500 I500 J0 F600;",
        "ADD:G2 X1000 Y0 I0 J0 F600;"
    };
    sim_reset();
    for (unsigned i = 0; i < sizeof(garbage) / sizeof(garbage[0]); i++)
    {
        const char *resp = sim_cmd(garbage[i]);
        CHECK(resp[0] != '\0');
        /* no crash and every response is a response line */
        CHECK(strstr(resp, "\r\n") != 0);
    }

    /* random short binary-ish payloads through USB RX */
    unsigned seed = 0xC0FFEEU;
    for (int i = 0; i < 100; i++)
    {
        char buf[48];
        size_t n = 0;
        seed = seed * 1103515245U + 12345U;
        const size_t len = 1U + ((seed >> 16) % 24U);
        for (size_t k = 0; k < len; k++)
        {
            seed = seed * 1103515245U + 12345U;
            const unsigned v = (seed >> 16) % 96U;
            buf[n++] = (char)(32U + v);
        }
        buf[n++] = '\r';
        buf[n++] = '\n';
        sim_usb_tx_clear();
        sim_usb_receive((const uint8_t *)buf, (uint32_t)n);
        sim_advance_us(1000);
    }

    /* firmware is still alive and accepts a normal program */
    CHECK(strstr(sim_cmd("VER;"), "VER:") != 0);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G90;"), "OK:ADD [G90;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X500 Y500 F6000;"), "OK:ADD [G1 X500 Y500 F6000;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    int elapsed = 0;
    CHECK_EQ(wait_program_idle(4000, &elapsed), 1);
    rt_status_t st;
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], um_to_steps_ref(500));
    CHECK_EQ(st.position_steps[AXIS_Y], um_to_steps_ref(500));
}

int main(void)
{
    RUN_TEST(mixed_arcs_g90_g91_exact_path);
    RUN_TEST(streaming_arc_line_appended_while_running);
    RUN_TEST(program_ending_with_modal_line_waits_for_motion);
    RUN_TEST(trailing_modal_line_then_appended_move_while_running);
    RUN_TEST(streaming_multi_chunk_arc_program);
    RUN_TEST(large_radius_quarter_arc_exact);
    RUN_TEST(full_circle_with_only_i_word);
    RUN_TEST(homing_resets_program_position_for_incremental_moves);
    RUN_TEST(homing_then_incremental_arc);
    RUN_TEST(streaming_m3_uses_modal_speed_after_run);
    RUN_TEST(failed_arc_add_does_not_pollute_modal_feed);
    RUN_TEST(manual_gc_move_then_programmed_arc);
    RUN_TEST(stop_succeeds_at_any_arc_phase);
    RUN_TEST(pause_resume_mid_arc_keeps_exact_position);
    RUN_TEST(pause_then_stop_while_paused_recovers);
    RUN_TEST(estop_mid_arc_latches_and_stop_recovers);
    RUN_TEST(stop_and_restart_mid_arc_recovers);
    RUN_TEST(alarm_mid_arc_latches_and_stop_recovers);
    RUN_TEST(feed_override_during_full_circle);
    RUN_TEST(feed_override_minimum_mid_move);
    RUN_TEST(streaming_refill_long_linear_program);
    RUN_TEST(random_absolute_linear_program_exact);
    RUN_TEST(spindle_program_sequencing);
    RUN_TEST(parser_fuzz_and_recovery);

    return test_summary("sim_stress");
}
