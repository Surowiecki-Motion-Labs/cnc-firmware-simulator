#include "test_util.h"
#include "sim_firmware.h"
#include "safety.h"

#include <stdio.h>
#include <string.h>

static const char *sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
    return sim_usb_tx_data();
}

static int rtstatus_has_fault_mask(uint32_t mask)
{
    char needle[32];
    snprintf(needle, sizeof(needle), "FLT=%u;", (unsigned)mask);
    return strstr(sim_cmd("RTSTATUS;"), needle) != 0;
}

static void short_glitches_are_filtered_by_debounce(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_EQ(safety_get_fault_mask(), 0);

    /* short E-stop glitch (< debounce window) while idle is ignored */
    sim_set_fault(SIM_FAULT_ESTOP, 1);
    sim_advance_us(150);
    sim_set_fault(SIM_FAULT_ESTOP, 0);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 0);
    CHECK(rtstatus_has_fault_mask(0));

    /* stable E-stop is latched after the debounce window */
    sim_set_fault(SIM_FAULT_ESTOP, 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 1);
    CHECK(rtstatus_has_fault_mask(SAFETY_FAULT_ESTOP));
    sim_set_fault(SIM_FAULT_ESTOP, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK(rtstatus_has_fault_mask(0));

    /* short limit glitch during motion into the limit must not stop the move */
    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-10000 F600;"), "OK:ADD [G1 X-10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(553000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    sim_set_fault(SIM_FAULT_LIMIT_X, 1);
    sim_advance_us(150);
    sim_set_fault(SIM_FAULT_LIMIT_X, 0);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.busy, 1);
    const int32_t moving_steps = st.position_steps[AXIS_X];
    sim_advance_us(20000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK(st.position_steps[AXIS_X] < moving_steps);

    /* stable limit event trips the alarm and reports the LIMIT_X bit */
    sim_set_fault(SIM_FAULT_LIMIT_X, 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1);
    CHECK(rtstatus_has_fault_mask(SAFETY_FAULT_LIMIT_X));
    sim_set_fault(SIM_FAULT_LIMIT_X, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK(rtstatus_has_fault_mask(0));
}

static void estop_during_motion_stops_axes_and_latches(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_EQ(sim_get_fault(SIM_FAULT_ESTOP), 0);
    CHECK_STR_EQ(sim_cmd("GC:M3 S6000;"), "OK:GC [M3 S6000;]\r\n");
    CHECK_EQ(sim_spindle_ena_active(), 1);
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    sim_advance_us(50000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    CHECK(st.position_steps[AXIS_X] > 0 && st.position_steps[AXIS_X] < 12800);

    sim_set_fault(SIM_FAULT_ESTOP, 1);
    CHECK_EQ(sim_get_fault(SIM_FAULT_ESTOP), 1);
    sim_advance_us(1000);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 1);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK_EQ(sim_spindle_ena_active(), 0);
    CHECK_EQ(sim_spindle_pwm_compare(), 0U);
    CHECK(rtstatus_has_fault_mask(SAFETY_FAULT_ESTOP));
    CHECK(strstr(sim_cmd("RTSTATUS;"), "SPON=0;SBRPM=6000;SERPM=0;SOVR=100;SDIR=1;SPWM=0;SENA=0;") != 0);
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:ERROR") != 0);

    const int32_t frozen_steps = st.position_steps[AXIS_X];
    const uint64_t frozen_edges = sim_step_edges(0);
    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], frozen_steps);
    CHECK_EQ(sim_step_edges(0), frozen_edges);

    /* releasing E-stop keeps the latched flag until STOP/reset */
    sim_set_fault(SIM_FAULT_ESTOP, 0);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 1);

    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 0);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.busy, 0);
    CHECK(rtstatus_has_fault_mask(0));
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:IDLE") != 0);
}

static void driver_alarm_during_motion_stops_and_latches(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(553000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    sim_set_fault(SIM_FAULT_ALARM_Y, 1);
    sim_advance_us(1000);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1);
    CHECK_EQ(st.estop, 0);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK(rtstatus_has_fault_mask(SAFETY_FAULT_ALARM_Y));
    CHECK(strstr(sim_cmd("STATUS;"), "STATUS:ERROR") != 0);

    sim_set_fault(SIM_FAULT_ALARM_Y, 0);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1); /* latched */

    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.estop, 0);
    CHECK(rtstatus_has_fault_mask(0));
}

static void limit_switch_stops_motion_into_limit_only(void)
{
    rt_status_t st;

    /* negative move into an active limit switch trips the alarm */
    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X-10000 F600;"), "OK:ADD [G1 X-10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    sim_advance_us(553000);
    CHECK(sim_step_edges(0) > 0);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK(st.position_steps[AXIS_X] < 0);

    sim_set_fault(SIM_FAULT_LIMIT_X, 1);
    sim_advance_us(2000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1);
    CHECK_EQ(st.estop, 0);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK(rtstatus_has_fault_mask(SAFETY_FAULT_LIMIT_X));

    const int32_t stopped_steps = st.position_steps[AXIS_X];
    const uint64_t stopped_edges = sim_step_edges(0);
    sim_advance_us(100000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], stopped_steps);
    CHECK_EQ(sim_step_edges(0), stopped_edges);

    sim_set_fault(SIM_FAULT_LIMIT_X, 0);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);

    /* moving away from an active limit switch is allowed */
    sim_reset();
    sim_set_fault(SIM_FAULT_LIMIT_X, 1);
    CHECK_STR_EQ(sim_cmd("ADD:G91;"), "OK:ADD [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("ADD:G1 X1000 F600;"), "OK:ADD [G1 X1000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(700000);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_steps[AXIS_X], 1280);
}

static void estop_aborts_homing(void)
{
    rt_status_t st;
    int guard = 0;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("GC:G28;"), "OK:GC [G28;]\r\n");

    while (sim_step_edges(0) == 0 && guard < 2000)
    {
        sim_advance_us(1000);
        guard++;
    }
    CHECK(sim_step_edges(0) > 0);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    sim_set_fault(SIM_FAULT_ESTOP, 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    CHECK_EQ(st.homed[AXIS_X], 0);
    CHECK_EQ(st.homed[AXIS_Y], 0);
    CHECK_EQ(st.homed[AXIS_Z], 0);

    sim_set_fault(SIM_FAULT_ESTOP, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.estop, 0);
}

static void motion_after_homing_fault_recovers_after_stop(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(553000);

    sim_set_fault(SIM_FAULT_ALARM_X, 1);
    sim_advance_us(2000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 1);

    sim_set_fault(SIM_FAULT_ALARM_X, 0);
    sim_advance_us(1000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.alarm, 0);
    const int32_t base_steps = st.position_steps[AXIS_X];

    /* machine accepts new motion after recovery (cold start settle again) */
    CHECK_STR_EQ(sim_cmd("GC:G91;"), "OK:GC [G91;]\r\n");
    CHECK_STR_EQ(sim_cmd("GC:G1 X1000 F600;"), "OK:GC [G1 X1000 F600;]\r\n");
    sim_advance_us(700000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    /* manual GC resyncs position in micrometres: allow +-1 step rounding */
    CHECK(st.position_steps[AXIS_X] >= base_steps + 1279);
    CHECK(st.position_steps[AXIS_X] <= base_steps + 1281);
}

int main(void)
{
    RUN_TEST(short_glitches_are_filtered_by_debounce);
    RUN_TEST(estop_during_motion_stops_axes_and_latches);
    RUN_TEST(driver_alarm_during_motion_stops_and_latches);
    RUN_TEST(limit_switch_stops_motion_into_limit_only);
    RUN_TEST(estop_aborts_homing);
    RUN_TEST(motion_after_homing_fault_recovers_after_stop);

    return test_summary("sim_safety");
}
