#include "test_util.h"
#include "sim_firmware.h"
#include "test_sim_homing.h"

#include <string.h>

static const char *sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
    return sim_usb_tx_data();
}

static void homing_command_sets_homed_flags(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("GC:G28;"), "OK:GC [G28;]\r\n");
    CHECK(sim_run_physical_homing());
    sim_advance_us(5000);

    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.homed[AXIS_X], 1);
    CHECK_EQ(st.homed[AXIS_Y], 1);
    CHECK_EQ(st.homed[AXIS_Z], 1);
    CHECK_EQ(st.all_homed, 1);

    const char *rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "HX=1;HY=1;HZ=1;ALL=1;") != 0);
}

static void program_with_g28_completes(void)
{
    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G28;"), "OK:ADD [G28;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    CHECK(sim_run_physical_homing());
    sim_advance_us(20000);

    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=1 FREE=32\r\n");
}

static void spindle_commands_and_override(void)
{
    sim_reset();
    const char *rt;

    CHECK_STR_EQ(sim_cmd("GC:M3 S6000;"), "OK:GC [M3 S6000;]\r\n");
    rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=1;SBRPM=6000;SERPM=6000;SOVR=100;SDIR=1;") != 0);
    CHECK(strstr(rt, "SPWM=300;SENA=1;") != 0);
    CHECK_EQ(sim_spindle_pwm_running(), 1);
    CHECK_EQ(sim_spindle_pwm_compare(), 300U);
    CHECK_EQ(sim_spindle_dir_level(), 1);
    CHECK_EQ(sim_spindle_ena_active(), 1);

    CHECK_STR_EQ(sim_cmd("SOVR:50;"), "OK:SOVR [50]\r\n");
    rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=1;SBRPM=6000;SERPM=3000;SOVR=50;SDIR=1;") != 0);
    CHECK(strstr(rt, "SPWM=150;SENA=1;") != 0);
    CHECK_EQ(sim_spindle_pwm_compare(), 150U);

    CHECK_STR_EQ(sim_cmd("GC:M4 S8000;"), "OK:GC [M4 S8000;]\r\n");
    rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=1;SBRPM=8000;SERPM=4000;SOVR=50;SDIR=0;") != 0);
    CHECK(strstr(rt, "SPWM=200;SENA=1;") != 0);
    CHECK_EQ(sim_spindle_dir_level(), 0);
    CHECK_EQ(sim_spindle_ena_active(), 1);
    CHECK_EQ(sim_spindle_pwm_compare(), 200U);

    CHECK_STR_EQ(sim_cmd("GC:M5;"), "OK:GC [M5;]\r\n");
    rt = sim_cmd("RTSTATUS;");
    CHECK(strstr(rt, "SPON=0;SBRPM=8000;SERPM=0;SOVR=50;SDIR=0;") != 0);
    CHECK(strstr(rt, "SPWM=0;SENA=0;") != 0);
    CHECK_EQ(sim_spindle_pwm_compare(), 0U);
    CHECK_EQ(sim_spindle_ena_active(), 0);
}

static void pause_resume_and_stop_during_move(void)
{
    rt_status_t st;

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X10000 F600;"), "OK:ADD [G1 X10000 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* reach steady motion */
    sim_advance_us(503000);
    CHECK(sim_step_edges(0) > 0);
    sim_advance_us(100000);

    /* PAUSE: motion stops, busy stays 1 (held), drivers disabled */
    CHECK_STR_EQ(sim_cmd("PAUSE;"), "OK:PAUSE\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);
    const int32_t paused_steps = st.position_steps[AXIS_X];
    const uint64_t paused_edges = sim_step_edges(0);
    CHECK(paused_steps > 0 && paused_steps < 12800);
    CHECK_EQ(sim_ena_active(), 0);

    sim_advance_us(200000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], paused_steps);
    CHECK_EQ(sim_step_edges(0), paused_edges);

    /* RESUME: staged enable settle (500 ms) + DIR setup (2 ms) before pulses return */
    CHECK_STR_EQ(sim_cmd("RESUME;"), "OK:RESUME\r\n");
    sim_advance_us(100000);
    CHECK_EQ(sim_step_edges(0), paused_edges);
    CHECK_EQ(sim_ena_active(), 1);

    sim_advance_us(450000); /* 550 ms after RESUME: moving again */
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK(st.position_steps[AXIS_X] > paused_steps);
    CHECK_EQ(st.busy, 1);

    /* STOP mid-move: busy drops, drivers disabled, position frozen */
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(sim_ena_active(), 0);
    const int32_t stopped_steps = st.position_steps[AXIS_X];
    const uint64_t stopped_edges = sim_step_edges(0);
    CHECK(stopped_steps > 0 && stopped_steps < 12800);

    sim_advance_us(200000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.position_steps[AXIS_X], stopped_steps);
    CHECK_EQ(sim_step_edges(0), stopped_edges);
}

static void stop_resets_program_and_pause_is_rejected_when_idle(void)
{
    sim_reset();
    CHECK_STR_EQ(sim_cmd("PAUSE;"), "ERR:STATE [PAUSE;]\r\n");
    CHECK_STR_EQ(sim_cmd("RESUME;"), "ERR:STATE [RESUME;]\r\n");

    CHECK_STR_EQ(sim_cmd("ADD:G1 X100 F600;"), "OK:ADD [G1 X100 F600;]\r\n");
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");
    sim_advance_us(503000);
    CHECK_STR_EQ(sim_cmd("STOP;"), "OK:STOP\r\n");
    CHECK_STR_EQ(sim_cmd("STATUS;"), "STATUS:IDLE COUNT=0 INDEX=0 FREE=32\r\n");
}

int main(void)
{
    RUN_TEST(homing_command_sets_homed_flags);
    RUN_TEST(program_with_g28_completes);
    RUN_TEST(spindle_commands_and_override);
    RUN_TEST(pause_resume_and_stop_during_move);
    RUN_TEST(stop_resets_program_and_pause_is_rejected_when_idle);

    return test_summary("sim_control");
}
