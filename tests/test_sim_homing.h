#ifndef TEST_SIM_HOMING_H
#define TEST_SIM_HOMING_H

#include "test_util.h"
#include "sim_firmware.h"

/* Helper for simulator tests that include test_util.h before this header. */

static inline sim_fault_t sim_limit_fault_for_axis(int axis)
{
    switch (axis)
    {
        case 0: return SIM_FAULT_LIMIT_X;
        case 1: return SIM_FAULT_LIMIT_Y;
        default: return SIM_FAULT_LIMIT_Z;
    }
}

/*
 * Drives physical homing for X, Y, Z: after the seek motion starts on an axis,
 * asserts its virtual limit switch, waits for the back-off motion, releases
 * the switch and waits for the axis homed flag. Returns 1 on success.
 */
static inline int sim_run_physical_homing(void)
{
    rt_status_t st;

    for (int axis = 0; axis < 3; axis++)
    {
        int guard = 0;

        while (sim_step_edges(axis) == 0 && guard < 3000)
        {
            sim_advance_us(1000);
            guard++;
        }
        if (sim_step_edges(axis) == 0)
        {
            return 0;
        }

        sim_set_fault(sim_limit_fault_for_axis(axis), 1);

        int backed_off = 0;
        for (guard = 0; guard < 3000; guard++)
        {
            sim_advance_us(1000);
            if (sim_get_status(&st) && st.position_steps[axis] > 20)
            {
                backed_off = 1;
                break;
            }
        }
        if (!backed_off)
        {
            return 0;
        }

        sim_set_fault(sim_limit_fault_for_axis(axis), 0);

        int homed = 0;
        for (guard = 0; guard < 3000; guard++)
        {
            sim_advance_us(1000);
            if (sim_get_status(&st) && st.homed[axis])
            {
                homed = 1;
                break;
            }
        }
        if (!homed)
        {
            return 0;
        }
    }

    return 1;
}

#endif /* TEST_SIM_HOMING_H */
