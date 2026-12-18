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
 * Drives two-stage physical homing for X, Y, Z:
 *   1. fast seek -> assert limit switch
 *   2. back-off -> position > 20, release switch
 *   3. slow re-seek -> position reaches the switch (~0), assert switch again
 *   4. final back-off -> position > 10, release switch
 *   5. wait until the axis homed flag is set
 * Returns 1 on success.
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

        /* 1. fast seek hits the limit switch */
        sim_set_fault(sim_limit_fault_for_axis(axis), 1);

        /* 2. first back-off (coarse) leaves the switch: position > 20 */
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

        /* 3. slow re-seek approaches the switch again (position <= 2) */
        int slow_hit = 0;
        for (guard = 0; guard < 3000; guard++)
        {
            sim_advance_us(1000);
            if (sim_get_status(&st) && st.position_steps[axis] <= 2)
            {
                slow_hit = 1;
                break;
            }
        }
        if (!slow_hit)
        {
            return 0;
        }
        sim_set_fault(sim_limit_fault_for_axis(axis), 1);

        /* 4. final back-off moves away from the switch: position > 10 */
        int final_backed_off = 0;
        for (guard = 0; guard < 3000; guard++)
        {
            sim_advance_us(1000);
            if (sim_get_status(&st) && st.position_steps[axis] > 10)
            {
                final_backed_off = 1;
                break;
            }
        }
        if (!final_backed_off)
        {
            return 0;
        }
        sim_set_fault(sim_limit_fault_for_axis(axis), 0);

        /* 5. axis homed */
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
