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
 * Issue #44 / simulator #18: jerk-limited S-curve profile.
 * 0.625 mm @ F12000 = 800 steps at 256000 steps/s (cruise period 4 us).
 * The acceleration ramp starts with zero acceleration and is slew-limited by
 * the jerk limit: the first step interval is long and increases smoothly
 * toward cruise instead of jumping straight to a constant-acceleration ramp.
 * Positions are exact, pulses stay within the width limits and the total move
 * time includes the S-curve ramp overhead.
 */
static void s_curve_profile_continuity_and_timing(void)
{
    rt_status_t st;
    const uint32_t min_a = 200000U * 1280U; /* PLANNER_MAX_ACCEL_MM_S2 */

    sim_reset();
    CHECK_STR_EQ(sim_cmd("ADD:G1 X625 F12000;"), "OK:ADD [G1 X625 F12000;]\r\n");
    sim_step_trace_reset(0);
    CHECK_STR_EQ(sim_cmd("RUN;"), "OK:RUN\r\n");

    /* enable settle (500 ms) + DIR setup (2 ms) */
    sim_advance_us(503000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 1);

    sim_advance_us(15000);
    CHECK_EQ(sim_get_status(&st), 1);
    CHECK_EQ(st.busy, 0);
    CHECK_EQ(st.position_um[AXIS_X], 625);
    CHECK_EQ(st.position_steps[AXIS_X], 800);
    CHECK_EQ(sim_step_edges(0), 800);

    /* STEP pulse widths stay valid even at the 4 us cruise period */
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
    CHECK_EQ(sim_step_last_pulse_width_us(0), 10);

    /* period log: 799 intervals for 800 steps */
    const uint32_t n = sim_step_period_count(0);
    CHECK(n >= 790U && n <= 800U);

    const uint64_t cruise = sim_step_min_period_us(0);
    CHECK_EQ(cruise, 4);

    /* S-curve start: slow and smooth acceleration from zero (jerk limited).
       A trapezoidal ramp would already be at ~36 us on the second step. */
    CHECK(sim_step_period_us_at(0, 0) >= 50ULL);
    CHECK(sim_step_period_us_at(0, 1) < sim_step_period_us_at(0, 0));
    CHECK(sim_step_period_us_at(0, 1) >= 38ULL);
    CHECK(sim_step_first_period_us(0) > cruise * 2ULL);
    CHECK(sim_step_last_period_us(0) > cruise * 2ULL);
    CHECK(sim_step_max_period_us(0) >= sim_step_last_period_us(0));

    /* Find the cruise region and verify monotonic acceleration/deceleration:
       periods shrink smoothly up to cruise (bounded change per step, no
       abrupt jump or oscillation) and grow again toward the stop. */
    int first_cruise = -1;
    int last_cruise = -1;
    for (uint32_t i = 0; i < n; i++)
    {
        if (sim_step_period_us_at(0, i) == cruise)
        {
            if (first_cruise < 0)
            {
                first_cruise = (int)i;
            }
            last_cruise = (int)i;
        }
    }

    CHECK(first_cruise >= 80);  /* jerk-limited ramp takes many steps */
    CHECK(last_cruise > first_cruise + 100); /* long cruise phase */

    for (int i = 0; i < first_cruise; i++)
    {
        const uint64_t p0 = sim_step_period_us_at(0, (uint32_t)i);
        const uint64_t p1 = sim_step_period_us_at(0, (uint32_t)(i + 1));
        CHECK(p1 <= p0);
        CHECK((p0 - p1) <= (p0 / 4ULL) + 1ULL);
    }
    for (int i = last_cruise; i + 1 < (int)n; i++)
    {
        const uint64_t p0 = sim_step_period_us_at(0, (uint32_t)i);
        const uint64_t p1 = sim_step_period_us_at(0, (uint32_t)(i + 1));
        CHECK(p1 >= p0);
    }

    /* Acceleration continuity at low speed (period >= 20 us): the first v^2
       increment is clearly smaller than a later one, and no increment
       exceeds the acceleration limit plus the integer-period rounding error. */
    uint64_t first_delta = 0;
    uint64_t max_delta = 0;
    uint64_t prev_v2 = 0;
    int have_prev = 0;

    for (uint32_t i = 0; i < n && i < 256U; i++)
    {
        const uint64_t p = sim_step_period_us_at(0, i);

        if (p < 20ULL)
        {
            continue;
        }

        /* speed^2 scaled by 1e12 / p^2 (proportional to steps/s^2) */
        const uint64_t v2 = (1000000000000ULL) / (p * p);
        if (have_prev)
        {
            const uint64_t delta = (v2 > prev_v2) ? (v2 - prev_v2) : 0U;
            /* 2*a = 512e6; period rounding adds up to ~2.5e8 at 20 us */
            CHECK(delta <= (uint64_t)2U * min_a + 300000000ULL);
            if (first_delta == 0U)
            {
                first_delta = delta;
            }
            if (delta > max_delta)
            {
                max_delta = delta;
            }
        }
        prev_v2 = v2;
        have_prev = 1;
    }

    CHECK(first_delta > 0U);
    CHECK(max_delta > 0U);
    CHECK(first_delta * 2ULL < max_delta);

    /* move time: ~4.17 ms with S-curve ramps vs ~4.0 ms trapezoidal */
    const uint64_t duration =
        sim_hal.gpioe_trace[8].last_rise_us - sim_step_first_rise_us(0);
    CHECK(duration >= 4000ULL && duration <= 4400ULL);
    CHECK_EQ(sim_hal.delay_calls, 0);
}

/* Many short buffered moves still stream at >= 100 lines/s with S-curve ramps. */
static void s_curve_short_segments_throughput(void)
{
    rt_status_t st;
    char line[64];

    sim_reset();
    /* warm-up: enable drivers and let settle + DIR setup pass */
    sim_cmd("GC:G0 X10;");
    sim_advance_ms(520);
    for (int i = 0; i < 100; i++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        if (strstr(sim_usb_tx_data(), "STATUS:IDLE") != 0)
        {
            break;
        }
    }

    sim_cmd("ADD:G91;");
    for (int i = 0; i < 31; i++)
    {
        snprintf(line, sizeof(line), "ADD:G1 X1000 F6000;");
        sim_cmd(line);
    }

    sim_usb_tx_clear();
    sim_usb_send_line("RUN;");
    sim_advance_us(2000);
    CHECK(sim_usb_tx_contains("OK:RUN"));

    const uint64_t t0 = sim_now_us();
    uint64_t t_end = 0;
    for (int i = 0; i < 500000; i++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        if (strstr(sim_usb_tx_data(), "STATUS:IDLE") != 0)
        {
            t_end = sim_now_us();
            break;
        }
    }

    CHECK_EQ(sim_get_status(&st), 1);
    const double total_ms = (double)(t_end - t0) / 1000.0;
    const double per_line_ms = total_ms / 32.0;

    CHECK(t_end > t0);
    CHECK(per_line_ms > 0.0);
    CHECK((1000.0 / per_line_ms) >= 100.0);
    CHECK_EQ(st.position_steps[AXIS_X], (int32_t)((10LL * 6400LL + 2500LL) / 5000LL) + 31 * 1280);
    CHECK(sim_step_min_pulse_width_us(0) >= 4);
    CHECK(sim_step_max_pulse_width_us(0) <= 10);
}

int main(void)
{
    RUN_TEST(s_curve_profile_continuity_and_timing);
    RUN_TEST(s_curve_short_segments_throughput);

    return test_summary("sim_scurve");
}
