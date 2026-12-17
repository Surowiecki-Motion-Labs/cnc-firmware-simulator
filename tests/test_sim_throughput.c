#include "test_util.h"
#include "sim_firmware.h"

#include <string.h>

/*
 * Steady-state throughput measurement for buffered programs.
 * A warm-up move enables/settles the drivers once (cold start costs 500 ms + 2 ms),
 * then a program of incremental G1 lines is timed until STATUS reports IDLE.
 */

static void sim_cmd(const char *line)
{
    sim_usb_tx_clear();
    sim_usb_send_line(line);
    sim_advance_us(2000);
}

static void wait_for_idle(void)
{
    for (int i = 0; i < 200000; i++)
    {
        sim_usb_tx_clear();
        sim_usb_send_line("STATUS;");
        sim_advance_us(1000);
        if (strstr(sim_usb_tx_data(), "STATUS:IDLE") != 0)
        {
            return;
        }
    }
}

typedef struct
{
    double total_ms;
    double per_line_ms;
    double lines_per_sec;
    int32_t final_steps;
    uint64_t edges;
    uint64_t min_pulse_width_us;
    uint64_t max_pulse_width_us;
} throughput_result_t;

static throughput_result_t measure_case(int dx_um, int feed, int lines)
{
    char line[64];
    throughput_result_t out;
    rt_status_t st;

    memset(&out, 0, sizeof(out));

    sim_reset();

    /* warm-up: enable drivers and let the 500 ms settle + 2 ms DIR setup pass */
    sim_cmd("GC:G0 X10;");
    sim_advance_ms(520);
    wait_for_idle();

    sim_cmd("ADD:G91;");
    for (int i = 0; i < lines; i++)
    {
        snprintf(line, sizeof(line), "ADD:G1 X%d F%d;", dx_um, feed);
        sim_cmd(line);
    }

    sim_usb_tx_clear();
    sim_usb_send_line("RUN;");
    sim_advance_us(2000);
    if (!sim_usb_tx_contains("OK:RUN"))
    {
        return out;
    }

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

    sim_get_status(&st);

    out.total_ms = (double)(t_end - t0) / 1000.0;
    out.per_line_ms = out.total_ms / (double)(lines + 1);
    out.lines_per_sec = (out.per_line_ms > 0.0) ? (1000.0 / out.per_line_ms) : 0.0;
    out.final_steps = st.position_steps[AXIS_X];
    out.edges = sim_step_edges(0);
    out.min_pulse_width_us = sim_step_min_pulse_width_us(0);
    out.max_pulse_width_us = sim_step_max_pulse_width_us(0);

    printf("  [bench] dx=%4d um F%-5d: %7.2f ms total, %6.3f ms/line => %6.1f lines/s (steps=%ld, pulses=%llu, width=%llu..%llu us)\n",
           dx_um, feed, out.total_ms, out.per_line_ms, out.lines_per_sec,
           (long)out.final_steps, (unsigned long long)out.edges,
           (unsigned long long)out.min_pulse_width_us,
           (unsigned long long)out.max_pulse_width_us);

    return out;
}

static int32_t expected_steps(int dx_um, int lines)
{
    /* warm-up moved X to 10 um; incremental moves accumulate on top of that */
    const int64_t total_um = 10LL + (int64_t)dx_um * (int64_t)lines;
    return (int32_t)((total_um * 6400LL + 2500LL) / 5000LL);
}

static void tiny_segments_are_overhead_bound(void)
{
    /* 0.01 mm @ F600: ~1 ms motion + ~2 ms overhead per line */
    throughput_result_t r = measure_case(10, 600, 31);

    CHECK_EQ(r.final_steps, expected_steps(10, 31));
    CHECK_EQ(r.edges, (uint64_t)expected_steps(10, 31));
    /* ~1 ms motion per line: pipelining removed the per-line overhead */
    CHECK(r.lines_per_sec >= 500.0);
    CHECK_EQ(r.min_pulse_width_us, 10);
    CHECK_EQ(r.max_pulse_width_us, 10);
}

static void medium_segments_meet_baseline(void)
{
    /* 0.10 mm @ F600: ~10 ms motion per line */
    throughput_result_t r = measure_case(100, 600, 31);

    CHECK_EQ(r.final_steps, expected_steps(100, 31));
    CHECK_EQ(r.edges, (uint64_t)expected_steps(100, 31));
    CHECK(r.lines_per_sec >= 95.0);
    CHECK_EQ(r.min_pulse_width_us, 10);
    CHECK_EQ(r.max_pulse_width_us, 10);
}

static void fast_segments_meet_baseline(void)
{
    /* 0.50 mm @ F6000 (100 mm/s): 640 steps * 8 us = 5.12 ms motion */
    throughput_result_t r = measure_case(500, 6000, 31);

    CHECK_EQ(r.final_steps, expected_steps(500, 31));
    CHECK_EQ(r.edges, (uint64_t)expected_steps(500, 31));
    CHECK(r.lines_per_sec >= 150.0);
    /* at F6000 the 10 us pulse is bounded by the 8 us step period */
    CHECK(r.min_pulse_width_us >= 8);
    CHECK(r.max_pulse_width_us <= 10);
}

static void long_fast_segments_baseline(void)
{
    /* 1.00 mm @ F6000: 10.24 ms motion; pipelined target >= 100 lines/s */
    throughput_result_t r = measure_case(1000, 6000, 31);

    CHECK_EQ(r.final_steps, expected_steps(1000, 31));
    CHECK_EQ(r.edges, (uint64_t)expected_steps(1000, 31));
    CHECK(r.lines_per_sec >= 100.0);
    CHECK(r.min_pulse_width_us >= 8);
    CHECK(r.max_pulse_width_us <= 10);
}

static void very_fast_segments_meet_target(void)
{
    /* 1.00 mm @ F12000 (200 mm/s): period 4 us -> 5.12 ms motion per line */
    throughput_result_t r = measure_case(1000, 12000, 31);

    CHECK_EQ(r.final_steps, expected_steps(1000, 31));
    CHECK_EQ(r.edges, (uint64_t)expected_steps(1000, 31));
    CHECK(r.lines_per_sec >= 150.0);
    /* pulse width is bounded by the 4 us step period at this feed */
    CHECK(r.min_pulse_width_us >= 4);
    CHECK(r.max_pulse_width_us <= 10);
}

static void usbd_tx_busy_model(void)
{
    sim_reset();
    sim_usbd_set_tx_busy_us(500);

    sim_usb_tx_clear();
    sim_usb_send_line("VER;");
    sim_advance_us(200);

    /* first packet was handed to the USB engine and captured, link still busy */
    CHECK(sim_usb_tx_contains("VER:"));
    CHECK_EQ(sim_usbd_tx_busy(), 1);

    sim_advance_us(500); /* > 500 us after transmit: busy clears */
    CHECK_EQ(sim_usbd_tx_busy(), 0);

    /* link accepts another response once the transfer finished */
    sim_usb_tx_clear();
    sim_usb_send_line("VER;");
    sim_advance_us(300);
    CHECK(sim_usb_tx_contains("VER:"));
    CHECK_EQ(sim_usbd_tx_busy(), 1);
    sim_advance_us(1000);
    CHECK_EQ(sim_usbd_tx_busy(), 0);

    sim_usbd_set_tx_busy_us(0);
}

static int count_occurrences(const char *haystack, const char *needle)
{
    int count = 0;
    const char *p = haystack;

    while (p != 0 && (p = strstr(p, needle)) != 0)
    {
        count++;
        p += strlen(needle);
    }

    return count;
}

/*
 * Issue #32: responses must be queued in the non-blocking TX ring while the
 * CDC IN endpoint is busy and delivered in order once it frees up.
 */
static void burst_responses_survive_usb_tx_busy(void)
{
    static const char burst[] = "VER;\r\nVER;\r\nVER;\r\nVER;\r\n";

    sim_reset();
    sim_usbd_set_tx_busy_us(1000); /* each IN transfer occupies the endpoint 1 ms */

    sim_usb_tx_clear();
    sim_usb_receive((const uint8_t *)burst, (uint32_t)(sizeof(burst) - 1U));

    /* give the main loop a chance to parse only: first packet in flight */
    sim_advance_us(100);
    CHECK_EQ(count_occurrences(sim_usb_tx_data(), "VER:"), 1);
    CHECK_EQ(sim_usbd_tx_busy(), 1);

    /* remaining three responses are queued and drained as the endpoint frees */
    sim_advance_us(5000);
    CHECK_EQ(count_occurrences(sim_usb_tx_data(), "VER:"), 4);
    CHECK_EQ(sim_usbd_tx_busy(), 0);

    /* nothing was blocked or lost: the firmware still answers new commands */
    sim_usb_tx_clear();
    sim_usb_send_line("VER;");
    sim_advance_us(1500);
    CHECK_EQ(count_occurrences(sim_usb_tx_data(), "VER:"), 1);

    sim_usbd_set_tx_busy_us(0);
}

int main(void)
{
    RUN_TEST(tiny_segments_are_overhead_bound);
    RUN_TEST(medium_segments_meet_baseline);
    RUN_TEST(fast_segments_meet_baseline);
    RUN_TEST(long_fast_segments_baseline);
    RUN_TEST(very_fast_segments_meet_target);
    RUN_TEST(usbd_tx_busy_model);
    RUN_TEST(burst_responses_survive_usb_tx_busy);

    return test_summary("sim_throughput");
}
