#include "sim_firmware.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void print_usage(void)
{
    printf("cnc-sim - host simulator for the STM32H755 CNC firmware (v1.3.x)\n"
           "\n"
           "Usage: cnc-sim [--script FILE]\n"
           "\n"
           "Input lines:\n"
           "  <protocol command>   sent to the firmware as a USB CDC line, e.g. VER;, STATUS;,\n"
           "                       ADD:G1 X10000 F600;, RUN;, RTSTATUS;, GC:M3 S6000;\n"
           "  @advance <ms>        advance virtual time by <ms> milliseconds\n"
           "  @reset               reset the simulated machine\n"
           "  @status              print simulated hardware state (positions, pulses, GPIO)\n"
           "  @help                this text\n"
           "\n"
           "Example session:\n"
           "  ADD:G1 X10000 F600;\n"
           "  RUN;\n"
           "  @advance 600\n"
           "  RTSTATUS;\n"
           "  @advance 1000\n"
           "  RTSTATUS;\n");
}

static void print_hw_state(void)
{
    rt_status_t st;

    if (!sim_get_status(&st))
    {
        printf("[sim] status unavailable\n");
        return;
    }

    printf("[sim] t=%llu us | XU=%ld YU=%ld ZU=%ld | steps X=%ld Y=%ld Z=%ld | busy=%u alarm=%u estop=%u | homed=%u%u%u all=%u | feed base=%lu eff=%lu ovr=%u | spindle on=%u base=%ld eff=%ld ovr=%u | step_pulses X=%llu Y=%llu Z=%llu | ena=%s | last_step_width X=%llu us\n",
           (unsigned long long)sim_now_us(),
           (long)st.position_um[AXIS_X],
           (long)st.position_um[AXIS_Y],
           (long)st.position_um[AXIS_Z],
           (long)st.position_steps[AXIS_X],
           (long)st.position_steps[AXIS_Y],
           (long)st.position_steps[AXIS_Z],
           (unsigned)st.busy,
           (unsigned)st.alarm,
           (unsigned)st.estop,
           (unsigned)st.homed[AXIS_X],
           (unsigned)st.homed[AXIS_Y],
           (unsigned)st.homed[AXIS_Z],
           (unsigned)st.all_homed,
           (unsigned long)st.base_feed,
           (unsigned long)st.effective_feed,
           (unsigned)st.feed_override_percent,
           (unsigned)st.spindle_on,
           (long)st.spindle_base_rpm,
           (long)st.spindle_effective_rpm,
           (unsigned)st.spindle_override_percent,
           (unsigned long long)sim_step_edges(0),
           (unsigned long long)sim_step_edges(1),
           (unsigned long long)sim_step_edges(2),
           sim_ena_active() ? "on" : "off",
           (unsigned long long)sim_step_last_pulse_width_us(0));
}

static void trim_line(char *line)
{
    size_t len = strlen(line);

    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r' ||
                       line[len - 1] == ' ' || line[len - 1] == '\t'))
    {
        line[--len] = '\0';
    }

    size_t start = 0;
    while (line[start] == ' ' || line[start] == '\t')
    {
        start++;
    }

    if (start > 0)
    {
        memmove(line, line + start, len - start + 1);
    }
}

int main(int argc, char *argv[])
{
    FILE *in = stdin;

    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0)
        {
            print_usage();
            return 0;
        }
        if (strcmp(argv[i], "--version") == 0)
        {
            printf("cnc-sim 0.2.0\n");
            return 0;
        }
        if (strcmp(argv[i], "--script") == 0 && i + 1 < argc)
        {
            in = fopen(argv[++i], "r");
            if (in == NULL)
            {
                fprintf(stderr, "cnc-sim: cannot open script '%s'\n", argv[i]);
                return 1;
            }
            continue;
        }
        fprintf(stderr, "cnc-sim: unknown argument '%s' (try --help)\n", argv[i]);
        return 2;
    }

    sim_reset();

    char line[512];
    while (fgets(line, sizeof(line), in) != NULL)
    {
        trim_line(line);

        if (line[0] == '\0')
        {
            continue;
        }

        unsigned int ms = 0;
        if (strcmp(line, "@reset") == 0)
        {
            sim_reset();
            printf("[sim] reset\n");
        }
        else if (strcmp(line, "@status") == 0)
        {
            print_hw_state();
        }
        else if (strcmp(line, "@help") == 0)
        {
            print_usage();
        }
        else if (sscanf(line, "@advance %u", &ms) == 1)
        {
            sim_advance_ms((uint32_t)ms);
            if (sim_usb_tx_len() > 0)
            {
                fputs(sim_usb_tx_data(), stdout);
                sim_usb_tx_clear();
            }
            printf("[sim] advanced %u ms (t=%llu us)\n", ms, (unsigned long long)sim_now_us());
        }
        else
        {
            sim_usb_tx_clear();
            sim_usb_send_line(line);
            sim_advance_us(2000);
            if (sim_usb_tx_len() > 0)
            {
                fputs(sim_usb_tx_data(), stdout);
            }
        }

        fflush(stdout);
    }

    if (in != stdin)
    {
        fclose(in);
    }

    return 0;
}
