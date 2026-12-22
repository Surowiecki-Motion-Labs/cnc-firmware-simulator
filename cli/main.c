#include "sim_firmware.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef CNC_SIM_VERSION
#define CNC_SIM_VERSION "0.0.0"
#endif

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
typedef SOCKET sim_socket_t;
#define SIM_INVALID_SOCKET INVALID_SOCKET
#define sim_close_socket closesocket
static int sim_socket_init(void)
{
    WSADATA wsa;
    return WSAStartup(MAKEWORD(2, 2), &wsa) == 0;
}
static void sim_socket_cleanup(void)
{
    WSACleanup();
}
static uint64_t sim_wall_ms(void)
{
    return (uint64_t)GetTickCount64();
}
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
typedef int sim_socket_t;
#define SIM_INVALID_SOCKET (-1)
#define sim_close_socket close
static int sim_socket_init(void)
{
    return 1;
}
static void sim_socket_cleanup(void)
{
}
static uint64_t sim_wall_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
        return 0U;
    }
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}
#endif

typedef struct
{
    FILE *file;
    sim_socket_t socket_fd;
} sim_output_t;

static void output_write(sim_output_t *out, const char *data, size_t len)
{
    if (out == NULL || data == NULL || len == 0U)
    {
        return;
    }

    if (out->file != NULL)
    {
        fwrite(data, 1U, len, out->file);
        fflush(out->file);
        return;
    }

    if (out->socket_fd != SIM_INVALID_SOCKET)
    {
        size_t sent = 0U;

        while (sent < len)
        {
            const int n = (int)send(out->socket_fd, data + sent, (int)(len - sent), 0);
            if (n <= 0)
            {
                break;
            }
            sent += (size_t)n;
        }
    }
}

static void output_printf(sim_output_t *out, const char *fmt, ...)
{
    char buf[4096];
    va_list args;
    int len;

    va_start(args, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len <= 0)
    {
        return;
    }

    if ((size_t)len >= sizeof(buf))
    {
        len = (int)(sizeof(buf) - 1U);
    }

    output_write(out, buf, (size_t)len);
}

static void print_usage(sim_output_t *out)
{
    output_printf(out,
           "cnc-sim " CNC_SIM_VERSION " - host simulator for the STM32H755 CNC firmware (firmware 1.x)\n"
           "\n"
           "Usage: cnc-sim [--script FILE] [--tcp PORT]\n"
           "\n"
           "Input lines:\n"
           "  <protocol command>   sent to the firmware as a USB CDC line, e.g. VER;, STATUS;,\n"
           "                       ADD:G1 X10000 F600;, RUN;, RTSTATUS;, GC:M3 S6000;\n"
           "  @advance <ms>        advance virtual time by <ms> milliseconds\n"
           "  @reset               reset the simulated machine\n"
           "  @status              print simulated hardware state (positions, pulses, GPIO)\n"
           "  @help                this text\n"
           "\n"
           "Modes:\n"
           "  (default)            read commands from stdin\n"
           "  --script FILE        read commands from FILE\n"
           "  --tcp PORT           listen on tcp://127.0.0.1:PORT; the text protocol is the same;\n"
           "                       sequential clients are accepted and machine state persists\n"
           "                       across reconnects (use with the HMI simulator bridge)\n"
           "\n"
           "Example session:\n"
           "  ADD:G1 X10000 F600;\n"
           "  RUN;\n"
           "  @advance 600\n"
           "  RTSTATUS;\n"
           "  @advance 1000\n"
           "  RTSTATUS;\n");
}

static void print_hw_state(sim_output_t *out)
{
    rt_status_t st;

    if (!sim_get_status(&st))
    {
        output_printf(out, "[sim] status unavailable\n");
        return;
    }

    output_printf(out,
           "[sim] t=%llu us | XU=%ld YU=%ld ZU=%ld | steps X=%ld Y=%ld Z=%ld | busy=%u alarm=%u estop=%u | homed=%u%u%u all=%u | feed base=%lu eff=%lu ovr=%u | spindle on=%u base=%ld eff=%ld ovr=%u | step_pulses X=%llu Y=%llu Z=%llu | ena=%s | last_step_width X=%llu us\n",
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

static void process_line(char *line, sim_output_t *out)
{
    unsigned int ms = 0;

    trim_line(line);

    if (line[0] == '\0')
    {
        return;
    }

    if (strcmp(line, "@reset") == 0)
    {
        sim_reset();
        output_printf(out, "[sim] reset\n");
    }
    else if (strcmp(line, "@status") == 0)
    {
        print_hw_state(out);
    }
    else if (strcmp(line, "@help") == 0)
    {
        print_usage(out);
    }
    else if (sscanf(line, "@advance %u", &ms) == 1)
    {
        sim_advance_ms((uint32_t)ms);
        if (sim_usb_tx_len() > 0)
        {
            output_write(out, sim_usb_tx_data(), sim_usb_tx_len());
            sim_usb_tx_clear();
        }
        output_printf(out, "[sim] advanced %u ms (t=%llu us)\n",
                      ms, (unsigned long long)sim_now_us());
    }
    else
    {
        sim_usb_tx_clear();
        sim_usb_send_line(line);
        sim_advance_us(2000);
        if (sim_usb_tx_len() > 0)
        {
            output_write(out, sim_usb_tx_data(), sim_usb_tx_len());
            sim_usb_tx_clear();
        }
    }
}

typedef struct
{
    sim_socket_t socket_fd;
    char buf[4096];
    size_t len;
    int eof;
} line_reader_t;

static int sim_socket_readable(sim_socket_t fd, int timeout_ms)
{
    fd_set set;
    struct timeval tv;

    if (fd == SIM_INVALID_SOCKET || timeout_ms < 0)
    {
        return 0;
    }

    FD_ZERO(&set);
    FD_SET(fd, &set);
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

#ifdef _WIN32
    const int ready = select(0, &set, NULL, NULL, &tv);
#else
    const int ready = select((int)fd + 1, &set, NULL, NULL, &tv);
#endif
    if (ready <= 0)
    {
        return 0;
    }

#ifdef _WIN32
    return FD_ISSET(fd, &set) ? 1 : 0;
#else
    return FD_ISSET((int)fd, &set) ? 1 : 0;
#endif
}

/* Returns 1 for a line, 0 at EOF, -1 when no data arrived within timeout_ms. */
static int reader_next_line(line_reader_t *reader, char *line, size_t cap,
                            int timeout_ms)
{
    for (;;)
    {
        for (size_t i = 0; i < reader->len; i++)
        {
            if (reader->buf[i] == '\n')
            {
                const size_t n = i;
                const size_t copy = (n < cap - 1U) ? n : (cap - 1U);
                memcpy(line, reader->buf, copy);
                line[copy] = '\0';
                memmove(reader->buf, reader->buf + n + 1U, reader->len - n - 1U);
                reader->len -= (n + 1U);
                return 1;
            }
        }

        if (reader->len >= sizeof(reader->buf) - 1U)
        {
            const size_t copy = (reader->len < cap - 1U) ? reader->len : (cap - 1U);
            memcpy(line, reader->buf, copy);
            line[copy] = '\0';
            reader->len = 0U;
            return 1;
        }

        if (reader->eof)
        {
            if (reader->len > 0U)
            {
                const size_t copy = (reader->len < cap - 1U) ? reader->len : (cap - 1U);
                memcpy(line, reader->buf, copy);
                line[copy] = '\0';
                reader->len = 0U;
                return 1;
            }
            return 0;
        }

        if (!sim_socket_readable(reader->socket_fd, timeout_ms))
        {
            return -1;
        }

        {
            const int n = (int)recv(reader->socket_fd,
                                    reader->buf + reader->len,
                                    (int)(sizeof(reader->buf) - reader->len),
                                    0);
            if (n <= 0)
            {
                reader->eof = 1;
            }
            else
            {
                reader->len += (size_t)n;
            }
        }
    }
}

static int run_tcp_server(unsigned int port)
{
    sim_output_t stdout_out = { stdout, SIM_INVALID_SOCKET };
    sim_socket_t listen_fd;
    struct sockaddr_in addr;
    int reuse = 1;

    if (!sim_socket_init())
    {
        fprintf(stderr, "cnc-sim: socket init failed\n");
        return 1;
    }

    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd == SIM_INVALID_SOCKET)
    {
        fprintf(stderr, "cnc-sim: socket() failed\n");
        sim_socket_cleanup();
        return 1;
    }

    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&reuse, sizeof(reuse));

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((unsigned short)port);

    if (bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        fprintf(stderr, "cnc-sim: bind 127.0.0.1:%u failed\n", port);
        sim_close_socket(listen_fd);
        sim_socket_cleanup();
        return 1;
    }

    if (listen(listen_fd, 4) != 0)
    {
        fprintf(stderr, "cnc-sim: listen failed\n");
        sim_close_socket(listen_fd);
        sim_socket_cleanup();
        return 1;
    }

    output_printf(&stdout_out, "[sim] listening on tcp://127.0.0.1:%u\n", port);
    sim_reset();

    for (;;)
    {
        sim_socket_t client = accept(listen_fd, NULL, NULL);
        if (client == SIM_INVALID_SOCKET)
        {
            continue;
        }

        output_printf(&stdout_out, "[sim] client connected\n");

        sim_output_t client_out = { NULL, client };
        line_reader_t reader;
        char line[1024];

        memset(&reader, 0, sizeof(reader));
        reader.socket_fd = client;
        uint64_t last_wall_ms = sim_wall_ms();

        for (;;)
        {
            const int r = reader_next_line(&reader, line, sizeof(line), 5);
            if (r < 0)
            {
                /* No input from the HMI: advance the virtual machine in
                   real time so motion/program progress is visible over TCP. */
                const uint64_t now_wall_ms = sim_wall_ms();
                if (now_wall_ms > last_wall_ms)
                {
                    uint64_t delta = now_wall_ms - last_wall_ms;
                    while (delta > 0U)
                    {
                        const uint32_t step =
                            (delta > 1000U) ? 1000U : (uint32_t)delta;
                        sim_advance_ms(step);
                        delta -= step;
                    }
                    last_wall_ms = now_wall_ms;
                }
                continue;
            }
            if (r == 0)
            {
                break;
            }
            process_line(line, &client_out);
            last_wall_ms = sim_wall_ms();
        }

        sim_close_socket(client);
        output_printf(&stdout_out, "[sim] client disconnected\n");
    }

    /* unreachable */
    sim_close_socket(listen_fd);
    sim_socket_cleanup();
    return 0;
}

int main(int argc, char *argv[])
{
    FILE *in = stdin;
    const char *script_path = NULL;
    int tcp_mode = 0;
    unsigned int tcp_port = 0;

    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0)
        {
            sim_output_t out = { stdout, SIM_INVALID_SOCKET };
            print_usage(&out);
            return 0;
        }
        if (strcmp(argv[i], "--version") == 0)
        {
            printf("cnc-sim %s\n", CNC_SIM_VERSION);
            return 0;
        }
        if (strcmp(argv[i], "--script") == 0 && i + 1 < argc)
        {
            script_path = argv[++i];
            continue;
        }
        if (strcmp(argv[i], "--tcp") == 0 && i + 1 < argc)
        {
            tcp_mode = 1;
            tcp_port = (unsigned int)strtoul(argv[++i], NULL, 10);
            if (tcp_port == 0U || tcp_port > 65535U)
            {
                fprintf(stderr, "cnc-sim: invalid TCP port\n");
                return 2;
            }
            continue;
        }
        fprintf(stderr, "cnc-sim: unknown argument '%s' (try --help)\n", argv[i]);
        return 2;
    }

    if (tcp_mode)
    {
        return run_tcp_server(tcp_port);
    }

    if (script_path != NULL)
    {
        in = fopen(script_path, "r");
        if (in == NULL)
        {
            fprintf(stderr, "cnc-sim: cannot open script '%s'\n", script_path);
            return 1;
        }
    }

    sim_output_t out = { stdout, SIM_INVALID_SOCKET };
    sim_reset();

    char line[512];
    while (fgets(line, sizeof(line), in) != NULL)
    {
        process_line(line, &out);
    }

    if (in != stdin && in != NULL)
    {
        fclose(in);
    }

    return 0;
}
