#include "sim_firmware.h"

#include "ipc_mailbox.h"
#include "ipc_cm7.h"
#include "usbd_cdc.h"
#include "main.h"
#include "config_cm4.h"

#include <string.h>

/* Host storage for the shared-memory mailbox (IPC_MAILBOX_HOST_TEST). */
ipc_mailbox_t g_ipc_mailbox_host;

/* Renamed firmware entry points (CMake renames app_init/app_run per core). */
extern void cm7_app_init(void);
extern void cm7_app_run(void);
extern void cm4_app_init(void);
extern void cm4_app_run(void);

/* From CM7/USB_DEVICE/App/usbd_cdc_if.c */
extern void usb_cdc_poll(void);
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;

extern void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#define SIM_LOOP_PERIOD_US 100ULL
#define SIM_TX_BUF_SIZE    16384U

static uint64_t next_cm4_us;
static uint64_t next_cm7_us;

static char tx_buf[SIM_TX_BUF_SIZE];
static size_t tx_len;

void sim_usb_tx_capture(const char *data, size_t len)
{
    size_t space;

    if (data == 0 || len == 0U)
    {
        return;
    }

    if (tx_len >= (SIM_TX_BUF_SIZE - 1U))
    {
        return;
    }

    space = (SIM_TX_BUF_SIZE - 1U) - tx_len;
    if (len > space)
    {
        len = space;
    }

    memcpy(&tx_buf[tx_len], data, len);
    tx_len += len;
    tx_buf[tx_len] = '\0';
}

const char *sim_usb_tx_data(void)
{
    return tx_buf;
}

size_t sim_usb_tx_len(void)
{
    return tx_len;
}

void sim_usb_tx_clear(void)
{
    tx_len = 0U;
    tx_buf[0] = '\0';
}

int sim_usb_tx_contains(const char *needle)
{
    if (needle == 0)
    {
        return 0;
    }

    return strstr(tx_buf, needle) != 0;
}

void sim_reset(void)
{
    sim_hal_reset();
    sim_usb_tx_clear();

    next_cm4_us = 0U;
    next_cm7_us = 0U;

    sim_usbd_stub_init();
    cm4_app_init();
    cm7_app_init();

    /* CDC_Init_FS -> usb_rx_init() */
    USBD_Interface_fops_FS.Init();
}

void sim_usb_receive(const uint8_t *data, uint32_t len)
{
    uint32_t length = len;

    if (data == 0 || len == 0U)
    {
        return;
    }

    USBD_Interface_fops_FS.Receive((uint8_t *)(uintptr_t)data, &length);
}

void sim_usb_send_line(const char *line)
{
    char buf[256];
    size_t n;

    if (line == 0)
    {
        return;
    }

    n = strlen(line);
    if (n > (sizeof(buf) - 3U))
    {
        n = sizeof(buf) - 3U;
    }

    memcpy(buf, line, n);
    buf[n] = '\r';
    buf[n + 1U] = '\n';

    sim_usb_receive((const uint8_t *)buf, (uint32_t)(n + 2U));
}

static void sim_service_loops(uint64_t now_us)
{
    if (next_cm4_us <= now_us)
    {
        cm4_app_run();
        next_cm4_us += SIM_LOOP_PERIOD_US;
        if (next_cm4_us <= now_us)
        {
            next_cm4_us = now_us + SIM_LOOP_PERIOD_US;
        }
    }

    if (next_cm7_us <= now_us)
    {
        cm7_app_run();
        usb_cdc_poll();
        next_cm7_us += SIM_LOOP_PERIOD_US;
        if (next_cm7_us <= now_us)
        {
            next_cm7_us = now_us + SIM_LOOP_PERIOD_US;
        }
    }
}

void sim_advance_us(uint64_t duration_us)
{
    const uint64_t end_us = sim_hal.now_us + duration_us;

    while (sim_hal.now_us < end_us)
    {
        uint64_t next = end_us;

        if (next_cm4_us < next) { next = next_cm4_us; }
        if (next_cm7_us < next) { next = next_cm7_us; }
        if (sim_hal.tim_running[0] && sim_hal.tim_next_event_us[0] < next) { next = sim_hal.tim_next_event_us[0]; }
        if (sim_hal.tim_running[1] && sim_hal.tim_next_event_us[1] < next) { next = sim_hal.tim_next_event_us[1]; }

        sim_hal.now_us = next;
        sim_usbd_poll(sim_hal.now_us);

        if (sim_hal.tim_running[0] && sim_hal.tim_next_event_us[0] <= sim_hal.now_us)
        {
            sim_hal.irq_calls[0]++;
            HAL_TIM_PeriodElapsedCallback(&htim1);
            if (sim_hal.tim_running[0])
            {
                sim_hal.tim_next_event_us[0] = sim_hal.now_us + (uint64_t)sim_hal.tim_arr[0] + 1ULL;
            }
        }

        if (sim_hal.tim_running[1] && sim_hal.tim_next_event_us[1] <= sim_hal.now_us)
        {
            sim_hal.irq_calls[1]++;
            HAL_TIM_PeriodElapsedCallback(&htim2);
            if (sim_hal.tim_running[1])
            {
                sim_hal.tim_next_event_us[1] = sim_hal.now_us + (uint64_t)sim_hal.tim_arr[1] + 1ULL;
            }
        }

        sim_service_loops(sim_hal.now_us);
    }
}

void sim_advance_ms(uint32_t duration_ms)
{
    sim_advance_us((uint64_t)duration_ms * 1000ULL);
}

int sim_wait_tx_contains(const char *needle, uint32_t timeout_ms)
{
    uint32_t waited = 0U;

    for (;;)
    {
        if (sim_usb_tx_contains(needle))
        {
            return 1;
        }

        if (waited >= timeout_ms)
        {
            return 0;
        }

        uint32_t step = 1000U;
        if (step > (timeout_ms - waited))
        {
            step = timeout_ms - waited;
        }

        sim_advance_us((uint64_t)step * 1000ULL);
        waited += step;
    }
}

int sim_get_status(rt_status_t *out)
{
    return (int)ipc_cm7_read_status(out);
}

static int sim_step_pin(int axis)
{
    static const int pins[3] = { 8, 10, 12 };
    return (axis >= 0 && axis < 3) ? pins[axis] : -1;
}

static int sim_dir_pin(int axis)
{
    static const int pins[3] = { 9, 11, 13 };
    return (axis >= 0 && axis < 3) ? pins[axis] : -1;
}

uint64_t sim_step_edges(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : (uint64_t)sim_hal.gpioe_trace[pin].rising_edges;
}

uint64_t sim_step_first_rise_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].first_rise_us;
}

uint64_t sim_step_last_pulse_width_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].last_pulse_width_us;
}

uint64_t sim_step_min_pulse_width_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].min_pulse_width_us;
}

uint64_t sim_step_max_pulse_width_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].max_pulse_width_us;
}

uint64_t sim_step_first_period_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].first_period_us;
}

uint64_t sim_step_last_period_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].last_period_us;
}

uint64_t sim_step_min_period_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].min_period_us;
}

uint64_t sim_step_max_period_us(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].max_period_us;
}

uint32_t sim_step_period_count(int axis)
{
    const int pin = sim_step_pin(axis);
    return (pin < 0) ? 0U : sim_hal.gpioe_trace[pin].period_log_count;
}

uint64_t sim_step_period_us_at(int axis, uint32_t index)
{
    const int pin = sim_step_pin(axis);

    if (pin < 0 || index >= sim_hal.gpioe_trace[pin].period_log_count)
    {
        return 0U;
    }

    return (uint64_t)sim_hal.gpioe_trace[pin].period_log[index];
}

int sim_dir_level(int axis)
{
    const int pin = sim_dir_pin(axis);
    return (pin < 0) ? 0 : sim_hal.gpioe_trace[pin].level;
}

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_state;
} sim_fault_pin_t;

static const sim_fault_pin_t sim_fault_pins[SIM_FAULT_COUNT] =
{
    [SIM_FAULT_ESTOP]   = { SAFETY_ESTOP_PORT, SAFETY_ESTOP_PIN, SAFETY_ESTOP_ACTIVE_STATE },
    [SIM_FAULT_LIMIT_X] = { X_LIMIT_GPIO_Port, X_LIMIT_Pin, SAFETY_LIMIT_ACTIVE_STATE },
    [SIM_FAULT_LIMIT_Y] = { Y_LIMIT_GPIO_Port, Y_LIMIT_Pin, SAFETY_LIMIT_ACTIVE_STATE },
    [SIM_FAULT_LIMIT_Z] = { Z_LIMIT_GPIO_Port, Z_LIMIT_Pin, SAFETY_LIMIT_ACTIVE_STATE },
    [SIM_FAULT_ALARM_X] = { X_ALARM_GPIO_Port, X_ALARM_Pin, SAFETY_ALARM_ACTIVE_STATE },
    [SIM_FAULT_ALARM_Y] = { Y_ALARM_GPIO_Port, Y_ALARM_Pin, SAFETY_ALARM_ACTIVE_STATE },
    [SIM_FAULT_ALARM_Z] = { Z_ALARM_GPIO_Port, Z_ALARM_Pin, SAFETY_ALARM_ACTIVE_STATE }
};

void sim_set_fault(sim_fault_t fault, int active)
{
    if ((int)fault < 0 || fault >= SIM_FAULT_COUNT)
    {
        return;
    }

    const sim_fault_pin_t *pin = &sim_fault_pins[fault];
    const int active_level = (pin->active_state == GPIO_PIN_SET) ? 1 : 0;
    const int level = (active != 0) ? active_level : !active_level;

    sim_hal_set_input(pin->port, pin->pin, level);
}

int sim_get_fault(sim_fault_t fault)
{
    if ((int)fault < 0 || fault >= SIM_FAULT_COUNT)
    {
        return 0;
    }

    const sim_fault_pin_t *pin = &sim_fault_pins[fault];
    return (HAL_GPIO_ReadPin(pin->port, pin->pin) == pin->active_state) ? 1 : 0;
}

void sim_step_trace_reset(int axis)
{
    const int pin = sim_step_pin(axis);

    if (pin < 0)
    {
        return;
    }

    const int level = sim_hal.gpioe_trace[pin].level;
    memset(&sim_hal.gpioe_trace[pin], 0, sizeof(sim_hal.gpioe_trace[pin]));
    sim_hal.gpioe_trace[pin].level = level;
    sim_hal.gpioe_trace[pin].min_pulse_width_us = UINT64_MAX;
    sim_hal.gpioe_trace[pin].min_period_us = UINT64_MAX;
}

int sim_spindle_dir_level(void)
{
    return (sim_hal.gpioe_out & (1UL << 14)) ? 1 : 0; /* PE14 DIR: high = CW */
}

int sim_spindle_ena_active(void)
{
    return (sim_hal.gpioe_out & (1UL << 15)) ? 1 : 0; /* PE15 relay active high */
}

uint32_t sim_spindle_pwm_compare(void)
{
    return sim_hal.pwm_compare;
}

int sim_spindle_pwm_running(void)
{
    return sim_hal.pwm_running;
}

int sim_ena_active(void)
{
    /* ENA is active-low (PE7 low = drivers enabled) */
    return (sim_hal.gpioe_trace[7].level == 0) ? 1 : 0;
}

uint64_t sim_now_us(void)
{
    return sim_hal.now_us;
}
