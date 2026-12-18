#ifndef SIM_HAL_H
#define SIM_HAL_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#define SIM_GPIO_PIN_COUNT 16
#define SIM_PIN_PERIOD_LOG_LEN 1024U

typedef struct
{
    uint32_t transitions;
    uint32_t rising_edges;
    uint32_t falling_edges;
    int level;

    uint64_t first_rise_us;
    uint64_t last_rise_us;

    uint64_t last_pulse_width_us;
    uint64_t min_pulse_width_us;
    uint64_t max_pulse_width_us;
    uint32_t pulse_width_samples;

    /* STEP step-to-step intervals (rising edge to next rising edge) */
    uint64_t first_period_us;
    uint64_t last_period_us;
    uint64_t min_period_us;
    uint64_t max_period_us;
    uint32_t period_samples;
    /* first SIM_PIN_PERIOD_LOG_LEN step intervals (us) for profile tests */
    uint32_t period_log[SIM_PIN_PERIOD_LOG_LEN];
    uint32_t period_log_count;
} sim_pin_trace_t;

typedef struct
{
    /* timer registers: index 0 = TIM1 (step timing), 1 = TIM2 (pulse width) */
    uint32_t tim_arr[2];
    uint32_t tim_cnt[2];
    int tim_running[2];
    uint64_t tim_next_event_us[2];
    int tim_start_calls[2];
    int tim_stop_calls[2];
    int irq_calls[2];

    /* virtual clock (microseconds; both timers are assumed to tick at 1 MHz) */
    uint64_t now_us;
    uint32_t delay_calls;
    uint64_t delay_total_us;

    uint32_t gpioe_out;
    uint32_t gpioa_out;
    uint32_t gpioe_in;  /* injected input levels (default: pull-up high) */
    uint32_t gpioa_in;

    /* TIM3 spindle PWM model (channel 1) */
    int pwm_running;
    uint32_t pwm_compare;

    sim_pin_trace_t gpioe_trace[SIM_GPIO_PIN_COUNT];
    sim_pin_trace_t gpioa_trace[SIM_GPIO_PIN_COUNT];
} sim_hal_state_t;

extern sim_hal_state_t sim_hal;

void sim_hal_reset(void);

/* Drives an external input level on a GPIO pin (independent of output latch). */
void sim_hal_set_input(GPIO_TypeDef *GPIOx, uint16_t pin, int level);

#endif /* SIM_HAL_H */
