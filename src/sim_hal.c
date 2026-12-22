#include "sim_hal.h"

#include <string.h>

GPIO_TypeDef sim_gpioa = { 0 };
GPIO_TypeDef sim_gpioe = { 1 };

TIM_TypeDef sim_tim1_instance = { 1 };
TIM_TypeDef sim_tim2_instance = { 2 };
TIM_TypeDef sim_tim3_instance = { 3 };

TIM_HandleTypeDef htim1 = { &sim_tim1_instance };
TIM_HandleTypeDef htim2 = { &sim_tim2_instance };
TIM_HandleTypeDef htim3 = { &sim_tim3_instance };

sim_hal_state_t sim_hal;

void sim_hal_reset(void)
{
    memset(&sim_hal, 0, sizeof(sim_hal));

    sim_hal.gpioe_in = 0xFFFFU; /* external pull-ups: active-low inputs idle high */
    sim_hal.gpioa_in = 0xFFFFU;

    htim1.Instance = &sim_tim1_instance;
    htim2.Instance = &sim_tim2_instance;
    htim3.Instance = &sim_tim3_instance;

    for (int i = 0; i < SIM_GPIO_PIN_COUNT; i++)
    {
        sim_hal.gpioe_trace[i].min_pulse_width_us = UINT64_MAX;
        sim_hal.gpioa_trace[i].min_pulse_width_us = UINT64_MAX;
        sim_hal.gpioe_trace[i].min_period_us = UINT64_MAX;
        sim_hal.gpioa_trace[i].min_period_us = UINT64_MAX;
    }
}

static int sim_tim_index(TIM_HandleTypeDef *htim)
{
    if (htim != 0 && htim->Instance == &sim_tim1_instance)
    {
        return 0;
    }

    return 1;
}

static void sim_trace_pin(sim_pin_trace_t *trace, int new_level, uint64_t now_us)
{
    if (new_level == trace->level)
    {
        return;
    }

    trace->transitions++;

    if (new_level != 0)
    {
        if (trace->rising_edges > 0U)
        {
            const uint64_t period = now_us - trace->last_rise_us;

            trace->last_period_us = period;
            if (trace->period_samples == 0U)
            {
                trace->first_period_us = period;
            }
            if (period < trace->min_period_us)
            {
                trace->min_period_us = period;
            }
            if (period > trace->max_period_us)
            {
                trace->max_period_us = period;
            }
            if (trace->period_log_count < SIM_PIN_PERIOD_LOG_LEN)
            {
                trace->period_log[trace->period_log_count++] =
                    (period <= (uint64_t)UINT32_MAX) ? (uint32_t)period : UINT32_MAX;
            }
            trace->period_samples++;
        }

        trace->rising_edges++;
        if (trace->rising_edges == 1U)
        {
            trace->first_rise_us = now_us;
        }
        trace->last_rise_us = now_us;
    }
    else
    {
        trace->falling_edges++;
        if (trace->rising_edges > 0U)
        {
            /* ignore the tail of a pulse whose rising edge was before a
               trace reset (the pin was high when the trace restarted) */
            const uint64_t width = now_us - trace->last_rise_us;

            trace->last_pulse_width_us = width;
            if (width < trace->min_pulse_width_us)
            {
                trace->min_pulse_width_us = width;
            }
            if (width > trace->max_pulse_width_us)
            {
                trace->max_pulse_width_us = width;
            }
            trace->pulse_width_samples++;
        }
    }

    trace->level = new_level;
}

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init)
{
    (void)GPIOx;
    (void)GPIO_Init;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    uint32_t *port_out = 0;
    sim_pin_trace_t *traces = 0;

    if (GPIOx == GPIOE)
    {
        port_out = &sim_hal.gpioe_out;
        traces = sim_hal.gpioe_trace;
    }
    else if (GPIOx == GPIOA)
    {
        port_out = &sim_hal.gpioa_out;
        traces = sim_hal.gpioa_trace;
    }
    else
    {
        return;
    }

    for (int bit = 0; bit < SIM_GPIO_PIN_COUNT; bit++)
    {
        const uint16_t mask = (uint16_t)(1U << bit);

        if ((GPIO_Pin & mask) == 0U)
        {
            continue;
        }

        const int level = (PinState == GPIO_PIN_SET) ? 1 : 0;

        if (level != 0)
        {
            *port_out |= mask;
        }
        else
        {
            *port_out &= (uint32_t)~mask;
        }

        sim_trace_pin(&traces[bit], level, sim_hal.now_us);
    }
}

void sim_hal_set_input(GPIO_TypeDef *GPIOx, uint16_t pin, int level)
{
    uint32_t *in_reg = 0;

    if (GPIOx == GPIOE)
    {
        in_reg = &sim_hal.gpioe_in;
    }
    else if (GPIOx == GPIOA)
    {
        in_reg = &sim_hal.gpioa_in;
    }
    else
    {
        return;
    }

    if (level != 0)
    {
        *in_reg |= pin;
    }
    else
    {
        *in_reg &= (uint32_t)~pin;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    uint32_t in_reg = 0U;

    if (GPIOx == GPIOE)
    {
        in_reg = sim_hal.gpioe_in;
    }
    else if (GPIOx == GPIOA)
    {
        in_reg = sim_hal.gpioa_in;
    }

    return ((in_reg & GPIO_Pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_Delay(uint32_t Delay)
{
    sim_hal.delay_calls++;
    sim_hal.delay_total_us += (uint64_t)Delay * 1000ULL;
}

uint32_t HAL_GetTick(void)
{
    return (uint32_t)(sim_hal.now_us / 1000ULL);
}

void HAL_IncTick(void)
{
    sim_hal.now_us += 1000ULL;
}

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim)
{
    const int idx = sim_tim_index(htim);

    sim_hal.tim_running[idx] = 1;
    sim_hal.tim_start_calls[idx]++;
    sim_hal.tim_next_event_us[idx] = sim_hal.now_us + (uint64_t)sim_hal.tim_arr[idx] + 1ULL;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim)
{
    const int idx = sim_tim_index(htim);

    sim_hal.tim_running[idx] = 0;
    sim_hal.tim_stop_calls[idx]++;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)htim;
    (void)Channel;
    sim_hal.pwm_running = 1;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)htim;
    (void)Channel;
    sim_hal.pwm_running = 0;
    return HAL_OK;
}

void sim_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value)
{
    (void)htim;
    (void)channel;
    sim_hal.pwm_compare = value;
}

void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim)
{
    const int idx = sim_tim_index(htim);

    sim_hal.irq_calls[idx]++;
}

void sim_hal_set_autoreload(TIM_HandleTypeDef *htim, uint32_t value)
{
    sim_hal.tim_arr[sim_tim_index(htim)] = value;
}

void sim_hal_set_counter(TIM_HandleTypeDef *htim, uint32_t value)
{
    const int idx = sim_tim_index(htim);

    sim_hal.tim_cnt[idx] = value;

    if (sim_hal.tim_running[idx] && value == 0U)
    {
        /* counter reset restarts the period with the current ARR (preload model) */
        sim_hal.tim_next_event_us[idx] = sim_hal.now_us + (uint64_t)sim_hal.tim_arr[idx] + 1ULL;
    }
}

void sim_hal_clear_flag(TIM_HandleTypeDef *htim, uint32_t flag)
{
    (void)htim;
    (void)flag;
}
