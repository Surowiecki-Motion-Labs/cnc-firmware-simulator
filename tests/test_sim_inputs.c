#include "test_util.h"
#include "sim_firmware.h"
#include "stm32h7xx_hal.h"

static void inputs_default_high_after_reset(void)
{
    sim_reset();

    for (int pin = 0; pin < 8; pin++)
    {
        CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, (uint16_t)(1U << pin)), GPIO_PIN_SET);
    }

    CHECK_EQ(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0), GPIO_PIN_SET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6), GPIO_PIN_SET);
}

static void injection_sets_only_selected_pin(void)
{
    sim_reset();

    sim_hal_set_input(GPIOE, GPIO_PIN_3, 0);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3), GPIO_PIN_RESET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2), GPIO_PIN_SET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_4), GPIO_PIN_SET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3), GPIO_PIN_SET);

    sim_hal_set_input(GPIOA, GPIO_PIN_6, 0);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6), GPIO_PIN_RESET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_6), GPIO_PIN_SET);

    sim_hal_set_input(GPIOE, GPIO_PIN_3, 1);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3), GPIO_PIN_SET);

    /* reset restores the pull-up default */
    sim_hal_set_input(GPIOE, GPIO_PIN_0, 0);
    sim_reset();
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0), GPIO_PIN_SET);
}

static void output_writes_do_not_change_inputs(void)
{
    sim_reset();

    sim_hal_set_input(GPIOE, GPIO_PIN_0, 0);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0), GPIO_PIN_RESET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5), GPIO_PIN_SET);

    sim_hal_set_input(GPIOE, GPIO_PIN_0, 1);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0), GPIO_PIN_SET);
}

static void multi_pin_mask_reads_any_high(void)
{
    sim_reset();

    sim_hal_set_input(GPIOE, GPIO_PIN_0, 0);
    sim_hal_set_input(GPIOE, GPIO_PIN_1, 1);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0 | GPIO_PIN_1), GPIO_PIN_SET);

    sim_hal_set_input(GPIOE, GPIO_PIN_1, 0);
    CHECK_EQ(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0 | GPIO_PIN_1), GPIO_PIN_RESET);
}

static void trace_reset_while_high_ignores_partial_pulse(void)
{
    sim_reset();
    sim_hal.now_us = 0U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET); /* X_STEP high */
    sim_hal.now_us = 10U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET);
    CHECK_EQ(sim_hal.gpioe_trace[8].pulse_width_samples, 1);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);

    /* rising edge, then trace reset while the pin is still high */
    sim_hal.now_us = 20U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
    sim_step_trace_reset(0);
    sim_hal.now_us = 50020U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET);
    CHECK_EQ(sim_hal.gpioe_trace[8].pulse_width_samples, 0);
    CHECK_EQ(sim_step_min_pulse_width_us(0), UINT64_MAX);

    /* the next complete pulse is measured normally */
    sim_hal.now_us = 50100U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
    sim_hal.now_us = 50110U;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET);
    CHECK_EQ(sim_hal.gpioe_trace[8].pulse_width_samples, 1);
    CHECK_EQ(sim_step_min_pulse_width_us(0), 10);
    CHECK_EQ(sim_step_max_pulse_width_us(0), 10);
}

int main(void)
{
    RUN_TEST(inputs_default_high_after_reset);
    RUN_TEST(injection_sets_only_selected_pin);
    RUN_TEST(output_writes_do_not_change_inputs);
    RUN_TEST(multi_pin_mask_reads_any_high);
    RUN_TEST(trace_reset_while_high_ignores_partial_pulse);

    return test_summary("sim_inputs");
}
