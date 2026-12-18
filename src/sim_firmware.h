#ifndef SIM_FIRMWARE_H
#define SIM_FIRMWARE_H

#include <stddef.h>
#include <stdint.h>

#include "rt_status.h"
#include "sim_hal.h"

/*
 * Dual-core host simulator for the STM32H755 CNC firmware.
 * Compiles the real CM7 + CM4 logic on the PC and runs both cores against
 * the shared IPC mailbox with a virtual clock (timers tick at 1 MHz).
 */

void sim_reset(void);

/* Advance virtual time; TIM1/TIM2 interrupts and both main loops are serviced. */
void sim_advance_us(uint64_t duration_us);
void sim_advance_ms(uint32_t duration_ms);

/* Feed raw bytes into the real USB CDC receive callback (CDC_Receive_FS). */
void sim_usb_receive(const uint8_t *data, uint32_t len);

/* Feed one text line terminated with CRLF through the USB CDC path. */
void sim_usb_send_line(const char *line);

/* Captured CDC transmit data (responses written by the firmware). */
const char *sim_usb_tx_data(void);
size_t sim_usb_tx_len(void);
void sim_usb_tx_clear(void);
int sim_usb_tx_contains(const char *needle);

/* Advance time in 1 ms steps until needle appears in TX output or timeout. */
int sim_wait_tx_contains(const char *needle, uint32_t timeout_ms);

/* Consistent RT status snapshot published by CM4 (seqlock). */
int sim_get_status(rt_status_t *out);

/* Virtual GPIO trace queries (X/Y/Z STEP = PE8/PE10/PE12, DIR = PE9/11/13, ENA = PE7). */
uint64_t sim_step_edges(int axis);
uint64_t sim_step_first_rise_us(int axis);
uint64_t sim_step_last_pulse_width_us(int axis);
uint64_t sim_step_min_pulse_width_us(int axis);
uint64_t sim_step_max_pulse_width_us(int axis);
uint64_t sim_step_first_period_us(int axis);
uint64_t sim_step_last_period_us(int axis);
uint64_t sim_step_min_period_us(int axis);
uint64_t sim_step_max_period_us(int axis);
/* Recorded step-to-step intervals (us): count and indexed sample. */
uint32_t sim_step_period_count(int axis);
uint64_t sim_step_period_us_at(int axis, uint32_t index);
int sim_dir_level(int axis);
int sim_ena_active(void);
/* Spindle hardware outputs: TIM3 PWM compare, DIR (PE14), relay ENA (PE15). */
int sim_spindle_dir_level(void);
int sim_spindle_ena_active(void);
uint32_t sim_spindle_pwm_compare(void);
int sim_spindle_pwm_running(void);
uint64_t sim_now_us(void);

/* Reset STEP/DIR trace statistics for one axis (keeps current pin levels). */
void sim_step_trace_reset(int axis);

/* Fault inputs wired to the firmware safety inputs (active level from firmware config). */
typedef enum
{
    SIM_FAULT_ESTOP = 0,
    SIM_FAULT_LIMIT_X,
    SIM_FAULT_LIMIT_Y,
    SIM_FAULT_LIMIT_Z,
    SIM_FAULT_ALARM_X,
    SIM_FAULT_ALARM_Y,
    SIM_FAULT_ALARM_Z,
    SIM_FAULT_COUNT
} sim_fault_t;

void sim_set_fault(sim_fault_t fault, int active);
int sim_get_fault(sim_fault_t fault);

/* Internal hooks used by the USB and HAL stubs. */
void sim_usb_tx_capture(const char *data, size_t len);
void sim_usbd_stub_init(void);

/* USB CDC IN transfer time model (0 us = instant; e.g. 500 us models USBD_BUSY). */
void sim_usbd_set_tx_busy_us(uint32_t busy_us);
int sim_usbd_tx_busy(void);
void sim_usbd_poll(uint64_t now_us);

#endif /* SIM_FIRMWARE_H */
