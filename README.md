# CNC Firmware Simulator

Host-side **dual-core simulator** and integration test harness for the
[stm32h755-cnc-firmware](https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware)
firmware (SML CNC Control System).

It compiles the **real firmware sources** (CM7 + CM4 logic) on the PC, runs both cores
against the shared IPC mailbox with a virtual clock and exposes the same USB CDC text
protocol as the real controller. No STM32 board is required.

The simulator was created to test firmware changes without hardware; it found the
truncated final STEP pulse bug (firmware issue
[#26](https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/issues/26), fixed in v1.1.1).

## What is real and what is simulated

| Layer | In the simulator |
| --- | --- |
| CM7 logic | **real** `app.c`, G-code parser, command builder, program manager, IPC CM7, logger, `usb_rx`, `usb_tx`, `usbd_cdc_if.c` |
| CM4 logic | **real** `app.c`, stepgen, motion_exec, motion_planner, axis, homing, safety, spindle, rt_status, IPC CM4 |
| IPC mailbox | real mailbox code (`IPC_MAILBOX_HOST_TEST` host storage instead of D2 SRAM) |
| USB CDC | real `CDC_Receive_FS` / `usb_cdc_poll` / `CDC_Transmit_FS`; the USBD layer is stubbed (RX packets are injected, TX data is captured, configurable IN transfer busy time) |
| Clock / HAL | virtual: `HAL_GetTick()` from a microsecond clock, TIM1/TIM2 generate `HAL_TIM_PeriodElapsedCallback` from ARR (1 MHz tick), GPIO writes are traced (edge counts, pulse widths) |

Both cores run their main loops every 100 µs of virtual time (CM4 first, then CM7);
TIM1/TIM2 interrupts are dispatched as events in the same virtual timeline.

### Not simulated (still needs real hardware)

- real NVIC/HAL/clock tree and silicon timing, USB enumeration/endpoints,
- electrical signals, stepper driver behaviour (CL57Y), noise,
- flash/dual-bank boot, HSEM boot sync, real D2 SRAM sharing.

## Requirements

- CMake >= 3.16, C11 compiler (GCC/Clang/MSVC).
- Checkout of [stm32h755-cnc-firmware](https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware)
  **1.6.x** (recommended; requires 1.6.x for G2/G3 arcs and the S-curve planner).
  The build looks for the firmware in this order:
  1. `-DFIRMWARE_DIR=<path>`,
  2. sibling directory `../stm32h755-cnc-firmware`,
  3. `FetchContent` from GitHub (`develop`).

## Build & test

```bash
cmake -S . -B build -DFIRMWARE_DIR=../stm32h755-cnc-firmware -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Test suites (CTest):

| Suite | Covers |
| --- | --- |
| `test_sim_protocol` | `VER;`, `STATUS;`, `RTSTATUS;` (incl. `VER=`), `ADD/GC/RUN/CLEAR/STOP`, error responses, multiple lines in one USB packet, fragmented lines, `ERR:OVF` |
| `test_sim_motion` | `G1` timing & 12800 steps / 10 mm at F600, 10 µs STEP pulse width (also the final pulse), `G0` XY interpolation (Bresenham), `G91` negative move, `FOVR` 50 %/150 % duration scaling, enable idle timeout |
| `test_sim_control` | `GC:G28;` homed flags, `ADD:G28; RUN;` program completion, spindle `M3/M4/M5` + `SOVR`, `PAUSE`/`RESUME`/`STOP` during motion |
| `test_sim_throughput` | steady-state streaming throughput (`>=100` lines/s targets after firmware #29/#30/#31), no lost pulses, STEP pulse widths, USBD TX-busy response burst |
| `test_sim_planner` | S-curve speed profile (F12000 ramp: slow start/end, fast cruise), mid-move `FOVR:50`, corner program exact positions, STEP period metrics |
| `test_sim_inputs` | virtual GPIO inputs (`HAL_GPIO_ReadPin`), pull-up defaults, injection API, input/output separation |
| `test_sim_safety` | virtual E-stop / driver ALARM / limit switches: motion stop + ENA off + latched fault + program ERROR, STOP recovery, continuous motion away from an active limit, E-stop aborting physical homing |
| `test_sim_arcs` | G2/G3 quarter and full circles: exact final positions, pulse counts, STEP pulse widths, manual GC arc and invalid-arc error responses |
| `test_sim_scurve` | jerk-limited S-curve profile: smooth step-period ramp (continuity, cruise, deceleration), exact move time, pulse widths, and >=100 lines/s throughput with short buffered segments |
| `test_sim_stress` | heavy integration scenarios (24 scenarios): mixed G90/G91 arcs, streaming refill while RUNNING (arcs validated against queued state, multi-chunk 121-line arc program), trailing modal line waits for motion completion (incl. appended line while running), pause/resume/stop at any arc phase and from PAUSED, E-stop/ALARM mid-arc recovery, feed override during arcs and at 5% minimum mid-move, large 30 mm quarter arc, full circle with only I, G28 homing followed by incremental linear/arc moves, M3 with modal S appended while running, rejected arc line must not pollute modal feed, long linear refill program with exact edges, deterministic random absolute moves, spindle sequencing, parser/USB fuzzing |

## Virtual spindle outputs (firmware #13)

TIM3_CH1 PWM is modelled in the HAL stub (`sim_hal.pwm_compare`, `pwm_running`);
`sim_spindle_pwm_compare()`, `sim_spindle_pwm_running()`, `sim_spindle_dir_level()`
(PE14) and `sim_spindle_ena_active()` (PE15) expose the hardware outputs. `RTSTATUS`
reports `SPWM` (duty permille 0..1000) and `SENA` (relay output state); `test_sim_control`
checks M3/M4/M5 + `SOVR` and `test_sim_safety` checks that E-stop switches the spindle off.

## Virtual safety inputs (firmware #12)

The simulator maps semantic fault inputs to the firmware safety pins:

```c
sim_set_fault(SIM_FAULT_ESTOP, 1);      /* active-low E-stop input */
sim_set_fault(SIM_FAULT_ALARM_Y, 1);    /* CL57Y driver alarm */
sim_set_fault(SIM_FAULT_LIMIT_X, 1);    /* X limit/home switch */
```

Physical homing (`GC:G28;` / `ADD:G28; RUN;`) is two-stage: fast seek (10 mm/s) to the
virtual limit switch, coarse back-off 0.25 mm, slow re-seek (1.25 mm/s), final back-off
0.05 mm, then the axis is marked homed. Inputs are debounced (3 samples); short glitches
are ignored. Faults are latched in CM4 and reported in `RTSTATUS` as `FLT=<mask>`
(bit0 E-stop, bit1..3 ALARM X/Y/Z, bit4..6 LIMIT X/Y/Z, bit7 homing); release the input
(let debounce settle) and send `STOP;` to reset them.

## CLI (`cnc-sim`)

Scriptable console front-end for experiments without a board. It reads commands from
stdin (or `--script FILE`):

- `<protocol command>` (e.g. `VER;`, `ADD:G1 X10000 F600;`, `RUN;`, `RTSTATUS;`) is sent
  as a USB CDC line and the firmware response is printed,
- `@advance <ms>` advances virtual time (motion, timers, polling),
- `@status` prints simulated hardware state (positions, step pulse counts, ENA, pulse width),
- `@reset` resets the simulated machine.

### TCP bridge mode (HMI integration)

`cnc-sim --tcp 5555` starts a TCP server on `tcp://127.0.0.1:5555` with the same
line-based protocol (commands, `@advance`, `@status`, `@reset`). The HMI can connect
to `tcp://127.0.0.1:5555` through its simulator bridge; when the client disconnects the
simulator keeps the machine state and accepts the next client, so HMI reconnect and
`STATUS`/`RTSTATUS` resynchronisation can be tested end-to-end without hardware.
While a client is connected the virtual clock also advances with wall-clock time
(5 ms poll slices, plus 2 ms per command), so HMI moves and program progress run in
real time; `@advance` still works for deterministic jumps. Script/stdin mode remains
command-driven (2 ms per protocol command and explicit `@advance`).

Example:

```text
> ADD:G1 X10000 F600;
OK:ADD [G1 X10000 F600;]
> RUN;
OK:RUN
> @advance 600
[sim] advanced 600 ms (t=602000 us)
> RTSTATUS;
RTSTATUS:X=...;XU=1255;...;BUSY=1;...;SPWM=300;SENA=1;QF=7;QL=1;VER=1.6.4
> @advance 1000
[sim] advanced 1000 ms (t=1602000 us)
> RTSTATUS;
RTSTATUS:X=12800;...;XU=10000;...;BUSY=0;...;QF=8;QL=0;VER=1.6.4
```

Note: after reset the drivers are disabled, so the first movement starts after the
500 ms enable settle + 2 ms DIR setup (staged, non-blocking in firmware 1.x).

## Version

- Simulator: 0.4.5
- Target firmware: 1.6.x (v1.6.4+ recommended; includes G2/G3 arcs, S-curve planner, streaming/control IPC fixes, trailing-modal completion, G28 modal position and rejected-line state rollback fixes)
