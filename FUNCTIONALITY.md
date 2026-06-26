# ASMOTOR Functionality

## Overview

ASMOTOR is firmware for an STM8S003F3P6-based motor protection controller. It
monitors two AC input phases, estimates their RMS levels from ADC samples, and
controls status LEDs plus a relay output for motor start and shutdown behavior.

The firmware is designed around timer-driven ADC sampling and interrupt-based
timing so phase monitoring continues while the main loop evaluates completed
sample windows.

## Hardware Signals

### Inputs

- `PC4`: Y phase ADC input
- `PD2`: B phase ADC input

### Outputs

- `PC3`: Fault LED
- `PD3`: OK/status LED
- `PD4`: Motor relay control

### Communication

- `UART1`: 115200 baud debug output

## Startup Flow

On boot, the firmware:

1. Configures the internal high-speed clock.
2. Initializes GPIO for ADC inputs, LEDs, and relay control.
3. Starts UART1 for debug messages.
4. Configures TIM4 as the millisecond timing source.
5. Configures TIM2 to trigger ADC conversions.
6. Configures ADC1 for single-channel conversion.
7. Enables interrupts and prints `ASMOTOR init`.

The relay is forced off during GPIO initialization.

## ADC Sampling

TIM2 periodically starts an ADC conversion. The ADC end-of-conversion interrupt
reads the latest sample, subtracts the fixed midpoint offset of `512`, and
stores the centered value in a 200-sample buffer.

When the buffer is full, the main loop temporarily stops TIM2, calculates the
RMS value for that sample block, restarts sampling, and resets the buffer index.

The firmware averages multiple RMS blocks before accepting the phase reading.

## Phase Measurement

The firmware alternates between the two ADC channels:

- Channel 2 for the Y phase
- Channel 3 for the B phase

Each phase reading is built from `CYCLES_TO_MEASURE` RMS blocks. After the
configured number of blocks is collected, the average RMS value is saved as
either `rmsY` or `rmsB`, and the next phase becomes active.

The current threshold is:

```c
#define ADC_THRESHOLD 290
```

Both phase RMS values must be above this threshold for the input line to be
considered healthy.

## Motor Start Logic

When both monitored phases are healthy:

- The fault LED is turned off.
- The line fault state is cleared.
- The start delay timer begins if it is not already running.

TIM4 increments `stableCounter` while the start timer is running. When the
counter reaches the configured start delay, the firmware:

- Turns the relay on.
- Turns the OK/status LED on.
- Marks the motor as running.
- Stops the start delay timer.

## Fault Handling

If either phase falls below the ADC threshold:

- The fault LED is turned on.
- If the motor has not started, the start timer is reset and the OK/status LED
  is turned off.
- If the motor is already running, a line fault timer starts.

The running motor is not shut down immediately on the first low reading. Instead,
the firmware waits for the fault delay to expire. If the fault remains active,
it:

- Prints `Line fault detected. Motor OFF`.
- Turns the relay off.
- Turns the OK/status LED off.
- Clears the motor running state.
- Resets the start timer and fault timer state.

## Debug Output

UART debug output includes:

- Startup message
- Averaged RMS values for Y and B phases
- Motor shutdown message when a line fault is confirmed

Example RMS output:

```text
Average RMS value: 312, 309
```

## Main Runtime Loop

The main loop performs two high-level jobs:

1. Process completed ADC sample buffers into RMS blocks.
2. Evaluate averaged phase readings against the configured threshold.

Time-sensitive sampling and delay counting are handled by interrupts:

- `TIM2_UPD_OVF_BRK_IRQHandler`: starts ADC conversion
- `ADC1_IRQHandler`: stores centered ADC samples
- `TIM4_UPD_OVF_IRQHandler`: manages start delay and fault delay timers

## Version 1.0.0 Behavior

The `1.0.0` release documents the current baseline behavior:

- Dual-phase RMS monitoring
- Alternating ADC channel measurement
- Threshold-based line health detection
- Delayed motor relay start after stable voltage
- Delayed shutdown after confirmed running fault
- UART diagnostics for startup, RMS values, and shutdown events
