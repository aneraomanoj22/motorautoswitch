# ASMOTOR Functionality

## Overview

ASMOTOR is firmware for an STM8S003F3P6-based motor protection controller. It
monitors two line-to-line AC voltage inputs for a three-phase motor, estimates
their RMS levels from ADC samples, and controls status LEDs plus a relay output
for motor start and shutdown behavior.

The firmware is designed around timer-driven ADC sampling and interrupt-based
timing so phase monitoring continues while the main loop evaluates completed
sample windows.

## Hardware Signals

### Inputs

- `PC4`: RY line-voltage ADC input
- `PD2`: YB line-voltage ADC input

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

## Line-Voltage Measurement

The firmware alternates between the two ADC channels:

- Channel 2 for the RY line-voltage input
- Channel 3 for the YB line-voltage input

Each line-voltage reading is built from `CYCLES_TO_MEASURE` RMS blocks. After
the configured number of blocks is collected, the average RMS value is saved as
`rmsRY` or `rmsYB`, and the next ADC channel becomes active. The first ADC sample
after each channel switch is discarded to allow the ADC mux to settle.

Protection logic is evaluated only after both RY and YB have fresh readings.
The current adjustable limits are:

```c
#define LINE_RMS_MIN_ON 400
#define LINE_RMS_MIN_OFF 300
#define LINE_RMS_MAX 650
#define IMBALANCE_LIMIT_PCT 20
#define BAD_PAIR_LIMIT 3
#define GOOD_PAIR_LIMIT 2
```

Each measured line RMS value is passed through a median-of-3 filter before
protection evaluation. The line pair is considered healthy only when both
filtered line voltages are inside the RMS window and their difference is within
the configured imbalance limit. `LINE_RMS_MIN_OFF` provides hysteresis after the
line has already been accepted as healthy.

To reject short spikes, the firmware requires consecutive fresh-pair decisions:
`GOOD_PAIR_LIMIT` healthy pairs before accepting the line as healthy, and
`BAD_PAIR_LIMIT` unhealthy pairs before accepting the line as faulty.

## Motor Start Logic

When both measured line voltages are healthy:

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

If either measured line voltage falls outside the allowed window, or if line-voltage imbalance is too high:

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
- Averaged RMS values for RY and YB line-voltage inputs
- Motor start and shutdown messages

Example RMS output:

```text
Line RMS RY,YB: 312, 309
```

## Main Runtime Loop

The main loop performs two high-level jobs:

1. Process completed ADC square-sum blocks into RMS values.
2. Evaluate fresh RY/YB readings against the voltage window and imbalance limit.

Time-sensitive sampling and delay counting are handled by interrupts:

- `TIM2_UPD_OVF_BRK_IRQHandler`: starts ADC conversion
- `ADC1_IRQHandler`: accumulates centered ADC sample squares
- `TIM4_UPD_OVF_IRQHandler`: manages start delay and fault delay timers

## Version 1.0.0 Behavior

The `1.0.0` release documents the current baseline behavior:

- Two-wire line-to-line RMS monitoring
- Alternating ADC channel measurement with first-sample discard
- Median-of-3 RMS filtering
- Consecutive good/bad pair confirmation
- Window, hysteresis, and imbalance-based line health detection
- Delayed motor relay start after stable voltage
- Delayed shutdown after confirmed running fault
- UART diagnostics for startup, RMS values, and motor events

