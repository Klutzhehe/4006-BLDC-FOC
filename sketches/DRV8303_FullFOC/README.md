# DRV8303 Full FOC with MT6701

This controller uses:

- MT6701 I2C angle on `PC9/PC8`
- two-shunt current sensing on `PA0/PA1`
- DC-bus measurement on `PA3`
- the SPI, EN_GATE, and 6-PWM pins proven by `OpenLoopWindup`

Unlike sensorless FOC, it does not need motor KV or inductance to determine
rotor position, and it can control torque at zero speed.

## One-time calibration

Remove the mechanical load and use a current-limited 12 V supply. During
commissioning, run `DRV8303_FOCCalibration` instead of this sketch. The rotor
moves briefly while SimpleFOC determines the MT6701 direction/electrical-zero
relationship. The confirmed PA0/SO1 phase-A and PA1/SO2 phase-B low-side
mapping and inverted gains are retained without automatic current alignment.

Copy the complete block printed by the calibration sketch over the placeholder
block near the top of `DRV8303_FullFOC.ino`. FullFOC refuses to energize the
motor while `CALIBRATION_VALUES_ENTERED` is false.

With calibrated values entered, FullFOC calls `motor.initFOC()` without moving
the rotor. The MT6701 direction/electrical zero and current-sense mapping are
already known. Only stationary ADC zero-offset calibration is repeated.

Repeat the moving calibration after changing the motor, phase order, MT6701 or
magnet mounting, pole-pair count, or current-sense wiring.

## Commands

Serial runs at 115200 baud:

- `T0.05` - command 0.05 A q-axis torque current
- `S0.5` - command 0.5 rad/s velocity
- `P90` - command a 90-degree position and hold it
- `X` - disable PWM
- `E` - enable with a zero target
- `Q` - print bus voltage, angle, velocity, current, and fault status

The initial current limit is 0.75 A and the voltage limit is 1 V. These are
deliberately conservative for a 170 mOhm motor.

The PA3 DC-bus input is sampled during startup, before low-side current sensing
configures the ADC. It is not sampled again while FOC is running because
runtime PA3 conversions interfere with this STM32G431 synchronized PA0/PA1 ADC
configuration. Runtime gate-driver faults, including PVDD undervoltage, remain
monitored through the DRV8303 status register.

## I2C limitation

The control loop has no delay and uses 400 kHz I2C. This is suitable for
initial low-speed testing, but the I2C transaction time limits the maximum FOC
update rate. If high-speed control is noisy, move the MT6701 to SSI or ABZ
rather than increasing current-loop gains.
