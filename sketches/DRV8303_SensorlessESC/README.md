# DRV8303 SimpleFOC sensorless example

This is the official [SimpleFOC sensorless Nucleo example](https://docs.simplefoc.com/sensorless_foc_nucleo_example)
adapted to the existing DRV8303, STM32G431, 6-PWM, and two-shunt pinout.

Install Simple FOC 2.4.0+ and SimpleFOCDrivers 1.0.9+, then enter the motor KV
and phase inductance at the top of the sketch. The measured 170 mOhm
terminal-to-terminal resistance is already entered.

`DRV8303_MotorCharacterization` can measure resistance and inductance. KV must
come from the motor datasheet or an RPM/voltage measurement.

Start unloaded on a current-limited supply. At 115200 baud, `M0.2` commands
0.2 A of q-axis current and `M0` stops. Increase current only in small steps.

Like the official example, this does not add an open-loop startup state
machine. A flux observer is not dependable at standstill, so the rotor may
need an initial turn. It also cannot provide dependable zero-speed holding
torque; use Hall sensors or an encoder for that.
