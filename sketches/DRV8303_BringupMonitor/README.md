# DRV8303 hardware bring-up monitor

This example intentionally contains no FOC or motion control. It initializes
the DRV8303, MT6701, synchronized two-shunt current sensing, and DC-bus ADC.

Open the serial terminal or Arduino Serial Plotter at 115200 baud and send one
character:

- `E` — enable the bridge at zero phase voltage
- `X` — disable all PWM outputs
- `P` — plot MT6701 position
- `B` — plot DC-bus voltage
- `C` — plot phase currents and reconstructed current magnitude
- `A` — plot every measurement
- `0` — stop plotting
- `S` — stop plotting and print DRV8303 registers/faults
- `?` — print help

The bridge begins disabled. Position and DC-bus measurements do not require
the bridge to be enabled. Current plots should sit near zero unless current is
actually flowing. Keep the motor stationary during startup current-offset
calibration. When the bridge is enabled at zero phase voltage, turning the
shaft can produce electrical braking torque.

## DRV8303 diagnostics

Fault decoding and display now live in the DRV8303 library:

- `readDiagnostics()`
- `hasMosfetOvercurrent()`
- `hasWarning()`
- `hasShutdownFault()`
- `printDiagnostics(Print&)`

The status bits were already decoded by `readStatus1()` and `readStatus2()`.
Previous sketches duplicated only the human-readable formatting. This example
uses the centralized library output.

Reinstall or copy the updated `DRV8303` library before compiling this example;
an older installed copy will not contain `printDiagnostics()`.
