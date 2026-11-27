# DRV8303 BLDC FOC Firmware & Bring-Up Sketches

STM32G431RBT6 + TI DRV8303 + SimpleFOC motor bring-up, calibration, and FOC
control sketches. Each sketch imports the standalone
[`DRV8303`](https://github.com/Klutzhehe/DRV8303) Arduino library (`#include <DRV8303.h>`).

## Required Libraries & Board Package

1. **DRV8303 (`>= 1.1.0`)** — install from the separate
   [`DRV8303`](https://github.com/Klutzhehe/DRV8303) library repository (clone into
   `Documents/Arduino/libraries/DRV8303` or install via
   **Sketch → Include Library → Add .ZIP Library...** using `DRV8303.zip`).
2. **Simple FOC (`>= 2.4.0`)** — install via the Arduino Library Manager.
3. **SimpleFOCDrivers (`>= 1.0.9`)** — required for `DRV8303_SensorlessESC`.
4. **STM32duino (`STMicroelectronics:stm32`)** — select board
   `Generic STM32G4 series` with board part number `Generic G431RBTx`.

## Hardware Pinout (STM32G431RBT6)

| Subsystem | Pins / Configuration |
|---|---|
| DRV8303 SPI | `PB5` (MOSI), `PB4` (MISO), `PB3` (SCK) |
| DRV8303 Control | `PD2` (`nSCS` / CS), `PB15` (`EN_GATE`) |
| 6-PWM Bridge | `PA10`/`PB1` (Phase A), `PA9`/`PB0` (Phase B), `PA8`/`PA7` (Phase C) |
| Current Shunts | `PA0` (`SO1`), `PA1` (`SO2`) — 2 mOhm low-side shunts, DRV8303 gain 80 V/V |
| DC Bus ADC | `PA3` — 7.5 kOhm high-side / 1 kOhm low-side divider (8.5x ratio) |
| MT6701 Encoder | I2C on `PC9` (SDA), `PC8` (SCL) |
| Debug UART | `PC10` (TX), `PC11` (RX) at 115200 baud |

## Recommended Bring-Up Sequence

| Order | Sketch | Purpose |
|---|---|---|
| 1 | `sketches/DRV8303_BuzzTest` | Verifies SPI, gate driver, half-bridges, and all 3 motor phase pairs without a sensor. |
| 2 | `sketches/DRV8303_OpenLoopWindup` | Spins the motor open-loop (no encoder) to validate phase order, pole-pair count, and commutation. |
| 3 | `sketches/DRV8303_CurrentSenseDebug` | Raw `analogRead()` swing diagnostic on `PA0`/`PA1` across phase pairs. |
| 4 | `sketches/DRV8303_BringupMonitor` | Interactive serial plotter/monitor for MT6701 angle, DC bus, synchronized phase currents, and DRV8303 diagnostics (no FOC). |
| 5 | `sketches/DRV8303_FOCCalibration` | One-time moving calibration for MT6701 direction and `zero_electric_angle`; prints config constants for `DRV8303_FullFOC`. |
| 6 | `sketches/DRV8303_FullFOC` | Closed-loop sensored FOC (torque / velocity / position via Commander) using stored calibration constants. |
| 7a | `sketches/DRV8303_MotorCharacterization` | Measures phase resistance and D/Q inductance for sensorless observer setup. |
| 7b | `sketches/DRV8303_SensorlessESC` | Sensorless FOC using `MXLEMMINGObserverSensor` (`SimpleFOCDrivers`). |

## Building

### Arduino IDE

1. Install the `DRV8303`, `Simple FOC`, and `SimpleFOCDrivers` libraries.
2. Select **Tools → Board → STM32 MCU based boards → Generic STM32G4 series**
   and **Tools → Board part number → Generic G431RBTx**.
3. Open any `.ino` file under `sketches/` and compile/upload.

### `arduino-cli`

If `DRV8303` is checked out as a sibling folder (`../DRV8303`) rather than
already installed in `Documents/Arduino/libraries/DRV8303`, pass `--library`:

```powershell
arduino-cli compile `
  --fqbn "STMicroelectronics:stm32:GenG4:pnum=GENERIC_G431RBTX" `
  --library ..\DRV8303 `
  sketches\DRV8303_FullFOC
```

## License

MIT License — see [LICENSE](LICENSE).
