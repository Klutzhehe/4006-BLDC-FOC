# DRV8303 one-time FOC calibration

Run `DRV8303_FOCCalibration.ino` with the motor unloaded and free to move.
The sketch determines the MT6701 direction and electrical-zero angle, verifies
the two low-side current-sense responses, and prints a calibration block.

The board routing is fixed: DRV8303 SO1/phase A is connected to PA0 and
SO2/phase B is connected to PA1. The DRV8303 REF pin is grounded, making this
an intentionally unipolar low-side topology. The sketch therefore keeps the
confirmed pin mapping and inverted gains and skips SimpleFOC's automatic
`driverAlign()` routine, whose signed-current alignment test is incompatible
with this topology. It still prints the measured response to driving phases
A, B, and C for inspection.

Copy that block over the placeholder block near the top of
`DRV8303_FullFOC.ino`. On subsequent boots, FullFOC supplies those values to
SimpleFOC and skips both moving alignment routines.

The ADC zero-current offsets are intentionally not stored. FullFOC measures
them again at every boot because amplifier and ADC offsets drift with
temperature; this calibration does not move the motor.

Repeat the one-time calibration whenever the motor phases, MT6701 mounting,
magnet, pole-pair count, current-sense wiring, or motor are changed.
