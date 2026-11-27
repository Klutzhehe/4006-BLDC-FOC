/*
  DRV8303_CurrentSenseDebug.ino

  Diagnoses "CS: Err align B" (or any current-sense alignment failure) from
  DRV8303_FOCCalibration by reading PA0/PA1 directly with analogRead() and
  printing the numbers - no SimpleFOC pass/fail logic involved. You look at
  the printed swing yourself and judge whether phase B's ADC channel is
  actually responding.

  What it does, per phase pair (AB, BC, AC), holding the third phase neutral:
    1. Print the resting (zero-current) ADC baseline on PA0 and PA1.
    2. Apply a small static voltage vector for ~300 ms.
    3. Print min/max/delta on PA0 and PA1 during that vector, plus a rough
       amps estimate from the known shunt (2 mOhm) and DRV8303 gain (80 V/V).
    4. Return to neutral, check DRV8303 status for faults, pause, repeat.

  How to read the results:
    - Driving AB or BC actively drives phase B -> PA1 should swing hard.
    - Driving AC holds B neutral -> PA1 should stay near its baseline while
      PA0 swings instead.
    - If PA1 never swings in ANY pair, or it's already pinned near 0 or 4095
      even during the AC (B-neutral) case, that's a wiring/hardware problem
      on the phase-B shunt-amp-to-PA1 path, not a SimpleFOC threshold issue.
    - If PA1 swings roughly like PA0 does in its active pairs, the hardware
      is fine and the SimpleFOC alignment threshold/timing is the problem
      instead - worth raising as a separate question.

  Hardware (same as FOCCalibration/FullFOC):
    DRV8303: PB5 MOSI / PB4 MISO / PB3 SCK, PD2 CS, PB15 EN_GATE
    PWM:     PA10/PB1, PA9/PB0, PA8/PA7
    Currents: PA0 (phase A), PA1 (phase B), 2 mOhm shunts, DRV8303 gain 80 V/V

  SAFETY: same as BuzzTest - motor may twitch, keep it unloaded and clear.
  Uses a low static voltage by default because this motor's phase-to-phase
  resistance is ~0.17 ohm; raise TEST_VOLTAGE only after checking the
  resulting current against what your motor/shunts can sustain.
*/

#include <SPI.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

SPIClass mySPI(PB5, PB4, PB3);  // MOSI, MISO, SCK
DRV8303 drv8303(PD2, PB15, mySPI);  // CS, EN_GATE
HardwareSerial MySerial(PC10, PC11);
BLDCDriver6PWM pwm_driver(PA10, PB1, PA9, PB0, PA8, PA7);

constexpr uint8_t CS_PIN_A = PA0;
constexpr uint8_t CS_PIN_B = PA1;

// Keep this near the value proven safe in OpenLoopWindup for this motor.
constexpr float TEST_VOLTAGE = 0.20f;
constexpr unsigned long VECTOR_DURATION_MS = 300;
constexpr unsigned long SAMPLE_PERIOD_US = 500;  // ~2 kHz sampling

// Low-side current sense is only valid while that phase's low-side FET is
// conducting. SimpleFOC's real driver hardware-triggers the ADC at that
// exact instant; this sketch just calls analogRead() from the main loop
// whenever it gets there, with no synchronization to the switching edge.
// At the normal 25 kHz PWM (40 us period) that means samples land at
// essentially random points in the cycle and alias into noise. Slowing the
// carrier down here (test-only - do not use this frequency for real FOC)
// makes the conduction window milliseconds long, so async reads reliably
// land inside it and the swing numbers become trustworthy.
constexpr long TEST_PWM_FREQUENCY_HZ = 400;

// Shunt math: DRV8303 shunt-amp output volts-per-amp = shunt_ohms * gain_v_v.
constexpr float SHUNT_OHMS = 0.002f;
constexpr float SHUNT_GAIN_V_V = 80.0f;
constexpr float AMPS_PER_VOLT = 1.0f / (SHUNT_OHMS * SHUNT_GAIN_V_V);  // 6.25 A/V
constexpr float ADC_REF_V = 3.3f;
constexpr float ADC_FULL_SCALE = 4095.0f;

#define PAIR_AB 0
#define PAIR_BC 1
#define PAIR_AC 2

float countsToVolts(int counts) {
  return counts * (ADC_REF_V / ADC_FULL_SCALE);
}

void printDRV8303Status() {
  DRV8303::Status1 s1 = drv8303.readStatus1();
  MySerial.print("  DRV8303 STATUS1=0x");
  MySerial.print(s1.raw, HEX);
  MySerial.print(" FAULT=");
  MySerial.print(s1.fault);
  MySerial.print(" OC[HA,LA,HB,LB,HC,LC]=");
  MySerial.print(s1.fetHA_oc); MySerial.print(",");
  MySerial.print(s1.fetLA_oc); MySerial.print(",");
  MySerial.print(s1.fetHB_oc); MySerial.print(",");
  MySerial.print(s1.fetLB_oc); MySerial.print(",");
  MySerial.print(s1.fetHC_oc); MySerial.print(",");
  MySerial.println(s1.fetLC_oc);
}

// Returns false and stops the vector early if a DRV8303 fault is seen.
bool driveVectorAndSample(const char* pairName, int pair, float voltage,
                           int baselineA, int baselineB) {
  int minA = 4095, maxA = 0, minB = 4095, maxB = 0;
  unsigned long endMillis = millis() + VECTOR_DURATION_MS;
  unsigned long lastSample = micros();
  unsigned long lastFaultCheck = millis();

  while (millis() < endMillis) {
    switch (pair) {
      case PAIR_AB: pwm_driver.setPwm(voltage, -voltage, 0.0f); break;
      case PAIR_BC: pwm_driver.setPwm(0.0f, voltage, -voltage); break;
      case PAIR_AC: pwm_driver.setPwm(voltage, 0.0f, -voltage); break;
    }

    if (micros() - lastSample >= SAMPLE_PERIOD_US) {
      lastSample = micros();
      int a = analogRead(CS_PIN_A);
      int b = analogRead(CS_PIN_B);
      if (a < minA) minA = a;
      if (a > maxA) maxA = a;
      if (b < minB) minB = b;
      if (b > maxB) maxB = b;
    }

    if (millis() - lastFaultCheck >= 20) {
      lastFaultCheck = millis();
      if (drv8303.readStatus1().fault) {
        pwm_driver.setPwm(0.0f, 0.0f, 0.0f);
        MySerial.println("  !!! DRV8303 fault during vector - aborting this pair.");
        printDRV8303Status();
        return false;
      }
    }
  }
  pwm_driver.setPwm(0.0f, 0.0f, 0.0f);

  int deltaA = maxA - minA;
  int deltaB = maxB - minB;
  float ampsA = deltaA * (ADC_REF_V / ADC_FULL_SCALE) * AMPS_PER_VOLT;
  float ampsB = deltaB * (ADC_REF_V / ADC_FULL_SCALE) * AMPS_PER_VOLT;

  MySerial.print("Pair "); MySerial.print(pairName);
  MySerial.print(": PA0 base="); MySerial.print(baselineA);
  MySerial.print(" min="); MySerial.print(minA);
  MySerial.print(" max="); MySerial.print(maxA);
  MySerial.print(" swing="); MySerial.print(deltaA);
  MySerial.print(" (~"); MySerial.print(ampsA, 2); MySerial.print("A pk-pk)");
  MySerial.print("  |  PA1 base="); MySerial.print(baselineB);
  MySerial.print(" min="); MySerial.print(minB);
  MySerial.print(" max="); MySerial.print(maxB);
  MySerial.print(" swing="); MySerial.print(deltaB);
  MySerial.print(" (~"); MySerial.print(ampsB, 2); MySerial.println("A pk-pk)");
  return true;
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("\n=== DRV8303 Current-Sense Raw Diagnostic ===");
  MySerial.println("Motor free to move, clear of pinch points.");

  drv8303.begin();
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  drv8303.setOCPMode(DRV8303::OCP_CURRENT_LIMIT);
  drv8303.setOcOffTimeMode(false);
  drv8303.setOCAdjSet(0);
  delay(2);
  printDRV8303Status();

  analogReadResolution(12);

  pwm_driver.voltage_power_supply = 12.0f;  // update to your actual bus
  pwm_driver.voltage_limit = TEST_VOLTAGE * 1.5f;
  pwm_driver.pwm_frequency = TEST_PWM_FREQUENCY_HZ;
  pwm_driver.dead_zone = 0.02f;
  pwm_driver.init();
  pwm_driver.enable();

  MySerial.println("\nResting baseline (driver enabled, 0V commanded):");
  delay(20);
  int baselineA = analogRead(CS_PIN_A);
  int baselineB = analogRead(CS_PIN_B);
  MySerial.print("  PA0="); MySerial.print(baselineA);
  MySerial.print(" ("); MySerial.print(countsToVolts(baselineA), 3);
  MySerial.print("V)  PA1="); MySerial.print(baselineB);
  MySerial.print(" ("); MySerial.print(countsToVolts(baselineB), 3);
  MySerial.println("V)");
  MySerial.println();

  MySerial.print("Test voltage: "); MySerial.print(TEST_VOLTAGE, 2);
  MySerial.println(" V per driven phase.\n");

  if (!driveVectorAndSample("A/B (C neutral)", PAIR_AB, TEST_VOLTAGE, baselineA, baselineB)) return;
  delay(300);
  if (!driveVectorAndSample("B/C (A neutral)", PAIR_BC, TEST_VOLTAGE, baselineA, baselineB)) return;
  delay(300);
  if (!driveVectorAndSample("A/C (B neutral)", PAIR_AC, TEST_VOLTAGE, baselineA, baselineB)) return;

  MySerial.println("\nDone. Compare PA1 (phase B) swing across all three pairs:");
  MySerial.println("expect it near-baseline only in A/C, and swinging clearly");
  MySerial.println("in A/B and B/C. If PA1 barely moves anywhere, or is pinned");
  MySerial.println("near 0/4095, suspect the PA1 wiring/shunt-amp path itself.");

  pwm_driver.disable();
  drv8303.disableGate();
}

void loop() {
  delay(1000);
}
