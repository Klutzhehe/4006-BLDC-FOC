/*
  DRV8303_BuzzTest.ino

  STAGE 1 of 3 in the debugging ladder (Buzz -> OpenLoopWindup -> FullFOC).

  Purpose: confirm the DRV8303 + gate driver + MOSFETs + motor phases are
  alive, WITHOUT involving the position sensor or any FOC math at all. If
  this doesn't work, nothing downstream will either - fix this stage first.

  What it does: sends a low, brief "buzz" voltage to one motor phase pair
  via SimpleFOC's driver directly (bypassing BLDCMotor/FOC entirely). A
  working motor will audibly buzz/twitch. No sensor, no current sense
  calibration, no FOC needed for this stage.

  Wiring: same as your main sketch. Update the pins below to match.

  SAFETY: motor may move or jump. Keep it free to move / not coupled to a
  load you don't want spun, and keep your hand away from any exposed
  rotating parts or pinch points.

  HEATING WARNING: this alternates a voltage vector between two phases.
  With the rotor not spinning there's no back-EMF, so current is limited
  only by winding resistance and (at higher tone frequencies) inductive
  reactance - this is closer to a locked-rotor stall than normal running
  current, especially at low pitches. A small/low-resistance motor can pull
  several amps at even a couple volts. This version keeps voltage and
  total tone duration short and stops automatically rather than looping
  forever - raise BUZZ_VOLTAGE only after checking your motor's
  phase-to-phase resistance and confirming the resulting current is one
  your motor can sustain.
*/

#include <SPI.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

// ---- Pin configuration - EDIT THESE TO MATCH YOUR WIRING ----
SPIClass mySPI(PB5, PB4, PB3);              // MOSI, MISO, SCK
DRV8303 drv8303(PD2, PB15, mySPI);           // CS, EN_GATE
HardwareSerial MySerial(PC10, PC11);
BLDCDriver6PWM pwm_driver = BLDCDriver6PWM(PA10, PB1, PA9, PB0, PA8, PA7);

// ---- Buzz parameters - see HEATING WARNING above before raising these ----
const float BUZZ_VOLTAGE = 0.5f; // volts on each of the two driven phases

// A couple of common note frequencies (Hz), std 5th-octave naming, for the
// demo tune below. Add more from any "Arduino pitches.h" table if you want.
#define NOTE_C5 523
#define NOTE_E5 659
#define NOTE_G5 784

// NOTE: EN_GATE must NOT be on a pin that shares a timer channel with your
// PWM outputs (e.g. PB15 conflicts with TIM1_CH3N on the G431 alongside
// PB1). If your driver silently goes dead when pwm_driver.init() runs,
// this is the first thing to check.

void checkDRV8303() {
  MySerial.println("--- DRV8303 status check ---");
  DRV8303::Status2 s2 = drv8303.readStatus2();
  MySerial.print("Status2 raw = 0x");
  MySerial.println(s2.raw, HEX);
  if (s2.raw == 0x0000 || s2.raw == 0x07FF) {
    MySerial.println("!!! DRV8303 NOT RESPONDING (raw is all 0s or all 1s).");
    MySerial.println("!!! Check PVDD power, EN_GATE level, SPI wiring, VDD_SPI level.");
    while (true) { delay(1000); } // halt - nothing downstream will work either
  }
  MySerial.print("Device ID: ");
  MySerial.println(s2.deviceID);

  DRV8303::Status1 s1 = drv8303.readStatus1();
  if (s1.fault) {
    MySerial.print("DRV8303 reports an active fault! raw=0x");
    MySerial.println(s1.raw, HEX);
    if (s1.pvdd_uv) MySerial.println("  -> PVDD undervoltage (check main motor supply voltage)");
    if (s1.gvdd_uv) MySerial.println("  -> GVDD undervoltage (check GVDD cap / charge pump)");
    if (s1.otsd)    MySerial.println("  -> Over-temp shutdown");
    if (s1.fetHA_oc || s1.fetLA_oc || s1.fetHB_oc || s1.fetLB_oc || s1.fetHC_oc || s1.fetLC_oc)
      MySerial.println("  -> A MOSFET overcurrent flag is latched - check phase wiring/shorts");
  } else {
    MySerial.println("DRV8303 OK, no faults.");
  }
  MySerial.println("-----------------------------");
}

// Which two phases to drive. The third is held at 0 V (neutral), so each
// option exercises exactly ONE pair. This is how you isolate a single dead
// phase or half-bridge: a test that only ever drives A/B (as this sketch
// originally did) cannot see a broken phase C at all.
#define PAIR_AB 0
#define PAIR_BC 1
#define PAIR_AC 2

// Buzzes one phase pair at an audible pitch: alternates +voltage/-voltage
// across the two chosen phases at freqHz, so the winding/lamination stack
// vibrates at that frequency instead of just stepping once. Blocking -
// returns once durationMs has elapsed (or a fault aborts it early).
void buzzTone(float freqHz, unsigned long durationMs, float voltage, int pair) {
  if (freqHz <= 0.0f) {
    delay(durationMs);
    return;
  }
  unsigned long halfPeriodUs = (unsigned long)(500000.0f / freqHz);
  unsigned long endMillis = millis() + durationMs;
  unsigned long lastFaultCheck = millis();
  bool positive = true;

  while (millis() < endMillis) {
    float v = positive ? voltage : -voltage;
    switch (pair) {
      case PAIR_AB: pwm_driver.setPwm(   v,   -v, 0.0f); break;
      case PAIR_BC: pwm_driver.setPwm(0.0f,    v,   -v); break;
      case PAIR_AC: pwm_driver.setPwm(   v, 0.0f,   -v); break;
    }
    positive = !positive;
    delayMicroseconds(halfPeriodUs);

    if (millis() - lastFaultCheck >= 20) {
      lastFaultCheck = millis();
      DRV8303::Status1 s1 = drv8303.readStatus1();
      if (s1.fault) {
        MySerial.print("FAULT during tone! raw=0x");
        MySerial.println(s1.raw, HEX);
        pwm_driver.setPwm(0.0f, 0.0f, 0.0f);
        drv8303.quickFaultReset();
        return;
      }
    }
  }
  pwm_driver.setPwm(0.0f, 0.0f, 0.0f);
}

void setup() {
  MySerial.begin(115200);
  delay(500); // give the serial monitor time to connect
  MySerial.println("=== DRV8303 Buzz Test ===");

  MySerial.println("Step 1: drv8303.begin()...");
  drv8303.begin();
  delay(50);
  checkDRV8303();

  MySerial.println("Step 2: configure DRV8303...");
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  drv8303.setOCPMode(DRV8303::OCP_LATCH_SHUTDOWN);
  MySerial.println("  done.");

  MySerial.println("Step 3: pwm_driver.init()...");
  pwm_driver.voltage_power_supply = 12.0f; // match your actual supply
  pwm_driver.voltage_limit = 12.0f;
  pwm_driver.init();
  MySerial.println("  done.");

  MySerial.println("Step 4: re-check DRV8303 after PWM init (catches EN_GATE pin conflicts)...");
  checkDRV8303();

  MySerial.println("Step 5: enabling driver output...");
  pwm_driver.enable();
  delay(50);
  MySerial.println("  done. Playing tone once in loop().");
  MySerial.println("=== Setup complete ===");
}

void loop() {
  // Sweep all three phase pairs in turn, announcing each before it plays.
  // Each pair drives two phases and holds the third neutral, so you can hear
  // which pairs work. Listen for one that is silent or obviously weaker than
  // the other two - the phase common to the two BAD pairs is the dead one.
  //   e.g. A/B fine, B/C silent, A/C silent  ->  phase C is the problem
  //        (open winding, bad connector, or a dead half-bridge on C)
  // All three equally strong means the phases are fine and the fault lies
  // elsewhere.
  static bool finished = false;
  if (finished) return;

  MySerial.println("Pair A/B (C is neutral)...");
  buzzTone(NOTE_C5, 400, BUZZ_VOLTAGE, PAIR_AB);
  delay(400);

  MySerial.println("Pair B/C (A is neutral)...");
  buzzTone(NOTE_E5, 400, BUZZ_VOLTAGE, PAIR_BC);
  delay(400);

  MySerial.println("Pair A/C (B is neutral)...");
  buzzTone(NOTE_G5, 400, BUZZ_VOLTAGE, PAIR_AC);

  finished = true;
  MySerial.println("Phase sweep complete - output stopped.");
  MySerial.println("All three pairs buzzed equally? Phases are good.");
  MySerial.println("One pair silent/weak? The phase shared by the two weak");
  MySerial.println("pairs is your suspect - check its winding, connector, and");
  MySerial.println("that half-bridge's bootstrap cap. Re-upload to run again.");
}
