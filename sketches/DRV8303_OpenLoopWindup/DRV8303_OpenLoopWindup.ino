/*
  DRV8303_OpenLoopWindup.ino

  STAGE 2 of 3 in the debugging ladder (Buzz -> OpenLoopWindup -> FullFOC).

  Only run this once DRV8303_BuzzTest works cleanly (motor buzzes, no
  faults). This stage confirms commutation/phase wiring is correct by
  spinning the motor open-loop (no position sensor feedback at all) using
  SimpleFOC's openloop velocity control. If the motor spins smoothly in
  open loop but FullFOC fails, the problem is almost certainly your
  sensor (wiring, I2C address, magnet alignment), not the driver.

  If the motor does NOT spin smoothly here (cogs, stutters, spins the wrong
  way, or vibrates without rotating), suspect: wrong pole pair count, wrong
  phase order/wiring, or voltage_limit too low for your motor.

  Wiring: same as your main sketch.
*/

#include <SPI.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

// ---- Pin configuration - EDIT THESE TO MATCH YOUR WIRING ----
SPIClass mySPI(PB5, PB4, PB3);
DRV8303 drv8303(PD2, PB15, mySPI);
HardwareSerial MySerial(PC10, PC11);
BLDCDriver6PWM pwm_driver = BLDCDriver6PWM(PA10, PB1, PA9, PB0, PA8, PA7);

BLDCMotor motor = BLDCMotor(7); // <-- set your actual pole pair count

// ---- Open-loop test settings ----
// Open-loop velocity applies MOTOR_VOLTAGE_LIMIT continuously. With a
// low-resistance motor this is also the torque/current setting, so keep it
// conservative and measure phase current before increasing it.
const float MOTOR_VOLTAGE_LIMIT = 1.0f;       // volts
const float TARGET_VELOCITY = 100.0f;            // mechanical rad/s
const float ACCELERATION_LIMIT = 1.0f;        // mechanical rad/s^2
const unsigned long ALIGNMENT_TIME_MS = 500;   // hold a static field first

float commandedVelocity = 0.0f;
unsigned long rampStartMillis = 0;
unsigned long lastRampMicros = 0;

void checkDRV8303(const char* label) {
  MySerial.print("[DRV8303 check @ ");
  MySerial.print(label);
  MySerial.println("]");
  DRV8303::Status2 s2 = drv8303.readStatus2();
  if (s2.raw == 0x0000 || s2.raw == 0x07FF) {
    MySerial.println("  !!! NOT RESPONDING - halting.");
    while (true) { delay(1000); }
  }
  DRV8303::Status1 s1 = drv8303.readStatus1();
  if (s1.fault) {
    MySerial.print("  !!! FAULT raw=0x");
    MySerial.println(s1.raw, HEX);
  } else {
    MySerial.println("  OK, no faults.");
  }
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("=== DRV8303 Open-Loop Windup Test ===");

  MySerial.println("Step 1: drv8303.begin()");
  drv8303.begin();
  checkDRV8303("after drv8303.begin()");

  MySerial.println("Step 2: configure DRV8303");
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGain(DRV8303::GAIN_80V_V);

  // Current-limit mode instead of latch-shutdown. In cycle-by-cycle current
  // limiting the offending FET switches off only until the next PWM cycle,
  // so an overcurrent throttles the motor instead of killing the half-bridge
  // until something calls quickFaultReset(). With LATCH_SHUTDOWN and a low
  // trip point, a stalled motor trips instantly and can only twitch once per
  // reset - which looks exactly like "steps about once a second".
  drv8303.setOCPMode(DRV8303::OCP_CURRENT_LIMIT);
  drv8303.setOcOffTimeMode(false); // false = cycle-by-cycle

  // DRV8303 OCP measures MOSFET VDS. With SL_x correctly Kelvin-connected to
  // the low-side MOSFET source, the current shunt is NOT part of this
  // measurement. Code 0 is the lowest threshold (0.060 V), which is still
  // tens of amps with the TPH1R403NL; use the shunt amplifiers for normal
  // current regulation rather than treating VDS OCP as a precise limiter.
  drv8303.setOCAdjSet(0);

  MySerial.println("Step 3: pwm_driver.init()");
  pwm_driver.voltage_power_supply = 12.0f; // match your supply
  pwm_driver.voltage_limit = 6.0f;          // modest cap for open-loop testing
  pwm_driver.init();
  checkDRV8303("after pwm_driver.init()");

  MySerial.println("Step 4: linkDriver + motor config (open loop, no sensor linked)");
  motor.linkDriver(&pwm_driver);
  motor.controller = MotionControlType::velocity_openloop;
  // Deliberately LOW. The rotor starts stationary, so there is no back-EMF and
  // current is set purely by winding resistance: I = voltage_limit / R_phase.
  // An unloaded BLDC needs very little voltage to turn in open loop. Raise
  // this only once it spins, and only after measuring R_phase so you know
  // what current you are actually asking for.
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motor.velocity_limit = 10.0f;   // rad/s

  MySerial.println("Step 5: motor.init()");
  motor.init();
  checkDRV8303("after motor.init()");

  MySerial.println("Step 6: enabling driver");
  motor.enable();
  delay(50);
  checkDRV8303("after motor.enable()");

  rampStartMillis = millis();
  lastRampMicros = micros();

  MySerial.println("=== Setup complete - aligning, then ramping open loop ===");
  MySerial.print("Voltage limit: ");
  MySerial.print(MOTOR_VOLTAGE_LIMIT, 3);
  MySerial.println(" V");
  MySerial.print("Target velocity: ");
  MySerial.print(TARGET_VELOCITY, 2);
  MySerial.println(" rad/s");
  MySerial.print("Acceleration limit: ");
  MySerial.print(ACCELERATION_LIMIT, 2);
  MySerial.println(" rad/s^2");
  MySerial.print("Expected ramp time after alignment: ");
  MySerial.print(fabsf(TARGET_VELOCITY) / ACCELERATION_LIMIT, 1);
  MySerial.println(" s");
  MySerial.println("Watch for: smooth rotation = good. Cogging/vibrating without");
  MySerial.println("turning = check pole pairs or phase wiring order.");
}

void loop() {
  // Open-loop move: this does NOT use any sensor feedback. SimpleFOC just
  // generates a rotating voltage vector at the commanded speed and hopes
  // the rotor follows it - exactly what we want for this debug stage.
  //
  // BOTH calls are required, even in open loop. move() only advances
  // shaft_angle and computes the setpoint; loopFOC() is what converts that
  // into an electrical angle and actually calls setPhaseVoltage() to drive
  // the phases. Calling move() alone leaves the PWM outputs at zero duty,
  // which in 6-PWM mode turns all three LOW-side FETs on and shorts the
  // windings together - the motor then feels stiff (dynamic braking) but
  // never turns, while shaft_angle happily counts up as if all is well.
  // Align the rotor to a stationary field before accelerating. Then slew the
  // commanded velocity by ACCELERATION_LIMIT instead of jumping instantly to
  // TARGET_VELOCITY. Unsigned subtraction keeps this safe across micros()
  // rollover.
  unsigned long nowMicros = micros();
  float rampDt = (nowMicros - lastRampMicros) * 1.0e-6f;
  lastRampMicros = nowMicros;
  if (rampDt > 0.1f) rampDt = 0.1f;

  if (millis() - rampStartMillis >= ALIGNMENT_TIME_MS) {
    float velocityError = TARGET_VELOCITY - commandedVelocity;
    float maximumStep = ACCELERATION_LIMIT * rampDt;
    if (fabsf(velocityError) <= maximumStep) {
      commandedVelocity = TARGET_VELOCITY;
    } else {
      commandedVelocity += velocityError > 0.0f ? maximumStep : -maximumStep;
    }
  }

  motor.loopFOC();
  motor.move(commandedVelocity);

  static unsigned long lastReport = 0;
  static float lastShaftAngle = 0.0f;
  if (millis() - lastReport > 1000) {
    lastReport = millis();
    DRV8303::Status1 s1 = drv8303.readStatus1();
    MySerial.print("Running. DRV8303 fault=");
    MySerial.print(s1.fault ? "YES (0x" : "no");
    if (s1.fault) {
      MySerial.print(s1.raw, HEX);
      MySerial.print(")");
    }
    MySerial.print("  velocity_cmd=");
    MySerial.print(commandedVelocity, 2);
    MySerial.print(" rad/s");
    // shaft_angle is what the open-loop controller is actually commanding -
    // if this ISN'T changing between prints, the vector is stuck (a timing
    // bug), not just too weak to move the rotor. If it IS advancing by
    // roughly 3 rad each second but nothing moves/sounds, the vector is
    // rotating fine and the problem is insufficient torque at this
    // voltage_limit/speed to overcome cogging or friction - raise
    // motor.voltage_limit (currently capped low on purpose) and retest.
    MySerial.print("  shaft_angle=");
    MySerial.print(motor.shaft_angle);
    MySerial.print(" (delta=");
    MySerial.print(motor.shaft_angle - lastShaftAngle);
    MySerial.println(")");
    lastShaftAngle = motor.shaft_angle;

    if (s1.fault) {
      motor.disable();
      drv8303.quickFaultReset();
      commandedVelocity = 0.0f;
      rampStartMillis = millis();
      lastRampMicros = micros();
      motor.enable();
    }
  }
}
