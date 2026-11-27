/*
  DRV8303_FullFOC.ino

  Sensored FOC for the user's confirmed hardware:
    MCU:       STM32G431RBT6
    Encoder:   MT6701 over I2C on PC9 (SDA), PC8 (SCL)
    Gate IC:   DRV8303, SPI on PB5/PB4/PB3, CS PD2, EN_GATE PB15
    PWM:       PA10/PB1, PA9/PB0, PA8/PA7
    Currents:  2 mOhm low-side shunts, gain 80 V/V, PA0 and PA1
    DC bus:    PA3, 7.5k high-side / 1k low-side divider

  This uses the MT6701 for rotor position. It does not need motor KV or
  inductance for angle estimation, and it works at zero speed.
*/

#include <SPI.h>
#include <Wire.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

// ---------------------------------------------------------------------------
// Confirmed pinout
// ---------------------------------------------------------------------------
constexpr uint8_t DRV_CS_PIN = PD2;
constexpr uint8_t DRV_EN_GATE_PIN = PB15;

SPIClass mySPI(PB5, PB4, PB3);  // MOSI, MISO, SCK
DRV8303 drv8303(DRV_CS_PIN, DRV_EN_GATE_PIN, mySPI);  // CS, EN_GATE
HardwareSerial MySerial(PC10, PC11);

TwoWire I2C_MT6701(PC9, PC8);  // SDA, SCL
MagneticSensorI2C sensor(MT6701_I2C);

BLDCDriver6PWM pwm_driver(PA10, PB1, PA9, PB0, PA8, PA7);
LowsideCurrentSense current_sense(0.002f, 80.0f, PA0, PA1);
BLDCMotor motor(14);  // pp check measured ~14.85, not the originally assumed 7

Commander command(MySerial);

// ---------------------------------------------------------------------------
// Paste the block printed by DRV8303_FOCCalibration here.
// FullFOC refuses to energize the motor until this is set to true.
// ---------------------------------------------------------------------------
constexpr bool CALIBRATION_VALUES_ENTERED = false;
constexpr Direction CAL_SENSOR_DIRECTION = Direction::CW;
constexpr float CAL_ZERO_ELECTRIC_ANGLE = 0.0f;
constexpr int CAL_CURRENT_PIN_A = PA0;
constexpr int CAL_CURRENT_PIN_B = PA1;
constexpr int CAL_CURRENT_PIN_C = NOT_SET;
constexpr float CAL_CURRENT_GAIN_A = 6.25f;
constexpr float CAL_CURRENT_GAIN_B = 6.25f;
constexpr float CAL_CURRENT_GAIN_C = 6.25f;

// ---------------------------------------------------------------------------
// Conservative first-run settings
// ---------------------------------------------------------------------------
constexpr float EXPECTED_BUS_VOLTAGE = 12.0f;
constexpr float MOTOR_VOLTAGE_LIMIT = 1.0f;
constexpr float MOTOR_CURRENT_LIMIT = 0.75f;
constexpr float SOFTWARE_OVERCURRENT_A = 1.10f;
// initFOC() alignment is voltage controlled and does NOT obey current_limit.
// The proven OpenLoopWindup sketch rotates this 0.17-ohm motor at 0.20 V, so
// do not apply the much hotter 1.0 V alignment vector.
constexpr float SENSOR_ALIGN_VOLTAGE = 0.20f;
constexpr long PWM_FREQUENCY_HZ = 20000;
constexpr uint32_t MT6701_I2C_HZ = 400000;

// Current PI starting point for this low-resistance motor. These gains do not
// affect rotor-angle estimation. Refine them after measuring motor inductance.
constexpr float CURRENT_P = 0.20f;
constexpr float CURRENT_I = 200.0f;
constexpr float CURRENT_FILTER_TF = 0.0005f;

constexpr float VELOCITY_P = 0.05f;
constexpr float VELOCITY_I = 0.50f;
constexpr float VELOCITY_FILTER_TF = 0.01f;
constexpr float ANGLE_P = 10.0f;
constexpr float VELOCITY_LIMIT = 20.0f;

// These are the exact register values produced by configureDRV8303().
// Reading them back proves both SPI directions work. A status value of zero
// cannot be used for that test because zero is a valid DRV8303 reset value.
constexpr uint16_t EXPECTED_DRV_CONTROL1 = 0x0001;
constexpr uint16_t EXPECTED_DRV_CONTROL2 = 0x000C;

// PA3 divider: Vin -> 7.5k -> PA3 -> 1k -> GND.
constexpr uint8_t BUS_VOLTAGE_PIN = PA3;
constexpr float ADC_REFERENCE_V = 3.3f;
constexpr float ADC_FULL_SCALE = 4095.0f;
constexpr float BUS_DIVIDER_RATIO = (7.5f + 1.0f) / 1.0f;  // 8.5
constexpr float BUS_UNDERVOLTAGE = 6.0f;
constexpr float BUS_OVERVOLTAGE = 26.0f;

bool setupReady = false;
bool pwmReady = false;
bool runtimeFault = false;
const char* runtimeFaultReason = "none";
float startupBusVoltage = EXPECTED_BUS_VOLTAGE;

// Use the same startup measurement as FOCCalibration. This is called before
// current_sense.init() takes ownership of the STM32 ADC configuration.
float readBusVoltageAtStartup() {
  uint32_t sum = 0;
  constexpr int samples = 16;
  for (int i = 0; i < samples; ++i) sum += analogRead(BUS_VOLTAGE_PIN);
  float adcCounts = static_cast<float>(sum) / samples;
  return adcCounts * (ADC_REFERENCE_V / ADC_FULL_SCALE) * BUS_DIVIDER_RATIO;
}

void configureDRV8303() {
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  // Match the working OpenLoopWindup configuration. Latch shutdown can turn
  // the entire bridge off on the first alignment transient and leave
  // SimpleFOC waiting for rotor movement that can no longer happen.
  drv8303.setOCPMode(DRV8303::OCP_CURRENT_LIMIT);
  drv8303.setOcOffTimeMode(false);  // cycle-by-cycle current limiting
  drv8303.setOCAdjSet(0);  // lowest VDS emergency threshold, 60 mV
}

void printDRV8303FaultDetails(const DRV8303::Status1& status) {
  MySerial.print("DRV8303 STATUS1=0x");
  MySerial.print(status.raw, HEX);
  MySerial.print(" FAULT=");
  MySerial.print(status.fault);
  MySerial.print(" GVDD_UV=");
  MySerial.print(status.gvdd_uv);
  MySerial.print(" PVDD_UV=");
  MySerial.print(status.pvdd_uv);
  MySerial.print(" OTSD=");
  MySerial.print(status.otsd);
  MySerial.print(" OTW=");
  MySerial.print(status.otw);
  MySerial.print(" OC[HA,LA,HB,LB,HC,LC]=");
  MySerial.print(status.fetHA_oc);
  MySerial.print(",");
  MySerial.print(status.fetLA_oc);
  MySerial.print(",");
  MySerial.print(status.fetHB_oc);
  MySerial.print(",");
  MySerial.print(status.fetLB_oc);
  MySerial.print(",");
  MySerial.print(status.fetHC_oc);
  MySerial.print(",");
  MySerial.println(status.fetLC_oc);
}

bool configureAndVerifyDRV8303() {
  uint16_t control1 = 0;
  uint16_t control2 = 0;

  // Retry because this is the first SPI traffic immediately after EN_GATE.
  for (int attempt = 1; attempt <= 3; ++attempt) {
    configureDRV8303();
    delay(2);
    control1 = drv8303.readRegister(DRV8303_REG_CONTROL1);
    control2 = drv8303.readRegister(DRV8303_REG_CONTROL2);

    MySerial.print("  SPI attempt ");
    MySerial.print(attempt);
    MySerial.print(": CTRL1=0x");
    MySerial.print(control1, HEX);
    MySerial.print(" (expected 0x");
    MySerial.print(EXPECTED_DRV_CONTROL1, HEX);
    MySerial.print("), CTRL2=0x");
    MySerial.print(control2, HEX);
    MySerial.print(" (expected 0x");
    MySerial.print(EXPECTED_DRV_CONTROL2, HEX);
    MySerial.println(")");

    if (control1 == EXPECTED_DRV_CONTROL1 &&
        control2 == EXPECTED_DRV_CONTROL2) {
      return true;
    }
    delay(5);
  }
  return false;
}

void abortSetup(const char* reason) {
  if (pwmReady) pwm_driver.disable();
  if (drv8303.isGateEnabled()) drv8303.disableGate();
  MySerial.print("SETUP ABORTED: ");
  MySerial.println(reason);
}

void tripRuntimeFault(const char* reason) {
  if (runtimeFault) return;
  runtimeFault = true;
  runtimeFaultReason = reason;
  motor.target = 0.0f;
  motor.disable();
  MySerial.print("RUNTIME FAULT: ");
  MySerial.println(reason);
  MySerial.println("PWM disabled. Reset the board after correcting the cause.");
}

void setTorque(char* cmd) {
  float target = 0.0f;
  command.scalar(&target, cmd);
  if (fabsf(target) > MOTOR_CURRENT_LIMIT) {
    MySerial.println("Rejected: torque current exceeds configured limit.");
    return;
  }
  motor.controller = MotionControlType::torque;
  motor.target = target;
}

void setVelocity(char* cmd) {
  float target = 0.0f;
  command.scalar(&target, cmd);
  if (fabsf(target) > VELOCITY_LIMIT) {
    MySerial.println("Rejected: velocity exceeds configured limit.");
    return;
  }
  motor.controller = MotionControlType::velocity;
  motor.target = target;
}

void setPositionDegrees(char* cmd) {
  float targetDegrees = 0.0f;
  command.scalar(&targetDegrees, cmd);
  motor.controller = MotionControlType::angle;
  motor.target = targetDegrees * PI / 180.0f;
}

void disableMotor(char*) {
  motor.target = 0.0f;
  motor.disable();
  MySerial.println("Motor disabled.");
}

void enableMotor(char*) {
  if (runtimeFault) {
    MySerial.println("Cannot enable while a runtime fault is latched.");
    return;
  }
  motor.target = 0.0f;
  motor.enable();
  MySerial.println("Motor enabled with zero target.");
}

void printStatus(char*) {
  MySerial.print("bus_startup=");
  MySerial.print(startupBusVoltage, 2);
  MySerial.print("V angle=");
  MySerial.print(sensor.getAngle(), 4);
  MySerial.print("rad velocity=");
  MySerial.print(sensor.getVelocity(), 3);
  MySerial.print("rad/s Iq=");
  MySerial.print(motor.current.q, 3);
  MySerial.print("A Id=");
  MySerial.print(motor.current.d, 3);
  MySerial.print("A i2c_error=");
  MySerial.print(sensor.currWireError);
  MySerial.print(" fault=");
  MySerial.println(runtimeFaultReason);
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("\n=== DRV8303 + SimpleFOC Full FOC (MT6701) ===");
  SimpleFOCDebug::enable(&MySerial);

  if (!CALIBRATION_VALUES_ENTERED) {
    MySerial.println("SETUP STOPPED: calibration values have not been entered.");
    MySerial.println("Run the DRV8303_FOCCalibration example once, then");
    MySerial.println("paste its printed calibration block into FullFOC.");
    return;
  }

  // Match the proven OpenLoopWindup startup order: bring up the DRV8303
  // before initializing the ADC, I2C sensor, PWM driver, or motor.
  drv8303.begin();
  MySerial.print("After drv8303.begin(): EN_GATE=");
  MySerial.print(digitalRead(DRV_EN_GATE_PIN));
  MySerial.print(" CS=");
  MySerial.println(digitalRead(DRV_CS_PIN));

  // Status registers legitimately reset to zero. Verify communication by
  // writing known control values and reading them back instead.
  if (!configureAndVerifyDRV8303()) {
    abortSetup("DRV8303 SPI control-register readback failed.");
    return;
  }

  DRV8303::Status1 startupStatus1 = drv8303.readStatus1();
  DRV8303::Status2 startupStatus2 = drv8303.readStatus2();
  MySerial.print("  STATUS1=0x");
  MySerial.print(startupStatus1.raw, HEX);
  MySerial.print(" STATUS2=0x");
  MySerial.println(startupStatus2.raw, HEX);
  if (startupStatus1.fault || startupStatus1.otw) {
    abortSetup("DRV8303 reports a hardware fault at startup.");
    return;
  }

  analogReadResolution(12);
  startupBusVoltage = readBusVoltageAtStartup();
  MySerial.print("Measured DC bus: ");
  MySerial.print(startupBusVoltage, 2);
  MySerial.println(" V");
  if (startupBusVoltage < BUS_UNDERVOLTAGE ||
      startupBusVoltage > BUS_OVERVOLTAGE) {
    abortSetup("DC-bus reading is outside 6-26 V.");
    return;
  }

  // Confirm that enabling PA3 ADC did not disturb the SPI pin configuration.
  uint16_t control1AfterAdc =
      drv8303.readRegister(DRV8303_REG_CONTROL1);
  uint16_t control2AfterAdc =
      drv8303.readRegister(DRV8303_REG_CONTROL2);
  if (control1AfterAdc != EXPECTED_DRV_CONTROL1 ||
      control2AfterAdc != EXPECTED_DRV_CONTROL2) {
    abortSetup("DRV8303 SPI readback changed after PA3 ADC setup.");
    return;
  }

  // Use the exact MT6701 setup already proven by the user's test sketch.
  I2C_MT6701.begin();
  I2C_MT6701.setClock(MT6701_I2C_HZ);
  I2C_MT6701.beginTransmission(MT6701_I2C.chip_address);
  if (I2C_MT6701.endTransmission() != 0) {
    abortSetup("MT6701 did not acknowledge I2C address 0x06.");
    return;
  }
  sensor.init(&I2C_MT6701);
  I2C_MT6701.setClock(MT6701_I2C_HZ);
  sensor.update();
  if (sensor.currWireError != 0 || isnan(sensor.getAngle())) {
    abortSetup("MT6701 angle read failed.");
    return;
  }
  MySerial.print("MT6701 initial angle: ");
  MySerial.print(sensor.getAngle(), 4);
  MySerial.println(" rad");

  // Initialize the proven 6-PWM pinout.
  pwm_driver.voltage_power_supply = startupBusVoltage;
  pwm_driver.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  pwm_driver.pwm_frequency = PWM_FREQUENCY_HZ;
  pwm_driver.dead_zone = 0.02f;
  pwm_driver.init();
  pwmReady = true;

  motor.linkSensor(&sensor);
  motor.linkDriver(&pwm_driver);

  // Restore the phase mapping and polarity found by the one-time calibration
  // before the ADC offsets are measured.
  current_sense.pinA = CAL_CURRENT_PIN_A;
  current_sense.pinB = CAL_CURRENT_PIN_B;
  current_sense.pinC = CAL_CURRENT_PIN_C;
  current_sense.linkDriver(&pwm_driver);

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = false;  // improves low-side ADC sample window
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motor.current_limit = MOTOR_CURRENT_LIMIT;
  motor.voltage_sensor_align = SENSOR_ALIGN_VOLTAGE;
  motor.velocity_limit = VELOCITY_LIMIT;
  motor.sensor_direction = CAL_SENSOR_DIRECTION;
  motor.zero_electric_angle = CAL_ZERO_ELECTRIC_ANGLE;

  motor.PID_current_q.P = CURRENT_P;
  motor.PID_current_q.I = CURRENT_I;
  motor.PID_current_q.D = 0.0f;
  motor.PID_current_d.P = CURRENT_P;
  motor.PID_current_d.I = CURRENT_I;
  motor.PID_current_d.D = 0.0f;
  motor.LPF_current_q.Tf = CURRENT_FILTER_TF;
  motor.LPF_current_d.Tf = CURRENT_FILTER_TF;

  motor.PID_velocity.P = VELOCITY_P;
  motor.PID_velocity.I = VELOCITY_I;
  motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.limit = MOTOR_CURRENT_LIMIT;
  motor.LPF_velocity.Tf = VELOCITY_FILTER_TF;
  motor.P_angle.P = ANGLE_P;
  motor.P_angle.limit = VELOCITY_LIMIT;

  motor.useMonitoring(MySerial);
  if (!motor.init()) {
    abortSetup("motor.init() failed.");
    return;
  }

  // Match SimpleFOC's official STM32 low-side example: PWM must already be
  // enabled before configuring and synchronizing the ADC trigger.
  if (!current_sense.init()) {
    abortSetup("low-side current-sense initialization failed.");
    return;
  }
  current_sense.gain_a = CAL_CURRENT_GAIN_A;
  current_sense.gain_b = CAL_CURRENT_GAIN_B;
  current_sense.gain_c = CAL_CURRENT_GAIN_C;
  current_sense.skip_align = true;
  motor.linkCurrentSense(&current_sense);

  MySerial.println("Starting FOC from stored calibration (no rotor movement).");
  int focInitResult = motor.initFOC();

  // Read the DRV before disabling either the PWM driver or EN_GATE. The old
  // code disabled everything first and hid the fault that stopped alignment.
  DRV8303::Status1 alignmentStatus = drv8303.readStatus1();
  printDRV8303FaultDetails(alignmentStatus);
  if (!focInitResult) {
    motor.disable();
    abortSetup(alignmentStatus.fault
                   ? "motor.initFOC() failed because the DRV8303 faulted."
                   : "stored FOC calibration was rejected.");
    return;
  }

  if (alignmentStatus.fault || alignmentStatus.otw) {
    motor.disable();
    abortSetup("DRV8303 fault after alignment.");
    return;
  }

  motor.target = 0.0f;
  command.add('T', setTorque, "torque current [A]");
  command.add('S', setVelocity, "velocity [rad/s]");
  command.add('P', setPositionDegrees, "position [degrees]");
  command.add('X', disableMotor, "disable motor");
  command.add('E', enableMotor, "enable motor");
  command.add('Q', printStatus, "print status");

  setupReady = true;
  MySerial.println("FOC ready with zero target.");
  MySerial.println("Commands: T0.1, S1, P90, X, E, Q");
  MySerial.println("Begin with T0.05 or S0.5 and increase slowly.");
}

void loop() {
  command.run();
  if (!setupReady || runtimeFault) {
    delay(1);
    return;
  }

  // No delay here: I2C sensor reads, FOC, and current control must run as
  // continuously as possible.
  motor.loopFOC();
  motor.move();

  static uint32_t overcurrentStartedMs = 0;
  float currentMagnitude =
      sqrtf(motor.current.q * motor.current.q +
            motor.current.d * motor.current.d);
  if (isnan(currentMagnitude) || isinf(currentMagnitude)) {
    tripRuntimeFault("invalid current measurement");
    return;
  }
  if (currentMagnitude > SOFTWARE_OVERCURRENT_A) {
    if (overcurrentStartedMs == 0) overcurrentStartedMs = millis();
    if (millis() - overcurrentStartedMs >= 5) {
      tripRuntimeFault("software overcurrent");
      return;
    }
  } else {
    overcurrentStartedMs = 0;
  }

  static uint32_t lastSafetyCheckMs = 0;
  if (millis() - lastSafetyCheckMs >= 100) {
    lastSafetyCheckMs = millis();

    if (sensor.currWireError != 0) {
      tripRuntimeFault("MT6701 I2C communication error");
      return;
    }

    DRV8303::Status1 status = drv8303.readStatus1();
    if (status.otw) {
      tripRuntimeFault("DRV8303 overtemperature warning");
      return;
    }
    if (status.fault) {
      MySerial.print("DRV8303 raw status=0x");
      MySerial.println(status.raw, HEX);
      tripRuntimeFault("DRV8303 hardware fault");
      return;
    }
  }
}
