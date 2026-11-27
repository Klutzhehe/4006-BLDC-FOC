/*
  DRV8303_FOCCalibration.ino

  Run this sketch once with the motor unloaded and free to move. It calibrates:
    - MT6701 sensor direction
    - motor electrical-zero angle
    - verifies the fixed PA0/PA1 low-side current-sense response

  It then prints a block to paste into DRV8303_FullFOC. FullFOC uses those
  values to start without moving the rotor.

  Hardware:
    MCU:       STM32G431RBT6
    Encoder:   MT6701 I2C, PC9 SDA / PC8 SCL
    DRV8303:   PB5 MOSI / PB4 MISO / PB3 SCK, PD2 CS, PB15 EN_GATE
    PWM:       PA10/PB1, PA9/PB0, PA8/PA7
    Currents:  PA0 and PA1, 2 mOhm shunts, DRV8303 gain 80 V/V
    DC bus:    PA3, 7.5k high-side / 1k low-side divider
*/

#include <SPI.h>
#include <Wire.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

constexpr uint8_t DRV_CS_PIN = PD2;
constexpr uint8_t DRV_EN_GATE_PIN = PB15;
constexpr uint8_t BUS_VOLTAGE_PIN = PA3;

SPIClass mySPI(PB5, PB4, PB3);  // MOSI, MISO, SCK
DRV8303 drv8303(DRV_CS_PIN, DRV_EN_GATE_PIN, mySPI);
HardwareSerial MySerial(PC10, PC11);

TwoWire I2C_MT6701(PC9, PC8);  // SDA, SCL
MagneticSensorI2C sensor(MT6701_I2C);

BLDCDriver6PWM pwm_driver(PA10, PB1, PA9, PB0, PA8, PA7);
// Confirmed board routing: DRV8303 SO1/phase A -> PA0 and SO2/phase B -> PA1.
// REF is grounded, so this is an intentionally unipolar low-side topology.
LowsideCurrentSense current_sense(0.002f, 80.0f, _NC, PA0, PA1);
BLDCMotor motor(7);  // pp check measured ~14.85, not the assumed 7

constexpr float MOTOR_VOLTAGE_LIMIT = 2.0f;
constexpr float MOTOR_CURRENT_LIMIT = 1.0f;
constexpr float SENSOR_ALIGN_VOLTAGE = 0.5f;
// Use the lowest value that produces a clear response on both shunts.
// This voltage is used only for the printed diagnostic; automatic current-
// sense alignment is incompatible with this ground-referenced topology.
constexpr float CURRENT_SENSE_TEST_VOLTAGE = 0.75f;
// SimpleFOC's low-side documentation recommends about 20 kHz to leave enough
// time for synchronized ADC conversion while the low-side MOSFETs are on.
constexpr long PWM_FREQUENCY_HZ = 20000;
constexpr uint32_t MT6701_I2C_HZ = 400000;

constexpr float ADC_REFERENCE_V = 3.3f;
constexpr float ADC_FULL_SCALE = 4095.0f;
constexpr float BUS_DIVIDER_RATIO = 8.5f;
constexpr float BUS_UNDERVOLTAGE = 6.0f;
constexpr float BUS_OVERVOLTAGE = 26.0f;

constexpr uint16_t EXPECTED_DRV_CONTROL1 = 0x0001;
constexpr uint16_t EXPECTED_DRV_CONTROL2 = 0x000C;

bool pwmReady = false;
bool motorReady = false;
float lastDrivenAngleDelta = 0.0f;
uint16_t lastDrivenDRVStatus = 0;

float readBusVoltage() {
  uint32_t sum = 0;
  constexpr int samples = 16;
  for (int i = 0; i < samples; ++i) {
    sum += analogRead(BUS_VOLTAGE_PIN);
  }
  float counts = static_cast<float>(sum) / samples;
  return counts * (ADC_REFERENCE_V / ADC_FULL_SCALE) * BUS_DIVIDER_RATIO;
}

void configureDRV8303() {
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  drv8303.setOCPMode(DRV8303::OCP_CURRENT_LIMIT);
  drv8303.setOcOffTimeMode(false);
  drv8303.setOCAdjSet(0);
}

bool configureAndVerifyDRV8303() {
  for (int attempt = 1; attempt <= 3; ++attempt) {
    configureDRV8303();
    delay(2);
    uint16_t control1 =
        drv8303.readRegister(DRV8303_REG_CONTROL1);
    uint16_t control2 =
        drv8303.readRegister(DRV8303_REG_CONTROL2);

    MySerial.print("SPI attempt ");
    MySerial.print(attempt);
    MySerial.print(": CTRL1=0x");
    MySerial.print(control1, HEX);
    MySerial.print(" CTRL2=0x");
    MySerial.println(control2, HEX);

    if (control1 == EXPECTED_DRV_CONTROL1 &&
        control2 == EXPECTED_DRV_CONTROL2) {
      return true;
    }
    delay(5);
  }
  return false;
}

void printDRV8303Status(const DRV8303::Status1& status) {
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

void stopHardware() {
  if (motorReady) {
    motor.disable();
  } else if (pwmReady) {
    pwm_driver.disable();
  }
  if (drv8303.isGateEnabled()) drv8303.disableGate();
}

void failCalibration(const char* reason) {
  stopHardware();
  MySerial.print("CALIBRATION FAILED: ");
  MySerial.println(reason);
  MySerial.println("No calibration block was produced.");
}

void printPinName(int pin) {
  if (pin == PA0) {
    MySerial.print("PA0");
  } else if (pin == PA1) {
    MySerial.print("PA1");
  } else if (pin == NOT_SET) {
    MySerial.print("NOT_SET");
  } else {
    MySerial.print(pin);
    MySerial.print(" /* verify this numeric pin */");
  }
}

void printPinAssignment(const char* name, int pin) {
  MySerial.print("constexpr int ");
  MySerial.print(name);
  MySerial.print(" = ");
  printPinName(pin);
  MySerial.println(";");
}

void printGainAssignment(const char* name, float gain) {
  MySerial.print("constexpr float ");
  MySerial.print(name);
  MySerial.print(" = ");
  MySerial.print(gain, 8);
  MySerial.println("f;");
}

void printCalibrationBlock() {
  MySerial.println();
  MySerial.println("=== COPY THIS BLOCK INTO DRV8303_FullFOC ===");
  MySerial.println("constexpr bool CALIBRATION_VALUES_ENTERED = true;");
  MySerial.print("constexpr Direction CAL_SENSOR_DIRECTION = Direction::");
  MySerial.print(motor.sensor_direction == Direction::CW ? "CW" : "CCW");
  MySerial.println(";");
  MySerial.print("constexpr float CAL_ZERO_ELECTRIC_ANGLE = ");
  MySerial.print(motor.zero_electric_angle, 8);
  MySerial.println("f;");

  printPinAssignment("CAL_CURRENT_PIN_A", current_sense.pinA);
  printPinAssignment("CAL_CURRENT_PIN_B", current_sense.pinB);
  printPinAssignment("CAL_CURRENT_PIN_C", current_sense.pinC);
  printGainAssignment("CAL_CURRENT_GAIN_A", current_sense.gain_a);
  printGainAssignment("CAL_CURRENT_GAIN_B", current_sense.gain_b);
  printGainAssignment("CAL_CURRENT_GAIN_C", current_sense.gain_c);
  MySerial.println("=== END CALIBRATION BLOCK ===");
  MySerial.println();
}

PhaseCurrent_s measureDrivenPhase(float ua, float ub, float uc) {
  sensor.update();
  float angleBefore = sensor.getAngle();

  constexpr int rampSteps = 50;
  for (int i = 1; i <= rampSteps; ++i) {
    float scale = static_cast<float>(i) / rampSteps;
    pwm_driver.setPwm(ua * scale, ub * scale, uc * scale);
    delay(2);
  }
  delay(150);
  PhaseCurrent_s currents = current_sense.readAverageCurrents(50);
  pwm_driver.setPwm(0.0f, 0.0f, 0.0f);
  delay(100);

  sensor.update();
  lastDrivenAngleDelta = sensor.getAngle() - angleBefore;
  lastDrivenDRVStatus = drv8303.readStatus1().raw;
  return currents;
}

void printCurrentResponse(const char* drivenPhase,
                          const PhaseCurrent_s& currents) {
  MySerial.print("  drive ");
  MySerial.print(drivenPhase);
  MySerial.print(": logical-A=");
  MySerial.print(currents.a, 4);
  MySerial.print(" A, logical-B=");
  MySerial.print(currents.b, 4);
  MySerial.print(" A, logical-C=");
  MySerial.print(currents.c, 4);
  MySerial.print(" A, angle_delta=");
  MySerial.print(lastDrivenAngleDelta, 5);
  MySerial.print(" rad, DRV_STATUS1=0x");
  MySerial.println(lastDrivenDRVStatus, HEX);
}

bool printCurrentSenseDiagnostic() {
  MySerial.println();
  MySerial.print("Current-sense raw phase response at ");
  MySerial.print(CURRENT_SENSE_TEST_VOLTAGE, 2);
  MySerial.println(" V:");
  MySerial.print("  logical A pin=");
  printPinName(current_sense.pinA);
  MySerial.print(", logical B pin=");
  printPinName(current_sense.pinB);
  MySerial.print(", logical C pin=");
  printPinName(current_sense.pinC);
  MySerial.println();
  MySerial.print("  zero-current offsets: logical-A=");
  MySerial.print(current_sense.offset_ia, 4);
  MySerial.print(" V, logical-B=");
  MySerial.print(current_sense.offset_ib, 4);
  MySerial.print(" V, logical-C=");
  MySerial.print(current_sense.offset_ic, 4);
  MySerial.println(" V");

  PhaseCurrent_s driveA =
      measureDrivenPhase(CURRENT_SENSE_TEST_VOLTAGE, 0.0f, 0.0f);
  printCurrentResponse("A", driveA);
  PhaseCurrent_s driveB =
      measureDrivenPhase(0.0f, CURRENT_SENSE_TEST_VOLTAGE, 0.0f);
  printCurrentResponse("B", driveB);
  PhaseCurrent_s driveC =
      measureDrivenPhase(0.0f, 0.0f, CURRENT_SENSE_TEST_VOLTAGE);
  printCurrentResponse("C", driveC);
  MySerial.println();
  return true;
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("\n=== DRV8303 One-Time FOC Calibration ===");
  MySerial.println("Remove mechanical load and keep clear of the rotor.");
  MySerial.println("The rotor will move forward, backward, and hold briefly.");
  SimpleFOCDebug::enable(&MySerial);

  drv8303.begin();
  MySerial.print("After drv8303.begin(): EN_GATE=");
  MySerial.print(digitalRead(DRV_EN_GATE_PIN));
  MySerial.print(" CS=");
  MySerial.println(digitalRead(DRV_CS_PIN));
  if (!configureAndVerifyDRV8303()) {
    failCalibration("DRV8303 SPI control-register readback failed.");
    return;
  }

  DRV8303::Status1 startupStatus = drv8303.readStatus1();
  printDRV8303Status(startupStatus);
  if (startupStatus.fault || startupStatus.otw) {
    failCalibration("DRV8303 reports a startup fault.");
    return;
  }

  analogReadResolution(12);
  float busVoltage = readBusVoltage();
  MySerial.print("Measured DC bus: ");
  MySerial.print(busVoltage, 2);
  MySerial.println(" V");
  if (busVoltage < BUS_UNDERVOLTAGE ||
      busVoltage > BUS_OVERVOLTAGE) {
    failCalibration("DC bus is outside 6-26 V.");
    return;
  }

  I2C_MT6701.begin();
  I2C_MT6701.setClock(MT6701_I2C_HZ);
  I2C_MT6701.beginTransmission(MT6701_I2C.chip_address);
  if (I2C_MT6701.endTransmission() != 0) {
    failCalibration("MT6701 did not acknowledge I2C address 0x06.");
    return;
  }
  sensor.init(&I2C_MT6701);
  I2C_MT6701.setClock(MT6701_I2C_HZ);
  sensor.update();
  if (sensor.currWireError != 0 || isnan(sensor.getAngle())) {
    failCalibration("MT6701 angle read failed.");
    return;
  }
  MySerial.print("MT6701 initial angle: ");
  MySerial.print(sensor.getAngle(), 6);
  MySerial.println(" rad");

  pwm_driver.voltage_power_supply = busVoltage;
  pwm_driver.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  pwm_driver.pwm_frequency = PWM_FREQUENCY_HZ;
  pwm_driver.dead_zone = 0.02f;
  if (!pwm_driver.init()) {
    failCalibration("six-PWM driver initialization failed.");
    return;
  }
  pwmReady = true;

  motor.linkSensor(&sensor);
  motor.linkDriver(&pwm_driver);
  current_sense.linkDriver(&pwm_driver);

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = false;
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motor.current_limit = MOTOR_CURRENT_LIMIT;
  motor.voltage_sensor_align = SENSOR_ALIGN_VOLTAGE;
  motor.velocity_limit = 20.0f;

  motor.PID_current_q.P = 0.20f;
  motor.PID_current_q.I = 200.0f;
  motor.PID_current_d.P = 0.20f;
  motor.PID_current_d.I = 200.0f;

  motor.useMonitoring(MySerial);
  if (!motor.init()) {
    failCalibration("motor.init() failed.");
    return;
  }
  motorReady = true;

  // Follow SimpleFOC's official STM32/DRV8302 low-side example order:
  // enable the motor/PWM first, then configure synchronized ADC sampling.
  if (!current_sense.init()) {
    failCalibration("low-side current-sense initialization failed.");
    return;
  }
  // The official DRV8302 low-side example uses inverted current gains. This
  // board also has REF grounded and uses the same unipolar low-side scheme.
  current_sense.gain_a *= -1.0f;
  current_sense.gain_b *= -1.0f;
  motor.linkCurrentSense(&current_sense);

  // The DRV8303 REF pin is grounded on this board. Keep the confirmed phase
  // mapping and inverted gains: SimpleFOC's automatic driverAlign() expects a
  // signed current relationship and rejects this unipolar low-side topology.
  current_sense.skip_align = true;
  MySerial.print("Starting MT6701 calibration at ");
  MySerial.print(SENSOR_ALIGN_VOLTAGE, 2);
  MySerial.println(" V...");
  int sensorCalibrationResult = motor.initFOC();

  DRV8303::Status1 alignmentStatus = drv8303.readStatus1();
  printDRV8303Status(alignmentStatus);
  if (!sensorCalibrationResult) {
    failCalibration(alignmentStatus.fault
                        ? "DRV8303 faulted during MT6701 calibration."
                        : "SimpleFOC did not detect valid rotor movement.");
    return;
  }
  if (alignmentStatus.fault || alignmentStatus.otw) {
    failCalibration("DRV8303 reported a fault after calibration.");
    return;
  }
  if (!motor.pp_check_result) {
    failCalibration("pole-pair check failed; do not use these values.");
    return;
  }

  MySerial.print("MT6701 result: Direction::");
  MySerial.print(motor.sensor_direction == Direction::CW ? "CW" : "CCW");
  MySerial.print(", zero_electric_angle=");
  MySerial.println(motor.zero_electric_angle, 8);


  // Print the response for inspection, but do not let driverAlign() rewrite
  // the confirmed mapping or gain signs.
  printCurrentSenseDiagnostic();
  MySerial.println("Current-sense auto-alignment skipped (REF=0 V low-side topology).");
  MySerial.println("Using fixed mapping: PA0=phase A/SO1, PA1=phase B/SO2.");
  MySerial.println("Using fixed inverted current gains.");

  printCalibrationBlock();
  stopHardware();
  MySerial.println("Calibration complete. Motor and gate driver are disabled.");
}

void loop() {
  delay(1000);
}
