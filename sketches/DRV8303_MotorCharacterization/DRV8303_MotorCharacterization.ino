/*
  DRV8303_MotorCharacterization.ino

  Measures the motor resistance and D/Q inductance needed by the sensorless
  flux observer. Requires Simple FOC 2.4.0 or newer.

  Remove any propeller/load, mechanically secure the motor, and begin with a
  current-limited supply. The test applies short voltage vectors and can make
  the rotor twitch.
*/

#include <SPI.h>
#include <DRV8303.h>
#include <SimpleFOC.h>

SPIClass mySPI(PB5, PB4, PB3);
DRV8303 drv8303(PD2, PB15, mySPI);
HardwareSerial MySerial(PC10, PC11);
BLDCDriver6PWM pwm_driver(PA10, PB1, PA9, PB0, PA8, PA7);
LowsideCurrentSense current_sense(0.002f, 80.0f, PA0, PA1);
BLDCMotor motor(7);

constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float TEST_VOLTAGE = 0.20f;
constexpr long PWM_FREQUENCY_HZ = 25000;

bool pwmHardwareReady = false;

void configureDRV8303() {
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  drv8303.setOCPMode(DRV8303::OCP_LATCH_SHUTDOWN);
  drv8303.setOCAdjSet(0);
}

void haltWithMotorOff(const char* reason) {
  if (pwmHardwareReady) pwm_driver.disable();
  if (drv8303.isGateEnabled()) drv8303.disableGate();
  MySerial.print("STOPPED: ");
  MySerial.println(reason);
  while (true) delay(1000);
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("\n=== DRV8303 Motor Characterization ===");
  MySerial.println("Keep the motor unloaded and mechanically secured.");
  SimpleFOCDebug::enable(&MySerial);

  drv8303.begin();
  DRV8303::Status2 status2 = drv8303.readStatus2();
  if (status2.raw == 0x0000 || status2.raw == 0x07FF) {
    haltWithMotorOff("DRV8303 SPI is not responding.");
  }
  configureDRV8303();

  pwm_driver.voltage_power_supply = SUPPLY_VOLTAGE;
  pwm_driver.voltage_limit = TEST_VOLTAGE;
  pwm_driver.pwm_frequency = PWM_FREQUENCY_HZ;
  pwm_driver.dead_zone = 0.02f;
  pwm_driver.init();
  pwmHardwareReady = true;

  motor.linkDriver(&pwm_driver);
  current_sense.linkDriver(&pwm_driver);
  if (!current_sense.init()) {
    haltWithMotorOff("current-sense initialization failed.");
  }
  motor.linkCurrentSense(&current_sense);

  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = TEST_VOLTAGE;
  motor.voltage_sensor_align = TEST_VOLTAGE;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = false;

  if (!motor.init()) {
    haltWithMotorOff("motor initialization failed.");
  }
  if (!motor.initFOC()) {
    haltWithMotorOff("current-sense phase alignment failed.");
  }

  DRV8303::Status1 before = drv8303.readStatus1();
  if (before.fault || before.otw) {
    MySerial.print("DRV8303 status before test=0x");
    MySerial.println(before.raw, HEX);
    haltWithMotorOff("gate-driver fault.");
  }

  MySerial.print("Characterizing at ");
  MySerial.print(TEST_VOLTAGE, 3);
  MySerial.println(" V...");
  int result = motor.characteriseMotor(TEST_VOLTAGE);
  motor.disable();

  DRV8303::Status1 after = drv8303.readStatus1();
  if (after.fault || after.otw) {
    MySerial.print("DRV8303 status after test=0x");
    MySerial.println(after.raw, HEX);
  }
  if (result != 0) {
    MySerial.print("Characterization failed, code ");
    MySerial.println(result);
    MySerial.println("Do not raise TEST_VOLTAGE until current-sense wiring is verified.");
    return;
  }

  MySerial.println("\nCopy these values into DRV8303_SensorlessESC:");
  MySerial.print("MOTOR_PHASE_RESISTANCE_OHM = ");
  MySerial.print(motor.phase_resistance, 7);
  MySerial.println("f;");
  MySerial.print("MOTOR_PHASE_INDUCTANCE_H = ");
  MySerial.print(motor.phase_inductance, 9);
  MySerial.println("f;");
  MySerial.print("Measured Ld = ");
  MySerial.print(motor.axis_inductance.d, 9);
  MySerial.println(" H");
  MySerial.print("Measured Lq = ");
  MySerial.print(motor.axis_inductance.q, 9);
  MySerial.println(" H");
  MySerial.println("Motor disabled. Reset the board to repeat.");
}

void loop() {
  delay(1000);
}
