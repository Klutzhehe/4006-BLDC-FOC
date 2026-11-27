/*
  DRV8303_SensorlessESC.ino

  The official SimpleFOC sensorless example, adapted only for this board:
  https://docs.simplefoc.com/sensorless_foc_nucleo_example

  Hardware:
    STM32G431
    DRV8303, 6-PWM
    two 2 mOhm low-side shunts, DRV8303 amplifier gain 80 V/V

  Required Arduino libraries:
    Simple FOC 2.4.0+
    SimpleFOCDrivers 1.0.9+
*/

#include <SPI.h>
#include <DRV8303.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.h>

// Same pins as the working OpenLoopWindup example.
SPIClass mySPI(PB5, PB4, PB3);  // MOSI, MISO, SCK
DRV8303 drv8303(PD2, PB15, mySPI);  // CS, EN_GATE
HardwareSerial MySerial(PC10, PC11);
BLDCDriver6PWM pwm_driver(PA10, PB1, PA9, PB0, PA8, PA7);
LowsideCurrentSense current_sense(0.002f, 80.0f, PA0, PA1);

// The flux observer requires all four motor parameters.
constexpr int MOTOR_POLE_PAIRS = 7;
constexpr float MOTOR_PHASE_RESISTANCE_OHM = 0.170f;

// Fill these in before running. The safe construction values only prevent a
// divide-by-zero in the global observer constructor; setup() refuses to drive.
constexpr float MOTOR_KV_RPM_PER_V = 0.0f;
constexpr float MOTOR_PHASE_INDUCTANCE_H = 0.0f;
constexpr float SAFE_MODEL_KV =
    MOTOR_KV_RPM_PER_V > 0.0f ? MOTOR_KV_RPM_PER_V : 1.0f;
constexpr float SAFE_MODEL_INDUCTANCE =
    MOTOR_PHASE_INDUCTANCE_H > 0.0f ? MOTOR_PHASE_INDUCTANCE_H : 1.0e-6f;

BLDCMotor motor(MOTOR_POLE_PAIRS, MOTOR_PHASE_RESISTANCE_OHM,
                SAFE_MODEL_KV, SAFE_MODEL_INDUCTANCE);
MXLEMMINGObserverSensor observer(motor);

Commander command(MySerial);
void doMotor(char* cmd) {
  command.motor(&motor, cmd);
}

constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float VOLTAGE_LIMIT = 3.0f;
constexpr float CURRENT_LIMIT = 1.0f;
constexpr float ALIGN_VOLTAGE = 0.20f;
bool setupReady = false;

bool motorParametersValid() {
  return MOTOR_POLE_PAIRS > 0 &&
         MOTOR_PHASE_RESISTANCE_OHM > 0.0f &&
         MOTOR_KV_RPM_PER_V > 0.0f &&
         MOTOR_PHASE_INDUCTANCE_H > 0.0f;
}

void configureDRV8303() {
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);

  // Hardware emergency protection. Normal current limiting is done from the
  // 2 mOhm shunts by SimpleFOC.
  drv8303.setOCPMode(DRV8303::OCP_LATCH_SHUTDOWN);
  drv8303.setOCAdjSet(0);  // lowest VDS threshold: 60 mV
}

void setup() {
  MySerial.begin(115200);
  delay(500);
  MySerial.println("\n=== DRV8303 SimpleFOC Sensorless Example ===");

  if (!motorParametersValid()) {
    MySerial.println("STOP: enter MOTOR_KV_RPM_PER_V and");
    MySerial.println("MOTOR_PHASE_INDUCTANCE_H before running.");
    MySerial.println("Use DRV8303_MotorCharacterization for inductance.");
    return;
  }

  SimpleFOCDebug::enable(&MySerial);

  // DRV8303 SPI configuration.
  drv8303.begin();
  DRV8303::Status2 status2 = drv8303.readStatus2();
  if (status2.raw == 0x0000 || status2.raw == 0x07FF) {
    MySerial.println("STOP: DRV8303 is not responding on SPI.");
    drv8303.disableGate();
    return;
  }
  configureDRV8303();

  // Official SimpleFOC sensorless-example flow starts here.
  motor.linkSensor(&observer);

  pwm_driver.voltage_power_supply = SUPPLY_VOLTAGE;
  pwm_driver.voltage_limit = VOLTAGE_LIMIT;
  pwm_driver.pwm_frequency = 25000;
  pwm_driver.dead_zone = 0.02f;
  pwm_driver.init();
  motor.linkDriver(&pwm_driver);

  current_sense.linkDriver(&pwm_driver);
  if (!current_sense.init()) {
    MySerial.println("STOP: low-side current-sense initialization failed.");
    pwm_driver.disable();
    return;
  }
  motor.linkCurrentSense(&current_sense);

  // Same control mode as the official example: the target is q-axis current
  // in amps, so current is also the torque limit.
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.current_limit = CURRENT_LIMIT;
  motor.voltage_limit = VOLTAGE_LIMIT;
  motor.voltage_sensor_align = ALIGN_VOLTAGE;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = false;  // longer low-side ADC sampling window

  if (!motor.init()) {
    MySerial.println("STOP: motor.init() failed.");
    pwm_driver.disable();
    return;
  }

  // The flux observer directly supplies rotor electrical angle. As in the
  // official example, skip encoder direction and electrical-zero alignment.
  motor.sensor_direction = Direction::CW;
  motor.zero_electric_angle = 0.0f;
  if (!motor.initFOC()) {
    MySerial.println("STOP: motor.initFOC() / current-sense alignment failed.");
    motor.disable();
    return;
  }

  // Use the measured R/L model to choose conservative current-loop gains.
  if (motor.tuneCurrentController(500.0f) != 0) {
    MySerial.println("STOP: automatic current-controller tuning failed.");
    motor.disable();
    return;
  }

  DRV8303::Status1 status1 = drv8303.readStatus1();
  if (status1.fault || status1.otw) {
    MySerial.print("STOP: DRV8303 status=0x");
    MySerial.println(status1.raw, HEX);
    motor.disable();
    return;
  }

  motor.target = 0.0f;
  motor.monitor_downsample = 100;
  motor.monitor_variables = _MON_TARGET | _MON_CURR_Q | _MON_CURR_D |
                            _MON_VEL | _MON_ANGLE;
  motor.useMonitoring(MySerial);

  command.add('M', doMotor, "motor");
  setupReady = true;
  MySerial.println("Motor ready. Start unloaded and use a small current.");
  MySerial.println("Example: M0.2 commands 0.2 A q-axis current; M0 stops.");
}

void loop() {
  if (!setupReady) {
    delay(10);
    return;
  }

  // These are the same four calls as the official SimpleFOC example.
  motor.loopFOC();
  motor.move();
  motor.monitor();
  command.run();

  // DRV8303-specific addition: stop rather than repeatedly resetting faults.
  static uint32_t lastFaultCheckMs = 0;
  if (millis() - lastFaultCheckMs >= 100) {
    lastFaultCheckMs = millis();
    DRV8303::Status1 status = drv8303.readStatus1();
    if (status.fault || status.otw) {
      motor.disable();
      MySerial.print("DRV8303 FAULT: PWM disabled, raw=0x");
      MySerial.println(status.raw, HEX);
      while (true) delay(1000);
    }
  }
}
