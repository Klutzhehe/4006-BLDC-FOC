/*
  DRV8303_BringupMonitor.ino

  Hardware bring-up only. There is no FOC, motion controller, target, or
  automatic fault policy in this sketch.

  It initializes:
    - DRV8303 SPI and protection settings
    - MT6701 angle sensor on I2C
    - synchronized PA0/PA1 low-side current sensing
    - PA3 DC-bus measurement

  Serial commands at 115200 baud:
    E  enable the six-PWM bridge at zero phase voltage
    X  disable all six PWM outputs (high impedance)
    P  plot MT6701 position
    B  plot DC-bus voltage
    C  plot phase currents
    A  plot all measurements
    0  stop plotting
    S  stop plotting and show DRV8303 diagnostics
    ?  show this command list

  Requires SimpleFOC 2.4.0 or newer.
*/

#include <SPI.h>
#include <Wire.h>
#include <DRV8303.h>
#include <SimpleFOC.h>
#include "current_sense/hardware_specific/stm32/stm32_mcu.h"

// Confirmed board connections ------------------------------------------------
constexpr uint8_t DRV_CS_PIN = PD2;
constexpr uint8_t DRV_EN_GATE_PIN = PB15;
constexpr uint8_t BUS_VOLTAGE_PIN = PA3;

SPIClass drvSPI(PB5, PB4, PB3);  // MOSI, MISO, SCK
DRV8303 drv8303(DRV_CS_PIN, DRV_EN_GATE_PIN, drvSPI);
HardwareSerial MonitorSerial(PC10, PC11);

TwoWire encoderI2C(PC9, PC8);  // SDA, SCL
MagneticSensorI2C sensor(MT6701_I2C);

BLDCDriver6PWM pwmDriver(PA10, PB1, PA9, PB0, PA8, PA7);
LowsideCurrentSense currentSense(0.002f, 80.0f, PA0, PA1);

// Measurement settings -------------------------------------------------------
constexpr uint32_t MT6701_I2C_HZ = 400000;
constexpr long PWM_FREQUENCY_HZ = 20000;
constexpr uint32_t PLOT_INTERVAL_MS = 20;  // 50 samples/second

// Confirmed current-sense polarity: 1 / (0.002 ohm * 80 V/V) = 6.25 A/V.
constexpr float CURRENT_GAIN_A = -6.25f;
constexpr float CURRENT_GAIN_B = -6.25f;

// PA3: bus -> 7.5k -> PA3 -> 1k -> ground.
constexpr float BUS_DIVIDER_RATIO = 8.5f;
constexpr float ADC_REFERENCE_V = 3.3f;
constexpr float ADC_FULL_SCALE = 4095.0f;
constexpr float BUS_MIN_V = 6.0f;
constexpr float BUS_MAX_V = 26.0f;

enum class PlotMode : uint8_t {
  STOPPED,
  POSITION,
  BUS_VOLTAGE,
  CURRENT,
  ALL
};

PlotMode plotMode = PlotMode::STOPPED;
bool driverReady = false;
bool pwmReady = false;
bool measurementReady = false;
bool bridgeEnabled = false;
float startupBusVoltage = 0.0f;

float readStartupBusVoltage() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; ++i) {
    sum += analogRead(BUS_VOLTAGE_PIN);
  }
  const float counts = static_cast<float>(sum) / 16.0f;
  return counts * (ADC_REFERENCE_V / ADC_FULL_SCALE) *
         BUS_DIVIDER_RATIO;
}

float readRunningBusVoltage() {
  // analogRead() can disturb STM32 injected conversions used by low-side
  // sensing. This SimpleFOC helper safely performs a regular ADC conversion.
  return _readRegularADCVoltage(BUS_VOLTAGE_PIN) * BUS_DIVIDER_RATIO;
}

void configureDRV8303() {
  drv8303.setPWMMode(DRV8303::PWM_MODE_6X);
  drv8303.setGateCurrent(DRV8303::GATE_CURRENT_0_7A);
  drv8303.setGain(DRV8303::GAIN_80V_V);
  drv8303.setOCTWMode(DRV8303::OCTW_REPORT_BOTH);
  drv8303.setOCPMode(DRV8303::OCP_CURRENT_LIMIT);
  drv8303.setOcOffTimeMode(false);  // cycle-by-cycle
  drv8303.setOCAdjSet(0);           // 60 mV VDS threshold
}

bool configureAndVerifyDRV8303() {
  for (int attempt = 1; attempt <= 3; ++attempt) {
    configureDRV8303();
    delay(2);

    const uint16_t control1 =
        drv8303.readRegister(DRV8303_REG_CONTROL1);
    const uint16_t control2 =
        drv8303.readRegister(DRV8303_REG_CONTROL2);

    MonitorSerial.print("DRV SPI attempt ");
    MonitorSerial.print(attempt);
    MonitorSerial.print(": CTRL1=0x");
    MonitorSerial.print(control1, HEX);
    MonitorSerial.print(" CTRL2=0x");
    MonitorSerial.println(control2, HEX);

    if (control1 == 0x0001 && control2 == 0x000C) return true;
    delay(5);
  }
  return false;
}

void printHelp() {
  MonitorSerial.println("\nCommands:");
  MonitorSerial.println("  E  enable bridge at zero phase voltage");
  MonitorSerial.println("  X  disable PWM outputs");
  MonitorSerial.println("  P  plot position_rad and i2c_error");
  MonitorSerial.println("  B  plot dc_bus_V");
  MonitorSerial.println("  C  plot ia_A, ib_A, ic_A, current_A");
  MonitorSerial.println("  A  plot all measurements");
  MonitorSerial.println("  0  stop plotting");
  MonitorSerial.println("  S  show DRV8303 diagnostics");
  MonitorSerial.println("  ?  show commands");
}

void setupFailed(const char* reason) {
  if (pwmReady) pwmDriver.disable();
  if (drv8303.isGateEnabled()) drv8303.disableGate();
  driverReady = false;
  measurementReady = false;
  bridgeEnabled = false;
  MonitorSerial.print("SETUP FAILED: ");
  MonitorSerial.println(reason);
}

void enableBridge() {
  plotMode = PlotMode::STOPPED;
  if (!measurementReady) {
    MonitorSerial.println("Bridge enable rejected: setup is incomplete.");
    return;
  }
  if (bridgeEnabled) {
    MonitorSerial.println("Bridge is already enabled at zero phase voltage.");
    return;
  }

  const DRV8303::Diagnostics diagnostics = drv8303.readDiagnostics();
  if (DRV8303::hasShutdownFault(diagnostics.status1,
                                diagnostics.status2)) {
    MonitorSerial.println("Bridge enable rejected: DRV8303 shutdown fault.");
    DRV8303::printDiagnostics(MonitorSerial, diagnostics);
    return;
  }

  pwmDriver.enable();
  bridgeEnabled = true;
  MonitorSerial.println("Bridge enabled at zero phase voltage.");
  MonitorSerial.println("The motor can electrically brake if the shaft is spun.");
}

void disableBridge() {
  plotMode = PlotMode::STOPPED;
  if (pwmReady) pwmDriver.disable();
  bridgeEnabled = false;
  MonitorSerial.println("PWM outputs disabled (all phases high impedance).");
}

void showDriverDiagnostics() {
  plotMode = PlotMode::STOPPED;
  if (!driverReady) {
    MonitorSerial.println("DRV8303 was not initialized.");
    return;
  }
  drv8303.printDiagnostics(MonitorSerial);
}

void handleSerial() {
  while (MonitorSerial.available()) {
    char command = MonitorSerial.read();
    if (command >= 'a' && command <= 'z') command -= ('a' - 'A');
    if (command == '\r' || command == '\n' || command == ' ') continue;

    switch (command) {
      case 'E': enableBridge(); break;
      case 'X': disableBridge(); break;
      case 'P': plotMode = PlotMode::POSITION; break;
      case 'B': plotMode = PlotMode::BUS_VOLTAGE; break;
      case 'C': plotMode = PlotMode::CURRENT; break;
      case 'A': plotMode = PlotMode::ALL; break;
      case '0':
        plotMode = PlotMode::STOPPED;
        MonitorSerial.println("Plot stopped.");
        break;
      case 'S': showDriverDiagnostics(); break;
      case '?': plotMode = PlotMode::STOPPED; printHelp(); break;
      default:
        plotMode = PlotMode::STOPPED;
        MonitorSerial.print("Unknown command: ");
        MonitorSerial.println(command);
        printHelp();
        break;
    }
  }
}

void readPosition(float &positionRad, uint8_t &wireError) {
  sensor.update();
  positionRad = sensor.getAngle();
  wireError = sensor.currWireError;
}

void readCurrents(float &ia, float &ib, float &ic, float &magnitude) {
  const PhaseCurrent_s phase = currentSense.getPhaseCurrents();
  ia = phase.a;
  ib = phase.b;
  ic = -ia - ib;  // reconstructed third phase: ia + ib + ic = 0

  const float iAlpha = ia;
  const float iBeta = (ia + 2.0f * ib) * 0.57735026919f;
  magnitude = sqrtf(iAlpha * iAlpha + iBeta * iBeta);
}

void printPositionPlot() {
  float positionRad;
  uint8_t wireError;
  readPosition(positionRad, wireError);

  MonitorSerial.print("position_rad:");
  MonitorSerial.print(positionRad, 6);
  MonitorSerial.print('\t');
  MonitorSerial.print("i2c_error:");
  MonitorSerial.println(wireError);
}

void printBusPlot() {
  MonitorSerial.print("dc_bus_V:");
  MonitorSerial.println(readRunningBusVoltage(), 3);
}

void printCurrentPlot() {
  float ia, ib, ic, magnitude;
  readCurrents(ia, ib, ic, magnitude);

  MonitorSerial.print("ia_A:");
  MonitorSerial.print(ia, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("ib_A:");
  MonitorSerial.print(ib, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("ic_A:");
  MonitorSerial.print(ic, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("current_A:");
  MonitorSerial.println(magnitude, 4);
}

void printAllPlot() {
  float positionRad;
  uint8_t wireError;
  float ia, ib, ic, magnitude;

  readPosition(positionRad, wireError);
  readCurrents(ia, ib, ic, magnitude);

  MonitorSerial.print("position_rad:");
  MonitorSerial.print(positionRad, 6);
  MonitorSerial.print('\t');
  MonitorSerial.print("dc_bus_V:");
  MonitorSerial.print(readRunningBusVoltage(), 3);
  MonitorSerial.print('\t');
  MonitorSerial.print("ia_A:");
  MonitorSerial.print(ia, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("ib_A:");
  MonitorSerial.print(ib, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("ic_A:");
  MonitorSerial.print(ic, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("current_A:");
  MonitorSerial.print(magnitude, 4);
  MonitorSerial.print('\t');
  MonitorSerial.print("i2c_error:");
  MonitorSerial.println(wireError);
}

void setup() {
  MonitorSerial.begin(115200);
  delay(500);
  MonitorSerial.println("\n=== DRV8303 hardware bring-up monitor ===");
  SimpleFOCDebug::enable(&MonitorSerial);

  drv8303.begin();
  if (!configureAndVerifyDRV8303()) {
    drv8303.printDiagnostics(MonitorSerial);
    setupFailed("DRV8303 configuration readback.");
    return;
  }
  driverReady = true;

  analogReadResolution(12);
  startupBusVoltage = readStartupBusVoltage();
  MonitorSerial.print("Startup DC bus: ");
  MonitorSerial.print(startupBusVoltage, 3);
  MonitorSerial.println(" V");
  if (startupBusVoltage < BUS_MIN_V || startupBusVoltage > BUS_MAX_V) {
    setupFailed("DC bus is outside 6-26 V.");
    return;
  }

  encoderI2C.begin();
  encoderI2C.setClock(MT6701_I2C_HZ);
  encoderI2C.beginTransmission(MT6701_I2C.chip_address);
  if (encoderI2C.endTransmission() != 0) {
    setupFailed("MT6701 did not acknowledge 0x06.");
    return;
  }
  sensor.init(&encoderI2C);
  encoderI2C.setClock(MT6701_I2C_HZ);
  sensor.update();
  if (sensor.currWireError != 0) {
    setupFailed("MT6701 angle read.");
    return;
  }
  MonitorSerial.print("MT6701 position: ");
  MonitorSerial.print(sensor.getAngle(), 6);
  MonitorSerial.println(" rad");

  pwmDriver.voltage_power_supply = startupBusVoltage;
  pwmDriver.voltage_limit = 1.0f;
  pwmDriver.pwm_frequency = PWM_FREQUENCY_HZ;
  pwmDriver.dead_zone = 0.02f;
  if (!pwmDriver.init()) {
    setupFailed("six-PWM initialization.");
    return;
  }
  pwmReady = true;

  currentSense.linkDriver(&pwmDriver);
  MonitorSerial.println("Keep the motor stationary: calibrating current offsets.");
  pwmDriver.enable();
  if (!currentSense.init()) {
    setupFailed("synchronized current sensing.");
    return;
  }
  currentSense.gain_a = CURRENT_GAIN_A;
  currentSense.gain_b = CURRENT_GAIN_B;
  pwmDriver.disable();
  bridgeEnabled = false;
  measurementReady = true;

  MonitorSerial.println("Current sensor initialized; bridge is disabled.");
  drv8303.printDiagnostics(MonitorSerial);
  printHelp();
}

void loop() {
  handleSerial();
  if (!measurementReady || plotMode == PlotMode::STOPPED) return;

  static uint32_t lastPlotMs = 0;
  const uint32_t now = millis();
  if (now - lastPlotMs < PLOT_INTERVAL_MS) return;
  lastPlotMs = now;

  switch (plotMode) {
    case PlotMode::POSITION: printPositionPlot(); break;
    case PlotMode::BUS_VOLTAGE: printBusPlot(); break;
    case PlotMode::CURRENT: printCurrentPlot(); break;
    case PlotMode::ALL: printAllPlot(); break;
    case PlotMode::STOPPED: break;
  }
}
