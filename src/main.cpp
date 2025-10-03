#include <Arduino.h>
#include "SAMD_PWM.h"
#include <PID_v1.h>
#define BOARD_NAME    "__SAMD21G18A__"
#define TC_INST_NUM       3 
// PWM pin definitions
#define TEC_FAN_PIN   1   // D1
#define PUMP_PIN      2   // D2  
#define FAN_PIN       3   // D3
#define _PWM_LOGLEVEL_       4

// Temperature control pins
#define THERMISTOR_PIN  A7  // Analog input for thermistor
#define DAC_PIN         A0  // DAC output on D0/A0 for buck converter control

// PWM configuration
#define PWM_FREQUENCY   2000.0f  // 2kHz
#define PWM_DUTY_CYCLE  50.0f    // Default 50% duty cycle

// Thermistor configuration
#define THERMISTOR_NOMINAL    10000.0  // Thermistor resistance at 25°C
#define TEMPERATURE_NOMINAL   25.0     // Temperature for nominal resistance (°C)
#define B_COEFFICIENT         3950.0   // Beta coefficient
#define SERIES_RESISTOR       5200.0   // Value of the series resistor (ohms) A7 to GND
#define ADC_REFERENCE         2.23    // ADC reference voltage (MCU default)
#define THERMISTOR_VCC        2.048   // Thermistor circuit supply voltage
#define ADC_RESOLUTION        1024.0   // 10-bit ADC (2^10)

// PID configuration
#define TARGET_TEMP          5.0      // Target temperature in °C
#define PID_SAMPLE_TIME      100      // PID sample time in milliseconds

// PID tuning parameters (tested out ok from 20c for temperature control)
double Kp = 80.0;   // Proportional gain - aggressive for temperature control
double Ki = 10.0;    // Integral gain - moderate to eliminate steady-state error
double Kd = 0.1;    // Derivative gain - helps reduce overshoot

// PID variables
double currentTemp, pidOutput, setpoint;
bool thermistorConnected = true;  // Track thermistor connection state
PID tempPID(&currentTemp, &pidOutput, &setpoint, Kp, Ki, Kd, DIRECT); // REVERSE because higher DAC = lower buck voltage

// PWM instances
SAMD_PWM* tecFanPWM;
SAMD_PWM* pumpPWM;  
SAMD_PWM* fanPWM;

// Function declarations
void initializePWM();
void initializeTemperatureControl();
void setTecFanDutyCycle(float dutyCycle);
void setPumpDutyCycle(float dutyCycle);
void setFanDutyCycle(float dutyCycle);
void setAllDutyCycles(float dutyCycle);
double readTemperature();
void updatePIDControl();
void setDACOutput(double voltage);
void processSerialInput();
void parseAndUpdatePID(String input);
void updatePIDParameters(double newKp, double newKi, double newKd, double newTemp);

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000);  // Wait for Serial or timeout after 5s
  
  Serial.println("\nStarting SAMD21 XIAO Thermoelectric Cooler Control");
  Serial.println("TEC_FAN: D1, PUMP: D2, FAN: D3");
  Serial.println("Thermistor: A7, DAC: D0/A0");
  Serial.println("Target Temperature: -5.0°C");
  Serial.println("PWM Frequency: 2kHz");
  
  // Initialize PWM channels
  initializePWM();
  
  // Initialize temperature control system
  initializeTemperatureControl();
  
  Serial.println("System initialization complete!");
  Serial.println("Temp(°C)\tPID Out\tDAC(V)\tTime(ms)");
  Serial.println("\nPID Tuning: Send 'Kp,Ki,Kd,Temp' (e.g., '2.5,0.1,0.05,5.0') to update parameters and setpoint");
}

void loop() {
  static unsigned long lastPIDUpdate = 0;
  static unsigned long lastSerialOutput = 0;
  
  // Process serial input for PID tuning
  processSerialInput();
  
  // Update PID control every PID_SAMPLE_TIME milliseconds
  if (millis() - lastPIDUpdate >= PID_SAMPLE_TIME) {
    lastPIDUpdate = millis();
    updatePIDControl();
  }
  
  // Output data to serial every 2 seconds for monitoring
  if (millis() - lastSerialOutput >= 100) {
    lastSerialOutput = millis();
    
    Serial.print(currentTemp, 2);
    Serial.print("\t\t");
    Serial.print(pidOutput, 2);
    Serial.print("\t");
    Serial.print(pidOutput * 3.3 / 1023.0, 3);  // Convert PID output to voltage
    Serial.print("\t");
    Serial.println(millis());
  }
}

void initializePWM() {
  // Initialize TEC Fan PWM (D1)
  digitalWrite(TEC_FAN_PIN, HIGH);
  //pwm(TEC_FAN_PIN, 200, 800);
  //pwm(PUMP_PIN, 200, 500);
  //pwm(FAN_PIN, 200, 500);
}









void initializeTemperatureControl() {
  // Set up ADC reference to default 3.3V
  analogReference(AR_INTERNAL2V23);  // Use default 3.3V reference
  
  // Initialize PID
  setpoint = TARGET_TEMP;
  tempPID.SetMode(AUTOMATIC);
  tempPID.SetSampleTime(PID_SAMPLE_TIME);
  tempPID.SetOutputLimits(0, 1023);  // 10-bit DAC output range (0-3.3V)
  
  // Initialize DAC
  analogWriteResolution(10);  // 10-bit DAC resolution for 0-3.3V range
  
  Serial.println("Temperature control initialized");
  Serial.print("Setpoint: ");
  Serial.print(TARGET_TEMP);
  Serial.println("°C");
  Serial.print("PID Parameters - Kp: ");
  Serial.print(Kp);
  Serial.print(", Ki: ");
  Serial.print(Ki);
  Serial.print(", Kd: ");
  Serial.println(Kd);
}

double readTemperature() {
  // Read ADC value
  int adcValue = analogRead(THERMISTOR_PIN);
  
  // Convert ADC value to voltage
  double voltage = (adcValue * ADC_REFERENCE) / ADC_RESOLUTION;
  
  // Calculate thermistor resistance using voltage divider
  // Circuit: 2.44V -> Thermistor -> A7 -> 5.2k -> GND
  // V_A7 = THERMISTOR_VCC * R_series / (R_thermistor + R_series)
  // Solving for R_thermistor: R_thermistor = R_series * (THERMISTOR_VCC - V_A7) / V_A7
  double thermistorResistance;
  
  // Check for disconnection (voltage very close to VCC or GND)
  if (voltage >= (THERMISTOR_VCC - 0.1) || voltage <= 0.1) {
    if (thermistorConnected) {
      Serial.println("WARNING: Thermistor appears to be disconnected!");
      thermistorConnected = false;
    }
    return 999.99; // Return an impossible temperature to indicate error
  }
  
  thermistorResistance = SERIES_RESISTOR * (THERMISTOR_VCC - voltage) / voltage;
  
  // If we get here, thermistor is connected
  if (!thermistorConnected) {
    Serial.println("INFO: Thermistor reconnected - resuming normal operation");
    thermistorConnected = true;
  }
  
  // // Debug output (remove after testing)
  // static unsigned long lastDebug = 0;
  // if (millis() - lastDebug > 5000) {  // Every 5 seconds
  //   lastDebug = millis();
  //   Serial.print("Debug - ADC: ");
  //   Serial.print(adcValue);
  //   Serial.print(", Voltage: ");
  //   Serial.print(voltage, 3);
  //   Serial.print("V, R_thermistor: ");
  //   Serial.print(thermistorResistance, 0);
  //   Serial.println("Ω");
  // }
  
  // Calculate temperature using Beta equation
  double steinhart;
  steinhart = thermistorResistance / THERMISTOR_NOMINAL;     // R/Ro
  steinhart = log(steinhart);                               // ln(R/Ro)
  steinhart /= B_COEFFICIENT;                               // 1/B * ln(R/Ro)
  steinhart += 1.0 / (TEMPERATURE_NOMINAL + 273.15);       // + (1/To)
  steinhart = 1.0 / steinhart;                             // Invert
  steinhart -= 273.15;                                     // Convert to Celsius
  
  return steinhart;
}

void updatePIDControl() {
  // Read current temperature
  currentTemp = readTemperature();
  
  if (!thermistorConnected) {
    // Set safe voltage (2V) when thermistor is disconnected
    // For 10-bit DAC (0-1023), 2V is approximately (2.0/3.3)*1023 ≈ 620
    setDACOutput(620);
    return;
  }
  
  // Normal operation - compute PID output
  tempPID.Compute();
  setDACOutput(pidOutput);
}

void setDACOutput(double pidOutput) {
  // Convert PID output (0-1023) to DAC value
  int dacValue = (int)pidOutput;
  
  // Constrain to valid range (0-1023 for 10-bit, 0-3.3V)
  dacValue = constrain(dacValue, 0, 1023);
  
  // Write to DAC (D0/A0)
  analogWrite(DAC_PIN, dacValue);
}

void processSerialInput() {
  static String inputBuffer = "";
  
  // Check if data is available
  while (Serial.available()) {
    char inChar = Serial.read();
    
    // If newline, process the command
    if (inChar == '\n' || inChar == '\r') {
      if (inputBuffer.length() > 0) {
        parseAndUpdatePID(inputBuffer);
        inputBuffer = "";  // Clear buffer
      }
    } else {
      // Add character to buffer
      inputBuffer += inChar;
    }
  }
}

void parseAndUpdatePID(String input) {
  // Parse input format: "Kp,Ki,Kd,Temp" (e.g., "2.5,0.1,0.05,5.0")
  input.trim();  // Remove whitespace
  
  // Find comma positions
  int firstComma = input.indexOf(',');
  int secondComma = input.indexOf(',', firstComma + 1);
  int thirdComma = input.indexOf(',', secondComma + 1);
  
  if (firstComma == -1 || secondComma == -1 || thirdComma == -1) {
    Serial.println("ERROR: Invalid format. Use 'Kp,Ki,Kd,Temp' (e.g., '2.5,0.1,0.05,5.0')");
    return;
  }
  
  // Extract values
  String kpStr = input.substring(0, firstComma);
  String kiStr = input.substring(firstComma + 1, secondComma);
  String kdStr = input.substring(secondComma + 1, thirdComma);
  String tempStr = input.substring(thirdComma + 1);
  
  // Convert to double
  double newKp = kpStr.toDouble();
  double newKi = kiStr.toDouble();
  double newKd = kdStr.toDouble();
  double newTemp = tempStr.toDouble();
  
  // Validate ranges (basic sanity check)
  if (newKp < 0 || newKp > 1000 || newKi < 0 || newKi > 100 || newKd < 0 || newKd > 100) {
    Serial.println("ERROR: PID values out of reasonable range");
    Serial.println("  Kp: 0-1000, Ki: 0-100, Kd: 0-100");
    return;
  }
  
  // Validate temperature range (-20 to +40°C should be reasonable)
  if (newTemp < -20 || newTemp > 40) {
    Serial.println("ERROR: Temperature setpoint out of reasonable range (-20°C to +40°C)");
    return;
  }
  
  // Update PID parameters and temperature setpoint
  updatePIDParameters(newKp, newKi, newKd, newTemp);
}

void updatePIDParameters(double newKp, double newKi, double newKd, double newTemp) {
  // Update global variables
  Kp = newKp;
  Ki = newKi;
  Kd = newKd;
  setpoint = newTemp;
  
  // Update PID controller
  tempPID.SetTunings(Kp, Ki, Kd);
  
  // Provide feedback
  Serial.println("=== Parameters Updated ===");
  Serial.print("New Kp: ");
  Serial.println(Kp, 3);
  Serial.print("New Ki: ");
  Serial.println(Ki, 3);
  Serial.print("New Kd: ");
  Serial.println(Kd, 3);
  Serial.print("New Setpoint: ");
  Serial.print(setpoint, 1);
  Serial.println("°C");
  Serial.println("========================");
}