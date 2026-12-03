#include <SimpleFOC.h>

const int BUTTON_PIN = 7;
const int POT_PIN = A1;

unsigned long lastPrintTime = 0;
const unsigned long printIntervalMs = 200;

// Motor instance (iPower GM3506)
BLDCMotor motor = BLDCMotor(11); // (number of pole pairs in motor)

// Driver instance
BLDCDriver3PWM driver = BLDCDriver3PWM(11, 10, 9, 8); // (PWM signal for phase A, B, C, enable pin)

// Target velocity in rad/s (updated from 10k pot on A1)
float target_velocity = 0.1f * ((2.0f * _PI) / 60.0f);

// Commander instance
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_velocity, cmd); }

const float MAX_RPM = 200.0f;

float rpmToRadPerSec(float rpm) {
  return rpm * ((2.0f * _PI) / 60.0f);
}

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(POT_PIN, INPUT);

  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);

  driver.voltage_power_supply = 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  motor.voltage_limit = 2.5f; // Volts
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
}

void loop() {
  motor.loopFOC();

  // Read pot
  int pot_raw = analogRead(POT_PIN);
  float target_rpm = ((float)pot_raw / 1023.0f) * MAX_RPM;
  target_velocity = rpmToRadPerSec(target_rpm);

  bool button_pressed = (digitalRead(BUTTON_PIN) == LOW);
  motor.move(button_pressed ? target_velocity : 0.0f);

  unsigned long now = millis();
  if (now - lastPrintTime >= printIntervalMs) {
    lastPrintTime = now;
    Serial.print("Target_RPM: ");
    Serial.println(target_rpm, 1);
  }

  command.run();
}