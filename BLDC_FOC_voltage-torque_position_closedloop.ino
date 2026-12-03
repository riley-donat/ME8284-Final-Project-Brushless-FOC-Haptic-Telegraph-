// GM3506 position control: Arduino Uno + SimpleFOCMini + AS5048A 
// Pot sets target angle, hold button to run.
// Encoder-based commutation means it never skips.
// Rotate the shaft manually and it pushes back like a spring.

#include <SimpleFOC.h>

const int BUTTON_PIN  = 7;
const int POT_PIN     = A1;
const int ENC_PWM_PIN = 3; // needs an interrupt pin (2 or 3 on Uno)

// Tuning
const float KP = 6.0f; // V/rad spring stiffness
const float KD = 0.0f; // V/(rad/s) damping
const float MAX_VOLTS = 4.0f; // voltage limit
const float MAX_SPEED = 8.0f; // rad/s setpoint speed limit
const float ACCEL = 20.0f; // rad/s^2 setpoint accel limit
const float HOLD_RAD = 0.02f; // ~3 deg deadband around setpoint

// Encoder setup
MagneticSensorPWM sensor(ENC_PWM_PIN, 3, 919); // (PWM pin, min pulse width, maxpulse width)
void doPWM() { sensor.handlePWM(); } // interrupt times each pulse

BLDCMotor motor(11); // (number of pole pairs)
BLDCDriver3PWM driver(11, 10, 9, 8); // (phase A, B, C, enable pin)

float potFiltered = 0.0f;  // smoothed pot reading (0-1023)
float turnOffset = 0.0f;  // whole turns added so target is on the shaft's current turn
float setpoint = 0.0f;  // where the motor is told to be right now (rad)
float setpointSpeed = 0.0f;  // how fast the setpoint is moving (rad/s)
bool  wasPressed = false; // button state last loop, to detect press/release

// Smooths the angle used by the spring. The encoder moves in ~1.4 deg steps and
// flickers between neighbours; without this each flicker is a sudden ~0.2 V kick.
const float ANGLE_FILTER = 0.02f;   // seconds. Higher = smoother, but slower to react
LowPassFilter angleFilter(ANGLE_FILTER);

unsigned long lastMicros = 0;
unsigned long lastPot = 0;
unsigned long lastPrint = 0;

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);

  sensor.init();
  sensor.min_elapsed_time = 0.01f; // measure speed 10 ms, longer reading = smaller jumps but also older
  sensor.enableInterrupt(doPWM);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // Torque mode: voltage, best method available on the FOCmini 
  // SimpleFOC aims the field 90 deg from the rotor so that voltage becomes torque.
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = MAX_VOLTS;
  motor.voltage_sensor_align = 3.0f;   // voltage used during startup alignment
  motor.LPF_velocity.Tf = 0.08f;  // smooths speed used by the damper

  motor.init();
  motor.initFOC(); // finds sensor direction + rotor alignment (startup twitch)
  motor.disable(); // stay off until button is pressed

  potFiltered = analogRead(POT_PIN);
  lastMicros = micros();
}

void loop() {
  motor.loopFOC(); // reads encoder, updates phase voltages; call as often as possible

  // Time since last loop, clamped to ignore glitches
  unsigned long now = micros();
  float dt = constrain((now - lastMicros) * 1e-6f, 0.0005f, 0.05f);
  lastMicros = now;

  // Read and smooth the pot every 10 ms (analogRead is slow, keep loopFOC fast)
  if (millis() - lastPot >= 10) {
    lastPot = millis();
    potFiltered += 0.15f * (analogRead(POT_PIN) - potFiltered);
  }
  float potAngle = potFiltered * (_2PI / 1023.0f);   // 0-1023 -> 0-2PI rad

  // Smoothed angle for the spring (updated every loop so it's ready on press)
  float angleSmooth = angleFilter(motor.shaft_angle);

  // Enable on button press, disable on release
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  if (pressed && !wasPressed) {
    // Anchor target to current shaft turn so manual turns while off don't unwind
    turnOffset = _2PI * round((motor.shaft_angle - potAngle) / _2PI);
    setpoint = motor.shaft_angle; // start from where the shaft is, no jump
    setpointSpeed = 0.0f;
    motor.enable();
  } else if (!pressed && wasPressed) {
    motor.disable();
  }
  wasPressed = pressed;

  if (!pressed) {
    motor.move(0.0f);
    return;
  }

  float target = potAngle + turnOffset;

  // Glide the setpoint toward the target, speed shrinks as it gets close.
  // Capped at MAX_SPEED, and can only change by ACCEL per second.
  // The motor follows the setpoint, so moves stay smooth.
  float wantedSpeed = constrain((target - setpoint) * 5.0f, -MAX_SPEED, MAX_SPEED);
  float maxStep = ACCEL * dt;
  setpointSpeed += constrain(wantedSpeed - setpointSpeed, -maxStep, maxStep);
  setpoint += setpointSpeed * dt;

  // Spring-damper with a deadband around the setpoint.
  // Spring: push grows with distance from the setpoint.
  // Damper: resists the difference between desired and actual speed (stops overshoot).
  // The spring force starts at 0 at the deadband edge (no jump)
  float error   = setpoint - angleSmooth;
  float voltage = 0.0f;   // 0 V inside deadband while settled = quiet hold
  if (fabs(error) > HOLD_RAD || fabs(setpointSpeed) > 0.05f) {
    float springErr = 0.0f;
    if (fabs(error) > HOLD_RAD) springErr = error - copysign(HOLD_RAD, error);
    voltage = KP * springErr + KD * (setpointSpeed - motor.shaft_velocity);
    voltage = constrain(voltage, -MAX_VOLTS, MAX_VOLTS);
  }

  motor.move(voltage); // + pushes forward, - pushes backward

  // Target and actual angle in degrees, applied voltage
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.print(F("T ")); Serial.print((int)(target * RAD_TO_DEG));
    Serial.print(F("  A ")); Serial.print((int)(motor.shaft_angle * RAD_TO_DEG));
    Serial.print(F("  V ")); Serial.println(voltage, 2);
  }
}