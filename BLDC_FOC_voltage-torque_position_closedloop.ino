// GM3506 position control: Arduino Uno + SimpleFOCMini + AS5048A 
// Hold button to run.
// Encoder-based commutation means it never skips.
// Rotate the shaft manually and it pushes back like a spring.

#include <SimpleFOC.h>

// Setup
const int   BUTTON_PIN = 7;
const float TARGET_DEG = 90.0f; // spring rest position (deg)
const bool LOG = true; // Serial Plotter output (115200)

// Tuning
const float KP = 3.5f; // spring stiffness (V/rad)
const float KI = 0.0f; // integral (V/rad/s), 0 = pure spring
const float KD = 0.01f; // damping (V per rad/s)
const float I_LIMIT = 1.0f; // max volts from I term
const float MAX_VOLTS = 4.0f; // max output (max spring force)
const float DEADBAND = 0.005f; // rad, no spring force this close to target


// ---------------- Encoder ----------------
// Method (Suggested by Claude, tested): Timer1 input capture on D8 - hardware saves the timer count (62.5 ns ticks) at each edge.
// Better than interrupt pins + micros(): 64x finer timing (vs 4 us) = full 12-bit angle (~0.09 deg),
// and the timestamp is exact even if the ISR runs late, so no delay-induced glitches.
volatile uint16_t encHigh = 0, encPeriod = 0, encRise = 0;
volatile bool encNew = false;

ISR(TIMER1_CAPT_vect) {
  uint16_t t = ICR1;
  if (TCCR1B & (1 << ICES1)) {          // rising edge
    TCCR1B &= ~(1 << ICES1);            // next: falling
    TIFR1 = (1 << ICF1);
    encPeriod = t - encRise;
    encRise = t;
  } else {                              // falling edge
    TCCR1B |= (1 << ICES1);             // next: rising
    TIFR1 = (1 << ICF1);
    encHigh = t - encRise;
    encNew = true;
  }
}

class AS5048A_Capture : public Sensor {
public:
  void init() override {
    pinMode(8, INPUT);
    noInterrupts();
    TCCR1A = 0;
    TCCR1B = (1 << ICNC1) | (1 << ICES1) | (1 << CS10);  // noise filter, rising, 16 MHz
    TIMSK1 = (1 << ICIE1);
    TIFR1  = (1 << ICF1);
    interrupts();
    delay(20);                          // wait for a few frames
    Sensor::init();
  }

  // Only update on a new frame, so speed is calculated over whole frames
  void update() override {
    if (!encNew) return;
    encNew = false;
    Sensor::update();
  }

  float getSensorAngle() override {
    noInterrupts();
    uint16_t h = encHigh, p = encPeriod;
    interrupts();

    // Reject bad frames (missed edge near 0/360): keep last angle
    if (h >= p) return angle;
    if (nominal == 0) {
      if (p < 10000 || p > 25000) return angle;
      nominal = p;
    } else if (fabs(p - nominal) > 0.1f * nominal) {
      return angle;
    }
    nominal += 0.01f * (p - nominal);   // track clock drift

    float counts = constrain((float)h * 4119.0f / p - 16.0f, 0.0f, 4095.0f);
    angle = counts * (_2PI / 4096.0f);
    return angle;
  }

private:
  float angle = 0;      // last good angle (rad)
  float nominal = 0;    // normal PWM period (ticks)
};
// -----------------------------------------


AS5048A_Capture sensor;
BLDCMotor motor(11); // 11 pole pairs
BLDCDriver3PWM driver(3, 5, 6, 4); // IN1, IN2, IN3, EN

float turnOffset = 0; // whole turns, so target is on the current turn
float integral   = 0;
bool  wasPressed = false;
unsigned long lastMicros = 0, lastLog = 0;


void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);

  sensor.init(); // before driver.init()
  sensor.min_elapsed_time = 0.003f; // speed measured over >= 3 ms
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12.0f;
  driver.init();
  motor.linkDriver(&driver);

  // Torque mode, we can only set the voltage on FOCmini, which is roughly torque
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit     = MAX_VOLTS;
  motor.LPF_velocity.Tf   = 0.01f; // speed smoothing for D term

  // Measured alignment from initialization
  motor.sensor_direction    = Direction::CCW;
  motor.zero_electric_angle = 4.725f;

  motor.init();
  motor.initFOC();
  motor.disable();
  lastMicros = _micros();
}


void loop() {
  motor.loopFOC();

  unsigned long now = _micros();
  float dt = constrain((now - lastMicros) * 1e-6f, 0.0005f, 0.05f);
  lastMicros = now;

  float target = TARGET_DEG * DEG_TO_RAD;

  // Button on/off
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  if (pressed && !wasPressed) {
    turnOffset = _2PI * round((motor.shaft_angle - target) / _2PI);
    integral = 0;
    motor.enable();
  } else if (!pressed && wasPressed) {
    motor.disable();
  }
  wasPressed = pressed;

  if (!pressed) {
    motor.move(0);
    logData(now, 0, 0, 0, 0);
    return;
  }

  // Error with deadband, force starts at 0 at the edge
  float error = (target + turnOffset) - motor.shaft_angle;
  float e = 0;
  if (error >  DEADBAND) e = error - DEADBAND;
  if (error < -DEADBAND) e = error + DEADBAND;

  // PID
  float P = KP * e; // spring
  integral += e * dt;
  float I = constrain(KI * integral, -I_LIMIT, I_LIMIT);
  if (KI != 0) integral = I / KI; // anti-windup
  float D = -KD * motor.shaft_velocity; // damper (d(error)/dt = -speed)

  float volts = constrain(P + I + D, -MAX_VOLTS, MAX_VOLTS);
  motor.move(volts);
  logData(now, error, P, D, volts);
}


// Serial Plotter output every 10 ms (zeros while the button is released)
void logData(unsigned long now, float error, float P, float D, float volts) {
  if (!LOG || now - lastLog < 10000) return;
  lastLog = now;
  Serial.print(F("error_deg:")); Serial.print(error * RAD_TO_DEG, 2);
  Serial.print(F(",P:"));        Serial.print(P, 2);
  Serial.print(F(",D:"));        Serial.print(D, 2);
  Serial.print(F(",volts:"));    Serial.println(volts, 2);
}
