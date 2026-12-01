#include <Wire.h>
#include <MS5837.h>
#include <PID_v1.h>

const double CTRL_DEPTH_CM = 50;
const unsigned long CTRL_DELAY = 200;

// pins
const uint8_t pinMotorEN = 5;
const uint8_t pinMotorIN1 = 4;
const uint8_t pinMotorIN2 = 3;

// sensor
MS5837 sensor;

// motor helpers
void motor_stop();
void motor_forward();
void motor_backward();
void motor_setspeed(int);

// ctrl
double ctrlSetpoint, ctrlInput, ctrlOutput;
const double Kp = 2, Ki = 0, Kd = 1;
PID ctrl(&ctrlInput, &ctrlOutput, &ctrlSetpoint, Kp, Ki, Kd, DIRECT);

// mapping
const double DEADBAND = 5.0;  // |output| below this -> stop
const byte MIN_SPEED = 80;    // minimum PWM that actually spins the motor

float depthOffsetCm = 0;
unsigned long lastRun = 0;

// pid output to pwm
// DEADBAND..255 -> MIN_SPEED..255
byte speedMap(double u) {
  if (isnan(u)) return 0;
  double mag = fabs(u);
  if (mag < DEADBAND) return 0;
  if (mag > 255) mag = 255;
  double y = MIN_SPEED + (mag - DEADBAND) * (255.0 - MIN_SPEED) / (255.0 - DEADBAND);
  return (byte)round(y);
}

void setup() {
  // init
  pinMode(pinMotorEN, OUTPUT);
  pinMode(pinMotorIN1, OUTPUT);
  pinMode(pinMotorIN2, OUTPUT);
  motor_stop();
  motor_setspeed(0);

  Serial.begin(9600);
  Wire.begin();
  while (!sensor.init()) {
    Serial.println("ERROR: depth sensor init failed");
    delay(5000);
  }
  sensor.setModel(MS5837::MS5837_02BA);
  sensor.setFluidDensity(997);

  // calibrate / zero the sensor (keep in air during startup)
  double sum = 0;
  for (int i = 0; i < 10; i++) {
    sensor.read();
    sum += sensor.depth() * 100.0;
    delay(50);
  }
  depthOffsetCm = sum / 10.0;

  ctrlSetpoint = CTRL_DEPTH_CM;
  ctrl.SetOutputLimits(-255, 255);
  ctrl.SetSampleTime(CTRL_DELAY);
  ctrl.SetMode(AUTOMATIC);
}

void loop() {
  // accurate delay
  if (millis() - lastRun < CTRL_DELAY) return;
  lastRun = millis();

  sensor.read();
  float depth = sensor.depth() * 100.0 - depthOffsetCm;

  if (isnan(depth)) {
    motor_stop();
    Serial.println("ERROR: bad depth reading");
    return;
  }

  ctrlInput = depth;
  ctrl.Compute();

  byte speed = speedMap(ctrlOutput);
  if (speed == 0) {
    motor_stop();
  } else if (ctrlOutput > 0) {
    motor_forward();
  } else {
    motor_backward();
  }
  motor_setspeed(speed);

  Serial.print("depth(cm): ");
  Serial.print(depth);

  Serial.print("  out: ");
  Serial.print(ctrlOutput);

  Serial.print("  speed: ");
  Serial.println(speed);
}

void motor_stop() {
  digitalWrite(pinMotorIN1, LOW);
  digitalWrite(pinMotorIN2, LOW);
}
void motor_forward() {
  digitalWrite(pinMotorIN1, HIGH);
  digitalWrite(pinMotorIN2, LOW);
}
void motor_backward() {
  digitalWrite(pinMotorIN1, LOW);
  digitalWrite(pinMotorIN2, HIGH);
}
void motor_setspeed(int val) {
  analogWrite(pinMotorEN, val);
}