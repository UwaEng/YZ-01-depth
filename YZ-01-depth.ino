#include <Wire.h>
#include <MS5837.h>
#include <PID_v1.h>
#include <L298N.h>

const double CTRL_DEPTH_CM = 50;
const unsigned long CTRL_DELAY = 200;

// pins
const uint8_t pinMotorEN = 5;
const uint8_t pinMotorIN1 = 4;
const uint8_t pinMotorIN2 = 3;

// modules
L298N motor(pinMotorEN, pinMotorIN1, pinMotorIN2);
MS5837 sensor;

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
  motor.stop();
  motor.setSpeed(0);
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
    motor.stop();
    Serial.println("ERROR: bad depth reading");
    return;
  }

  ctrlInput = depth;
  ctrl.Compute();

  byte speed = speedMap(ctrlOutput);
  if (speed == 0) {
    motor.stop();
  } else if (ctrlOutput > 0) {
    motor.forward();
  } else {
    motor.backward();
  }
  motor.setSpeed(speed);

  Serial.print("depth(cm): ");
  Serial.print(depth);

  Serial.print("  out: ");
  Serial.print(ctrlOutput);

  Serial.print("  speed: ");
  Serial.println(speed);
}
