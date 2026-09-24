#include <Wire.h>
#include <MS5837.h>
#include <PID_v1.h>
#include <L298N.h>

const unsigned long CTRL_DELAY = 200;

// pins
const uint8_t pinMotorEN = 5;
const uint8_t pinMotorIN1 = 4;
const uint8_t pinMotorIN2 = 3;

// motor
L298N motor(pinMotorEN, pinMotorIN1, pinMotorIN2);

// sensor
MS5837 sensor;

// ctrl
double ctrlSetpoint, ctrlInput, ctrlOutput;
const double Kp = 2, Ki = 5, Kd = 1;
PID ctrl(&ctrlInput, &ctrlOutput, &ctrlSetpoint, Kp, Ki, Kd, DIRECT);

void setup() {
  // motor
  motor.setSpeed(0);

  // sensor
  Serial.begin(9600);
  Wire.begin();
  while (!sensor.init()) {
    Serial.println("ERROR: depth sensor init failed");
    delay(5000);
  }
  sensor.setModel(MS5837::MS5837_02BA);
  sensor.setFluidDensity(997);

  // ctrl
  ctrlSetpoint = 0.1;  // in meters
  ctrl.SetMode(AUTOMATIC);
}

void loop() {
  // sensor
  sensor.read();
  float depth = sensor.depth() * 100 + 8;  // cm
  Serial.print("INFO: depth reading: ");
  Serial.println(depth);

  // ctrl
  ctrlInput = depth;
  ctrl.Compute();
  Serial.print("INFO: control force: ");
  Serial.println(ctrlOutput);

  // TODO: conversion function from pid control output to motor operations
  if (ctrlOutput > 0) {
    motor.forward();
  } else if (ctrlOutput < 0) {
    motor.backward();
  } else {
    motor.stop();
  }
  byte speed = speedMap(ctrlOutput);
  motor.setSpeed(speed);

  Serial.print("INFO: speed: ");
  Serial.println(speed);

  Serial.println();
  delay(CTRL_DELAY);
}

const double xMin = -10.0;
const double xMax = 10.0;
const byte yMin = 0;
const byte yMax = 255;

byte speedMap(double x) {
  if (isnan(x)) {
    return 0;
  }

  // saturate
  if (x < xMin) {
    return yMin;
  }
  if (x > xMax) {
    return yMax;
  }

  double y = (x - xMin) * (yMax - yMin) / (xMax - xMin) + yMin;
  return (byte)round(y);
}
