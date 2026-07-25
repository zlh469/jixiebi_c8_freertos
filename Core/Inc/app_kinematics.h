#ifndef APP_KINEMATICS_H
#define APP_KINEMATICS_H

#include "main.h"
#include "app_servo.h"

typedef struct
{
  int16_t x_mm;
  int16_t y_mm;
  int16_t z_mm;
  int16_t grip_angle_deg;
} AppKinematicsTarget;

typedef struct
{
  uint16_t pulse[APP_SERVO_COUNT];
} AppKinematicsPose;

uint8_t AppKinematics_Solve(const AppKinematicsTarget *target, AppKinematicsPose *pose);
uint8_t AppKinematics_SolveBest(const AppKinematicsTarget *target, AppKinematicsPose *pose);
uint16_t AppKinematics_ClampPulse(uint16_t pulse_us);

#endif
