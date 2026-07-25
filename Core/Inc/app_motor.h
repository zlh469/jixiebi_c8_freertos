#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "main.h"

#define APP_MOTOR_PWM_MAX 999

void AppMotor_Init(void);
void AppMotor_SetSpeed(int16_t left, int16_t right);
void AppMotor_Stop(void);

#endif
