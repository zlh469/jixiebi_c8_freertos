#ifndef APP_SERVO_H
#define APP_SERVO_H

#include "main.h"

#define APP_SERVO_COUNT 6U
#define APP_SERVO_MIN_US 300U
#define APP_SERVO_MID_US 1500U
#define APP_SERVO_MAX_US 2490U

void AppServo_Init(void);
void AppServo_SetPulse(uint8_t index, uint16_t pulse_us);
void AppServo_SetPulseTime(uint8_t index, uint16_t pulse_us, uint16_t time_ms);
void AppServo_SetAllMid(uint16_t time_ms);
void AppServo_TIM2_IRQHandler(void);

#endif
