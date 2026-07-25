#include "app_motor.h"
#include "tim.h"

#define MOTOR_AIN1_PORT GPIOB
#define MOTOR_AIN1_PIN  GPIO_PIN_0
#define MOTOR_AIN2_PORT GPIOB
#define MOTOR_AIN2_PIN  GPIO_PIN_1

#define MOTOR_BIN1_PORT GPIOB
#define MOTOR_BIN1_PIN  GPIO_PIN_10
#define MOTOR_BIN2_PORT GPIOB
#define MOTOR_BIN2_PIN  GPIO_PIN_11

#define MOTOR_STBY_PORT GPIOB
#define MOTOR_STBY_PIN  GPIO_PIN_12

#define MOTOR_LEFT_INVERT  0
#define MOTOR_RIGHT_INVERT 0

static uint16_t MotorAbsLimit(int16_t speed)
{
  int32_t value = speed;

  if (value < 0)
  {
    value = -value;
  }
  if (value > APP_MOTOR_PWM_MAX)
  {
    value = APP_MOTOR_PWM_MAX;
  }

  return (uint16_t)value;
}

static void MotorSetDir(GPIO_TypeDef *in1_port, uint16_t in1_pin,
                        GPIO_TypeDef *in2_port, uint16_t in2_pin,
                        int16_t speed, uint8_t invert)
{
  GPIO_PinState in1 = GPIO_PIN_RESET;
  GPIO_PinState in2 = GPIO_PIN_RESET;

  if (speed > 0)
  {
    in1 = invert ? GPIO_PIN_RESET : GPIO_PIN_SET;
    in2 = invert ? GPIO_PIN_SET : GPIO_PIN_RESET;
  }
  else if (speed < 0)
  {
    in1 = invert ? GPIO_PIN_SET : GPIO_PIN_RESET;
    in2 = invert ? GPIO_PIN_RESET : GPIO_PIN_SET;
  }

  HAL_GPIO_WritePin(in1_port, in1_pin, in1);
  HAL_GPIO_WritePin(in2_port, in2_pin, in2);
}

void AppMotor_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = MOTOR_AIN1_PIN | MOTOR_AIN2_PIN |
                        MOTOR_BIN1_PIN | MOTOR_BIN2_PIN |
                        MOTOR_STBY_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  AppMotor_Stop();
  HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN, GPIO_PIN_SET);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

void AppMotor_SetSpeed(int16_t left, int16_t right)
{
  /* Hardware wiring is reversed relative to the semantic left/right naming:
   * TIM3_CH1 / motor A drive the robot's right wheel, and TIM3_CH2 / motor B
   * drive the robot's left wheel. Keep the rest of the code in logical
   * left/right coordinates and swap only here.
   */
  MotorSetDir(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, MOTOR_AIN2_PORT, MOTOR_AIN2_PIN,
              right, MOTOR_RIGHT_INVERT);
  MotorSetDir(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, MOTOR_BIN2_PORT, MOTOR_BIN2_PIN,
              left, MOTOR_LEFT_INVERT);

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MotorAbsLimit(right));
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, MotorAbsLimit(left));
}

void AppMotor_Stop(void)
{
  HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
}
