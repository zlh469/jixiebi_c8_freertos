#include "app_servo.h"

#define SERVO_FRAME_SLOT_US 2500U
#define SERVO_Q 256L

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} ServoPin;

static const ServoPin ServoPins[APP_SERVO_COUNT] =
{
  {GPIOB, GPIO_PIN_3},
  {GPIOB, GPIO_PIN_8},
  {GPIOB, GPIO_PIN_9},
  {GPIOB, GPIO_PIN_6},
  {GPIOB, GPIO_PIN_7},
  {GPIOB, GPIO_PIN_4}
};

static const uint8_t ServoReverse[APP_SERVO_COUNT] =
{
  0, 1, 1, 0, 0, 0
};

static volatile int32_t ServoCurrentQ[8];
static volatile int32_t ServoTargetQ[8];
static volatile int32_t ServoStepQ[8];

static uint16_t ServoClamp(uint16_t pulse_us)
{
  if (pulse_us < APP_SERVO_MIN_US)
  {
    return APP_SERVO_MIN_US;
  }
  if (pulse_us > APP_SERVO_MAX_US)
  {
    return APP_SERVO_MAX_US;
  }
  return pulse_us;
}

static void ServoWritePin(uint8_t index, GPIO_PinState state)
{
  if (index < APP_SERVO_COUNT)
  {
    HAL_GPIO_WritePin(ServoPins[index].port, ServoPins[index].pin, state);
  }
}

static uint16_t ServoOutputPulse(uint8_t index)
{
  uint16_t pulse_us = (uint16_t)(ServoCurrentQ[index] / SERVO_Q);

  if ((index < APP_SERVO_COUNT) && ServoReverse[index])
  {
    pulse_us = 3000U - pulse_us;
  }

  return ServoClamp(pulse_us);
}

static void ServoUpdateCurrent(uint8_t index)
{
  int32_t current;
  int32_t target;
  int32_t step;

  if (index >= APP_SERVO_COUNT)
  {
    return;
  }

  current = ServoCurrentQ[index];
  target = ServoTargetQ[index];
  step = ServoStepQ[index];

  if (step == 0)
  {
    return;
  }

  if (((step > 0) && (current + step >= target)) ||
      ((step < 0) && (current + step <= target)))
  {
    ServoCurrentQ[index] = target;
    ServoStepQ[index] = 0;
  }
  else
  {
    ServoCurrentQ[index] = current + step;
  }
}

void AppServo_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint8_t i;

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_InitStruct.Pin, GPIO_PIN_RESET);

  for (i = 0; i < 8U; i++)
  {
    ServoCurrentQ[i] = (int32_t)APP_SERVO_MID_US * SERVO_Q;
    ServoTargetQ[i] = (int32_t)APP_SERVO_MID_US * SERVO_Q;
    ServoStepQ[i] = 0;
  }

  TIM2->PSC = 72U - 1U;
  TIM2->ARR = SERVO_FRAME_SLOT_US;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1 = TIM_CR1_CEN;

  HAL_NVIC_SetPriority(TIM2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

void AppServo_SetPulse(uint8_t index, uint16_t pulse_us)
{
  if (index >= APP_SERVO_COUNT)
  {
    return;
  }

  pulse_us = ServoClamp(pulse_us);
  ServoCurrentQ[index] = (int32_t)pulse_us * SERVO_Q;
  ServoTargetQ[index] = (int32_t)pulse_us * SERVO_Q;
  ServoStepQ[index] = 0;
}

void AppServo_SetPulseTime(uint8_t index, uint16_t pulse_us, uint16_t time_ms)
{
  uint16_t steps;
  int32_t target_q;

  if (index >= APP_SERVO_COUNT)
  {
    return;
  }

  pulse_us = ServoClamp(pulse_us);
  target_q = (int32_t)pulse_us * SERVO_Q;

  if (time_ms < 20U)
  {
    AppServo_SetPulse(index, pulse_us);
    return;
  }

  steps = time_ms / 20U;
  if (steps == 0U)
  {
    steps = 1U;
  }

  ServoTargetQ[index] = target_q;
  ServoStepQ[index] = (target_q - ServoCurrentQ[index]) / (int32_t)steps;
  if ((ServoStepQ[index] == 0) && (target_q != ServoCurrentQ[index]))
  {
    ServoStepQ[index] = (target_q > ServoCurrentQ[index]) ? 1 : -1;
  }
}

void AppServo_SetAllMid(uint16_t time_ms)
{
  uint8_t i;

  for (i = 0; i < APP_SERVO_COUNT; i++)
  {
    AppServo_SetPulseTime(i, APP_SERVO_MID_US, time_ms);
  }
}

void AppServo_TIM2_IRQHandler(void)
{
  static uint8_t phase = 0;
  static uint8_t index = 0;
  uint16_t pulse_us;

  if ((TIM2->SR & TIM_SR_UIF) == 0U)
  {
    return;
  }

  TIM2->SR = (uint16_t)~TIM_SR_UIF;

  if (index >= 8U)
  {
    index = 0;
  }

  pulse_us = ServoOutputPulse(index);

  if (phase == 0U)
  {
    TIM2->ARR = pulse_us;
    ServoWritePin(index, GPIO_PIN_SET);
    ServoUpdateCurrent(index);
    phase = 1;
  }
  else
  {
    TIM2->ARR = SERVO_FRAME_SLOT_US - pulse_us;
    ServoWritePin(index, GPIO_PIN_RESET);
    index++;
    phase = 0;
  }
}
