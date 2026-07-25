#include "app_vision.h"
#include "usart.h"
#include <stdlib.h>
#include <string.h>

#define VISION_LINE_MAX 64U

static uint8_t VisionRxByte;
static char VisionLine[VISION_LINE_MAX];
static volatile uint8_t VisionLineIndex;
static volatile VisionTarget VisionLatest;

static int16_t ParseInt16(char **cursor)
{
  long value = strtol(*cursor, cursor, 10);
  if (**cursor == ',')
  {
    (*cursor)++;
  }
  return (int16_t)value;
}

static uint16_t ParseUint16(char **cursor)
{
  long value = strtol(*cursor, cursor, 10);
  if (**cursor == ',')
  {
    (*cursor)++;
  }
  if (value < 0)
  {
    value = 0;
  }
  if (value > 65535)
  {
    value = 65535;
  }
  return (uint16_t)value;
}

static void ParseVisionLine(char *line)
{
  VisionTarget target;
  char *cursor;

  if (strncmp(line, "$ORANGE,", 8) != 0)
  {
    return;
  }

  cursor = line + 8;
  memset(&target, 0, sizeof(target));

  target.found = (uint8_t)ParseUint16(&cursor);
  target.dx = ParseInt16(&cursor);
  target.dy = ParseInt16(&cursor);
  target.dist_mm = ParseUint16(&cursor);
  target.conf = (uint8_t)ParseUint16(&cursor);
  target.w = ParseUint16(&cursor);
  target.h = ParseUint16(&cursor);
  target.last_update_ms = HAL_GetTick();

  __disable_irq();
  VisionLatest = target;
  __enable_irq();
}

void AppVision_Init(void)
{
  VisionLineIndex = 0;
  memset((void *)&VisionLatest, 0, sizeof(VisionLatest));
  HAL_UART_Receive_IT(&huart1, &VisionRxByte, 1);
}

uint8_t AppVision_GetTarget(VisionTarget *target)
{
  if (target == NULL)
  {
    return 0;
  }

  __disable_irq();
  *target = VisionLatest;
  __enable_irq();
  return target->found;
}

uint8_t AppVision_IsFresh(uint32_t timeout_ms)
{
  uint32_t last_update;

  __disable_irq();
  last_update = VisionLatest.last_update_ms;
  __enable_irq();

  return (last_update != 0U) && ((HAL_GetTick() - last_update) <= timeout_ms);
}

void AppVision_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }

  if ((VisionRxByte == '\n') || (VisionRxByte == '\r'))
  {
    if (VisionLineIndex > 0U)
    {
      VisionLine[VisionLineIndex] = '\0';
      ParseVisionLine(VisionLine);
      VisionLineIndex = 0;
    }
  }
  else if (VisionLineIndex < (VISION_LINE_MAX - 1U))
  {
    VisionLine[VisionLineIndex++] = (char)VisionRxByte;
  }
  else
  {
    VisionLineIndex = 0;
  }

  HAL_UART_Receive_IT(&huart1, &VisionRxByte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  AppVision_UART_RxCpltCallback(huart);
}
