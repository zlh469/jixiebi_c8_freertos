#ifndef APP_VISION_H
#define APP_VISION_H

#include "main.h"

typedef struct
{
  uint8_t found;
  int16_t dx;
  int16_t dy;
  uint16_t dist_mm;
  uint8_t conf;
  uint16_t w;
  uint16_t h;
  uint32_t last_update_ms;
} VisionTarget;

void AppVision_Init(void);
uint8_t AppVision_GetTarget(VisionTarget *target);
uint8_t AppVision_IsFresh(uint32_t timeout_ms);
void AppVision_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#endif
