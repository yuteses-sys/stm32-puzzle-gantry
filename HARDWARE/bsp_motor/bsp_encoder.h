#ifndef BSP__ENCODER__H
#define BSP__ENCODER__H

#include "main.h"
#include "tim.h"

void BSP_Encoder_Init(void);
void BSP_Encoder_Reset(void);
void BSP_Encoder_Update(void);

int32_t BSP_Encoder_GetLeftCount(void);
int32_t BSP_Encoder_GetRightCount(void);

int32_t BSP_Encoder_GetLeftDelta(void);
int32_t BSP_Encoder_GetRightDelta(void);

int32_t BSP_Encoder_GetLeftTotalCount(void);
int32_t BSP_Encoder_GetRightTotalCount(void);

#endif
