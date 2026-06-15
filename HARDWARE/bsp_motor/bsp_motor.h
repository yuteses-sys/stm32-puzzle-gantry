#ifndef BSP__MOTOR__H
#define BSP__MOTOR__H

#include "main.h"
#include "tim.h"

void BSP_Motor_Init(void);
void BSP_Motor_SetLeftSpeed(int16_t speed);
void BSP_Motor_SetRightSpeed(int16_t speed);
void BSP_Motor_Stop(void);

#endif 
