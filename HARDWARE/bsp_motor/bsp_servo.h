#ifndef BSP__SERVO__H
#define BSP__SERVO__H

#include "main.h"
#include "tim.h"

void bsp_servo_Init(void);
void bsp_servo_SetPWM(int16_t PWM);
void bsp_servo_SetAngle(int16_t angle);
void bsp_servo_SetAngel(int16_t angel);

#endif
