#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>
#include "main.h"

typedef struct
{
    float Kp;
    float Ki;
    float Kd;

    int32_t Error;
    int32_t Last_Error;
    int32_t Prev_Error;

    int32_t Err_Sum;
    int32_t Err_Sum_Max;
    int32_t Err_Sum_Min;

    float Output;
} PID_t;

extern PID_t Motor_Left_PID;
extern PID_t Motor_Right_PID;

void PID_Reset(PID_t *pid);
int16_t PID_Position_Calculate(PID_t *pid, int16_t target, int16_t actual);
int16_t PID_Increment_Calculate(PID_t *pid, int16_t target, int16_t actual);

#endif
