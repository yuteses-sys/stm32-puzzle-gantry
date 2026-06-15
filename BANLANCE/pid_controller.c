#include "pid_controller.h"

#define MOTOR_PWM_MAX      8399
#define MOTOR_PWM_MIN     (-MOTOR_PWM_MAX)
#define PID_ERR_SUM_MAX    12000
#define PID_ERR_SUM_MIN   (-PID_ERR_SUM_MAX)

PID_t Motor_Left_PID =
{
    .Kp          = 1.0f,
    .Ki          = 0.2f,
    .Kd          = 0.0f,

    .Error       = 0,
    .Last_Error  = 0,
    .Prev_Error  = 0,
    .Err_Sum     = 0,
    .Err_Sum_Max = PID_ERR_SUM_MAX,
    .Err_Sum_Min = PID_ERR_SUM_MIN,

    .Output      = 0.0f,
};

PID_t Motor_Right_PID =
{
    .Kp          = 1.0f,
    .Ki          = 0.2f,
    .Kd          = 0.0f,

    .Error       = 0,
    .Last_Error  = 0,
    .Prev_Error  = 0,
    .Err_Sum     = 0,
    .Err_Sum_Max = PID_ERR_SUM_MAX,
    .Err_Sum_Min = PID_ERR_SUM_MIN,

    .Output      = 0.0f,
};

static void limit_Output(float *output)
{
    *output = (*output > MOTOR_PWM_MAX) ? MOTOR_PWM_MAX : *output;
    *output = (*output < MOTOR_PWM_MIN) ? MOTOR_PWM_MIN : *output;
}

static void limit_Err_Sum(PID_t *pid)
{
    pid->Err_Sum = (pid->Err_Sum > pid->Err_Sum_Max) ? pid->Err_Sum_Max : pid->Err_Sum;
    pid->Err_Sum = (pid->Err_Sum < pid->Err_Sum_Min) ? pid->Err_Sum_Min : pid->Err_Sum;
}

void PID_Reset(PID_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->Error = 0;
    pid->Last_Error = 0;
    pid->Prev_Error = 0;
    pid->Err_Sum = 0;
    pid->Output = 0.0f;
}

int16_t PID_Position_Calculate(PID_t *pid, int16_t target, int16_t actual)
{
    float p_term;
    float i_term;
    float d_term;

    if (pid == 0)
    {
        return 0;
    }

    pid->Error = (int32_t)target - actual;
    pid->Err_Sum += pid->Error;
    limit_Err_Sum(pid);

    p_term = pid->Kp * pid->Error;
    i_term = pid->Ki * pid->Err_Sum;
    d_term = pid->Kd * (pid->Error - pid->Last_Error);

    pid->Output = p_term + i_term + d_term;
    pid->Last_Error = pid->Error;

    limit_Output(&pid->Output);

    return (int16_t)pid->Output;
}

int16_t PID_Increment_Calculate(PID_t *pid, int16_t target, int16_t actual)
{
    float p_term;
    float i_term;
    float d_term;
    float delta_output;

    if (pid == 0)
    {
        return 0;
    }

    pid->Error = (int32_t)target - actual;

    p_term = pid->Kp * (pid->Error - pid->Last_Error);
    i_term = pid->Ki * pid->Error;
    d_term = pid->Kd * (pid->Error
                      - 2 * pid->Last_Error
                      + pid->Prev_Error);

    delta_output = p_term + i_term + d_term;
    pid->Output += delta_output;

    limit_Output(&pid->Output);

    pid->Prev_Error = pid->Last_Error;
    pid->Last_Error = pid->Error;

    return (int16_t)pid->Output;
}
