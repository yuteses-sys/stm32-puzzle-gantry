#include "bsp_servo.h"

#define CENTER_POSITION  1490
#define HTIM             &htim12
#define HTIM_CHANNEL     TIM_CHANNEL_2
#define PWM_OUT_MAX      2000
#define PWM_OUT_MIN      1000
#define SERVO_ANGLE_MAX  30
#define SERVO_DIR        1

static int16_t bsp_servo_limit_pwm(int16_t PWM_OUT);
static int16_t bsp_servo_limit_angle(int16_t angle);

void bsp_servo_Init(void)
{
    bsp_servo_SetPWM(CENTER_POSITION);

    if (HAL_TIM_PWM_Start(HTIM, HTIM_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }
}

void bsp_servo_SetPWM(int16_t PWM)
{
    PWM = bsp_servo_limit_pwm(PWM);
    __HAL_TIM_SET_COMPARE(HTIM, HTIM_CHANNEL, PWM);
}

static int16_t bsp_servo_limit_pwm(int16_t PWM_OUT)
{
    PWM_OUT = (PWM_OUT > PWM_OUT_MAX) ? PWM_OUT_MAX : PWM_OUT;
    PWM_OUT = (PWM_OUT < PWM_OUT_MIN) ? PWM_OUT_MIN : PWM_OUT;

    return PWM_OUT;
}

static int16_t bsp_servo_limit_angle(int16_t angle)
{
    angle = (angle > SERVO_ANGLE_MAX) ? SERVO_ANGLE_MAX : angle;
    angle = (angle < -SERVO_ANGLE_MAX) ? -SERVO_ANGLE_MAX : angle;

    return angle;
}

void bsp_servo_SetAngle(int16_t angle)
{
    int16_t Pwm_In = 0;
    int16_t range = 0;

    angle = bsp_servo_limit_angle(angle);
    angle = angle * SERVO_DIR;

    if (angle >= 0)
    {
        range = PWM_OUT_MAX - CENTER_POSITION;
    }
    else
    {
        range = CENTER_POSITION - PWM_OUT_MIN;
    }

    Pwm_In = CENTER_POSITION + angle * range / SERVO_ANGLE_MAX;
    bsp_servo_SetPWM(Pwm_In);
}

void bsp_servo_SetAngel(int16_t angel)
{
    bsp_servo_SetAngle(angel);
}
