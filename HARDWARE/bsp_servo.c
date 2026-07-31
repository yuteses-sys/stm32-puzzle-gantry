#include "bsp_servo.h"
#include "tim.h"

#include <stdbool.h>

#define BSP_SERVO_TIMER_CHANNEL TIM_CHANNEL_1
#define BSP_SERVO_ANGLE_RANGE_DEG \
    (BSP_SERVO_MAX_ANGLE_DEG - BSP_SERVO_MIN_ANGLE_DEG)
#define BSP_SERVO_PULSE_RANGE_US \
    (BSP_SERVO_MAX_PULSE_US - BSP_SERVO_MIN_PULSE_US)

static bool bsp_servo_initialized;
static uint16_t bsp_servo_target_angle_deg = BSP_SERVO_CENTER_ANGLE_DEG;

static uint32_t BSP_Servo_AngleToPulse(uint16_t angle_deg)
{
    uint32_t normalized_angle =
        (uint32_t)angle_deg - BSP_SERVO_MIN_ANGLE_DEG;

    return BSP_SERVO_MIN_PULSE_US +
           ((normalized_angle * BSP_SERVO_PULSE_RANGE_US +
             (BSP_SERVO_ANGLE_RANGE_DEG / 2U)) /
            BSP_SERVO_ANGLE_RANGE_DEG);
}

BSP_ServoResult_t BSP_Servo_Init(void)
{
    uint32_t center_pulse =
        BSP_Servo_AngleToPulse(BSP_SERVO_CENTER_ANGLE_DEG);

    __HAL_TIM_SET_COMPARE(&htim12,
                          BSP_SERVO_TIMER_CHANNEL,
                          center_pulse);

    if (HAL_TIM_PWM_Start(&htim12, BSP_SERVO_TIMER_CHANNEL) != HAL_OK)
    {
        bsp_servo_initialized = false;
        return BSP_SERVO_ERROR_HAL;
    }

    bsp_servo_target_angle_deg = BSP_SERVO_CENTER_ANGLE_DEG;
    bsp_servo_initialized = true;

    return BSP_SERVO_OK;
}

BSP_ServoResult_t BSP_Servo_SetAngle(uint16_t angle_deg)
{
    if (!bsp_servo_initialized)
    {
        return BSP_SERVO_ERROR_NOT_INITIALIZED;
    }

#if BSP_SERVO_MIN_ANGLE_DEG > 0U
    if ((angle_deg < BSP_SERVO_MIN_ANGLE_DEG) ||
        (angle_deg > BSP_SERVO_MAX_ANGLE_DEG))
#else
    if (angle_deg > BSP_SERVO_MAX_ANGLE_DEG)
#endif
    {
        return BSP_SERVO_ERROR_INVALID_ANGLE;
    }

    __HAL_TIM_SET_COMPARE(&htim12,
                          BSP_SERVO_TIMER_CHANNEL,
                          BSP_Servo_AngleToPulse(angle_deg));
    bsp_servo_target_angle_deg = angle_deg;

    return BSP_SERVO_OK;
}

uint16_t BSP_Servo_GetTargetAngle(void)
{
    return bsp_servo_target_angle_deg;
}

bool BSP_Servo_IsInitialized(void)
{
    return bsp_servo_initialized;
}

BSP_ServoResult_t BSP_Servo_Stop(void)
{
    if (!bsp_servo_initialized)
    {
        return BSP_SERVO_ERROR_NOT_INITIALIZED;
    }

    if (HAL_TIM_PWM_Stop(&htim12, BSP_SERVO_TIMER_CHANNEL) != HAL_OK)
    {
        return BSP_SERVO_ERROR_HAL;
    }

    bsp_servo_initialized = false;
    return BSP_SERVO_OK;
}
