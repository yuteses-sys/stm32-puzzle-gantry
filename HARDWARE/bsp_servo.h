#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_SERVO_MIN_ANGLE_DEG 1U
#define BSP_SERVO_MAX_ANGLE_DEG 180U
#define BSP_SERVO_CENTER_ANGLE_DEG 90U
#define BSP_SERVO_MIN_PULSE_US 500U
#define BSP_SERVO_MAX_PULSE_US 2500U

#if BSP_SERVO_MIN_ANGLE_DEG >= BSP_SERVO_MAX_ANGLE_DEG
#error "Servo minimum angle must be below maximum angle"
#endif

#if (BSP_SERVO_CENTER_ANGLE_DEG < BSP_SERVO_MIN_ANGLE_DEG) || \
    (BSP_SERVO_CENTER_ANGLE_DEG > BSP_SERVO_MAX_ANGLE_DEG)
#error "Servo center angle must be inside the configured range"
#endif

typedef enum
{
    BSP_SERVO_OK = 0U,
    BSP_SERVO_ERROR_NOT_INITIALIZED,
    BSP_SERVO_ERROR_INVALID_ANGLE,
    BSP_SERVO_ERROR_HAL
} BSP_ServoResult_t;

BSP_ServoResult_t BSP_Servo_Init(void);
BSP_ServoResult_t BSP_Servo_SetAngle(uint16_t angle_deg);
uint16_t BSP_Servo_GetTargetAngle(void);
bool BSP_Servo_IsInitialized(void);
BSP_ServoResult_t BSP_Servo_Stop(void);

#endif /* BSP_SERVO_H */
