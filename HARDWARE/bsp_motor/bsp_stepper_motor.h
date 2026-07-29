#ifndef BSP_STEPPER_MOTOR_H
#define BSP_STEPPER_MOTOR_H

#include "main.h"

typedef enum
{
    BSP_STEPPER_MOTOR_1 = 1U,
    BSP_STEPPER_MOTOR_2,
    BSP_STEPPER_MOTOR_3,
    BSP_STEPPER_MOTOR_4
} BSP_StepperMotor_t;

void BSP_StepperMotor_Init(void);
void BSP_StepperMotor_Write(BSP_StepperMotor_t motor, GPIO_PinState state);
void BSP_StepperMotor_WritePair(BSP_StepperMotor_t motor_a,
                                BSP_StepperMotor_t motor_b,
                                GPIO_PinState state);
void BSP_StepperMotor_Pulse(BSP_StepperMotor_t motor,
                            uint32_t half_period_us);
void BSP_StepperMotor_PulsePair(BSP_StepperMotor_t motor_a,
                                BSP_StepperMotor_t motor_b,
                                uint32_t half_period_us);
void BSP_StepperMotor_SetDirection(BSP_StepperMotor_t motor,
                                   GPIO_PinState direction);
void BSP_StepperMotor_SetDefaultDirections(void);
void BSP_StepperMotor_StopAll(void);

#endif /* BSP_STEPPER_MOTOR_H */
