#include "bsp_stepper_motor.h"

static uint16_t BSP_StepperMotor_GetPin(BSP_StepperMotor_t motor)
{
    switch (motor)
    {
        case BSP_STEPPER_MOTOR_1:
            return STEP_MOTOR1_Pin;
        case BSP_STEPPER_MOTOR_2:
            return STEP_MOTOR2_Pin;
        case BSP_STEPPER_MOTOR_3:
            return STEP_MOTOR3_Pin;
        case BSP_STEPPER_MOTOR_4:
            return STEP_MOTOR4_Pin;
        default:
            return 0U;
    }
}

static uint16_t BSP_StepperMotor_GetDirectionPin(BSP_StepperMotor_t motor)
{
    switch (motor)
    {
        case BSP_STEPPER_MOTOR_1:
            return MOTOR_DIR1_Pin;
        case BSP_STEPPER_MOTOR_2:
            return MOTOR_DIR2_Pin;
        case BSP_STEPPER_MOTOR_3:
            return MOTOR_DIR3_Pin;
        case BSP_STEPPER_MOTOR_4:
            return MOTOR_DIR4_Pin;
        default:
            return 0U;
    }
}

static GPIO_TypeDef *BSP_StepperMotor_GetDirectionPort(BSP_StepperMotor_t motor)
{
    switch (motor)
    {
        case BSP_STEPPER_MOTOR_1:
            return MOTOR_DIR1_GPIO_Port;
        case BSP_STEPPER_MOTOR_2:
            return MOTOR_DIR2_GPIO_Port;
        case BSP_STEPPER_MOTOR_3:
            return MOTOR_DIR3_GPIO_Port;
        case BSP_STEPPER_MOTOR_4:
            return MOTOR_DIR4_GPIO_Port;
        default:
            return NULL;
    }
}

void BSP_StepperMotor_Write(BSP_StepperMotor_t motor, GPIO_PinState state)
{
    const uint16_t pin = BSP_StepperMotor_GetPin(motor);

    if (pin != 0U)
    {
        HAL_GPIO_WritePin(GPIOC, pin, state);
    }
}

void BSP_StepperMotor_SetDirection(BSP_StepperMotor_t motor,
                                   GPIO_PinState direction)
{
    const uint16_t pin = BSP_StepperMotor_GetDirectionPin(motor);
    GPIO_TypeDef *const port = BSP_StepperMotor_GetDirectionPort(motor);

    if ((port != NULL) && (pin != 0U))
    {
        HAL_GPIO_WritePin(port, pin, direction);
    }
}

void BSP_StepperMotor_SetDefaultDirections(void)
{
    BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_1, GPIO_PIN_SET);
    BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_2, GPIO_PIN_SET);
    BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_3, GPIO_PIN_RESET);
    BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_4, GPIO_PIN_RESET);
}

void BSP_StepperMotor_StopAll(void)
{
    HAL_GPIO_WritePin(GPIOC,
                      STEP_MOTOR1_Pin | STEP_MOTOR2_Pin |
                      STEP_MOTOR3_Pin | STEP_MOTOR4_Pin,
                      GPIO_PIN_RESET);
}
