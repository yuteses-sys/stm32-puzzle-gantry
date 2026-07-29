#include "bsp_stepper_motor.h"
#include "../../SOFTWARE/bsp_delay.h"

#define BSP_STEPPER_DIR_SETUP_TIME_US 5U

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

static GPIO_TypeDef *BSP_StepperMotor_GetPort(BSP_StepperMotor_t motor)
{
    switch (motor)
    {
        case BSP_STEPPER_MOTOR_1:
            return STEP_MOTOR1_GPIO_Port;
        case BSP_STEPPER_MOTOR_2:
            return STEP_MOTOR2_GPIO_Port;
        case BSP_STEPPER_MOTOR_3:
            return STEP_MOTOR3_GPIO_Port;
        case BSP_STEPPER_MOTOR_4:
            return STEP_MOTOR4_GPIO_Port;
        default:
            return NULL;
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

void BSP_StepperMotor_Init(void)
{
    BSP_Delay_Init();
    BSP_StepperMotor_StopAll();
}

void BSP_StepperMotor_Write(BSP_StepperMotor_t motor, GPIO_PinState state)
{
    const uint16_t pin = BSP_StepperMotor_GetPin(motor);
    GPIO_TypeDef *const port = BSP_StepperMotor_GetPort(motor);

    if ((port != NULL) && (pin != 0U))
    {
        HAL_GPIO_WritePin(port, pin, state);
    }
}

void BSP_StepperMotor_WritePair(BSP_StepperMotor_t motor_a,
                                BSP_StepperMotor_t motor_b,
                                GPIO_PinState state)
{
    const uint16_t pin_a = BSP_StepperMotor_GetPin(motor_a);
    const uint16_t pin_b = BSP_StepperMotor_GetPin(motor_b);
    GPIO_TypeDef *const port_a = BSP_StepperMotor_GetPort(motor_a);
    GPIO_TypeDef *const port_b = BSP_StepperMotor_GetPort(motor_b);

    if ((port_a == NULL) || (port_b == NULL) ||
        (pin_a == 0U) || (pin_b == 0U))
    {
        return;
    }

    if (port_a == port_b)
    {
        HAL_GPIO_WritePin(port_a, pin_a | pin_b, state);
    }
    else
    {
        HAL_GPIO_WritePin(port_a, pin_a, state);
        HAL_GPIO_WritePin(port_b, pin_b, state);
    }
}

void BSP_StepperMotor_Pulse(BSP_StepperMotor_t motor,
                            uint32_t half_period_us)
{
    if (half_period_us == 0U)
    {
        BSP_StepperMotor_Write(motor, GPIO_PIN_RESET);
        return;
    }

    BSP_StepperMotor_Write(motor, GPIO_PIN_SET);
    BSP_Delay_us(half_period_us);
    BSP_StepperMotor_Write(motor, GPIO_PIN_RESET);
    BSP_Delay_us(half_period_us);
}

void BSP_StepperMotor_PulsePair(BSP_StepperMotor_t motor_a,
                                BSP_StepperMotor_t motor_b,
                                uint32_t half_period_us)
{
    if (half_period_us == 0U)
    {
        BSP_StepperMotor_WritePair(motor_a, motor_b, GPIO_PIN_RESET);
        return;
    }

    BSP_StepperMotor_WritePair(motor_a, motor_b, GPIO_PIN_SET);
    BSP_Delay_us(half_period_us);
    BSP_StepperMotor_WritePair(motor_a, motor_b, GPIO_PIN_RESET);
    BSP_Delay_us(half_period_us);
}

void BSP_StepperMotor_SetDirection(BSP_StepperMotor_t motor,
                                   GPIO_PinState direction)
{
    const uint16_t pin = BSP_StepperMotor_GetDirectionPin(motor);
    GPIO_TypeDef *const port = BSP_StepperMotor_GetDirectionPort(motor);

    if ((port != NULL) && (pin != 0U))
    {
        HAL_GPIO_WritePin(port, pin, direction);
        BSP_Delay_us(BSP_STEPPER_DIR_SETUP_TIME_US);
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
    HAL_GPIO_WritePin(STEP_MOTOR1_GPIO_Port,
                      STEP_MOTOR1_Pin | STEP_MOTOR2_Pin | STEP_MOTOR3_Pin |
                          STEP_MOTOR4_Pin,
                      GPIO_PIN_RESET);
}
