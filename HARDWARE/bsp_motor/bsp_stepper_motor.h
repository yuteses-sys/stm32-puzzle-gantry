#ifndef BSP_STEPPER_MOTOR_H
#define BSP_STEPPER_MOTOR_H

#include "main.h"

typedef enum
{
    BSP_STEPPER_MOTOR_1 = 1U, /* PC6 */
    BSP_STEPPER_MOTOR_2,      /* PC7 */
    BSP_STEPPER_MOTOR_3,      /* PC8 */
    BSP_STEPPER_MOTOR_4       /* PC9 */
} BSP_StepperMotor_t;

/**
 * @brief 控制指定步进电机的 STEP 信号电平。
 * @param motor 电机编号，1~4 分别对应 PC6~PC9。
 * @param state 输出电平；置高后再置低可产生一个步进脉冲。
 */
void BSP_StepperMotor_Write(BSP_StepperMotor_t motor, GPIO_PinState state);

/**
 * @brief Set the DIR signal level of the selected stepper motor.
 * @param motor Motor number; DIR pins are PC0 to PC3 for motors 1 to 4.
 * @param direction DIR signal level. Its physical rotation direction depends on driver wiring.
 */
void BSP_StepperMotor_SetDirection(BSP_StepperMotor_t motor,
                                   GPIO_PinState direction);

/**
 * @brief Set the four motor directions for the current motion mechanism.
 * Motor 1: SET toward motor side; motor 2: SET toward motor side;
 * motor 3: RESET toward motor side; motor 4: RESET upward.
 */
void BSP_StepperMotor_SetDefaultDirections(void);
/**
 * @brief 关闭全部步进电机的 STEP 信号。
 */
void BSP_StepperMotor_StopAll(void);

#endif /* BSP_STEPPER_MOTOR_H */
