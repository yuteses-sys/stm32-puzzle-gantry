#ifndef __UART1_H
#define __UART1_H

#include <stdint.h>

#define UART1_RX_BUFFER_SIZE 64U

typedef struct
{
    int16_t speed_mm_s;
    int16_t steering_cdeg;
    uint32_t update_tick;
    uint8_t valid;
} ROS_Command_t;

typedef enum
{
    BSP_UART_TEST_COMMAND_NONE = 0U,
    BSP_UART_TEST_COMMAND_PLAN,
    BSP_UART_TEST_COMMAND_JOB,
    BSP_UART_TEST_COMMAND_DONE,
    BSP_UART_TEST_COMMAND_STOP,
    BSP_UART_TEST_COMMAND_HOME_XY,
    BSP_UART_TEST_COMMAND_MOVE_XYZ,
    BSP_UART_TEST_COMMAND_YTEST,
    BSP_UART_TEST_COMMAND_M12TEST,
    BSP_UART_TEST_COMMAND_M3TEST,
    BSP_UART_TEST_COMMAND_SERVO,
    BSP_UART_TEST_COMMAND_SERVO_OFF,
} BSP_UART_TestCommandType_t;

typedef struct
{
    BSP_UART_TestCommandType_t type;
    uint16_t plan_id;
    uint8_t mode_id;
    uint8_t count;
    uint8_t job_id;
    int32_t pick_x_pulses;
    int32_t pick_y_pulses;
    int32_t place_x_pulses;
    int32_t place_y_pulses;
    int32_t target_x_pulses;
    int32_t target_y_pulses;
    int32_t target_z_pulses;
    uint16_t test_pulses;
    uint16_t servo_angle_deg;
} BSP_UART_TestCommand_t;

void BSP_UART_StartReceive(void);
void BSP_UART_StartBinaryTestReceive(void);
void BSP_UART_StartTextTestReceive(void);
uint8_t BSP_UART3_HasReceived(void);
uint8_t BSP_UART1_Process(ROS_Command_t *command);
uint8_t BSP_UART1_GetTestCommand(BSP_UART_TestCommand_t *command);
uint8_t BSP_UART1_SendTestText(const char *text, uint16_t length);
uint8_t BSP_UART1_SendTelemetry(int32_t left_delta,
                                int32_t right_delta,
                                int16_t gyro_z,
                                uint32_t tick);

#endif
