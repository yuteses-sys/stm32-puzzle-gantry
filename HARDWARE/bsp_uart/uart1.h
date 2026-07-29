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

void BSP_UART_StartReceive(void);
uint8_t BSP_UART3_HasReceived(void);
uint8_t BSP_UART1_Process(ROS_Command_t *command);
uint8_t BSP_UART1_SendTelemetry(int32_t left_delta,
                                int32_t right_delta,
                                int16_t gyro_z,
                                uint32_t tick);

#endif
