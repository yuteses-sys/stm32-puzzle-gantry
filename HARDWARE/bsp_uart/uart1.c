#include "uart1.h"
#include "main.h"
#include "usart.h"
#include "Uart2.h"

#include <stdio.h>
#include <string.h>

#define UART1_SPEED_MIN_MM_S       (-32767 - 1)
#define UART1_SPEED_MAX_MM_S       32767
#define UART1_STEERING_MIN_CDEG    (-3000)
#define UART1_STEERING_MAX_CDEG    3000
#define UART1_TX_BUFFER_SIZE       64U
#define UART1_TX_TIMEOUT_MS        20U

static uint8_t uart1_rx_buffer[UART1_RX_BUFFER_SIZE];
static uint8_t uart1_rx_index = 0U;
static volatile uint8_t uart1_frame_ready = 0U;
static uint8_t uart1_rx_byte;
static uint8_t uart2_rx_byte;

void BSP_UART_StartReceive(void)
{
    uart1_rx_index = 0U;
    uart1_frame_ready = 0U;

    if (HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }
}

uint8_t BSP_UART1_Process(ROS_Command_t *command)
{
    int speed;
    int steering;
    int result;
    char extra;

    if ((command == NULL) || (uart1_frame_ready == 0U))
    {
        return 0U;
    }

    result = sscanf((char *)uart1_rx_buffer,
                    "CMD,%d,%d %c",
                    &speed,
                    &steering,
                    &extra);

    if ((result != 2) ||
        (speed < UART1_SPEED_MIN_MM_S) ||
        (speed > UART1_SPEED_MAX_MM_S) ||
        (steering < UART1_STEERING_MIN_CDEG) ||
        (steering > UART1_STEERING_MAX_CDEG))
    {
        uart1_frame_ready = 0U;
        command->valid = 0U;
        return 0U;
    }

    uart1_frame_ready = 0U;
    command->speed_mm_s = (int16_t)speed;
    command->steering_cdeg = (int16_t)steering;
    command->update_tick = HAL_GetTick();
    command->valid = 1U;

    return 1U;
}

uint8_t BSP_UART1_SendTelemetry(int32_t left_delta,
                               int32_t right_delta,
                               int16_t gyro_z,
                               uint32_t tick)
{
    char tx_buffer[UART1_TX_BUFFER_SIZE];
    int length;

    length = snprintf(tx_buffer,
                      sizeof(tx_buffer),
                      "TEL,%ld,%ld,%d,%lu\r\n",
                      (long)left_delta,
                      (long)right_delta,
                      (int)gyro_z,
                      (unsigned long)tick);

    if ((length <= 0) || (length >= (int)sizeof(tx_buffer)))
    {
        return 0U;
    }

    if (HAL_UART_Transmit(&huart1,
                          (uint8_t *)tx_buffer,
                          (uint16_t)length,
                          UART1_TX_TIMEOUT_MS) != HAL_OK)
    {
        return 0U;
    }

    return 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Uart2_CheckReset(uart2_rx_byte);
        (void)HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1U);
    }
    else if (huart->Instance == USART1)
    {
        if (uart1_frame_ready == 0U)
        {
            if (uart1_rx_byte == '\n')
            {
                uart1_rx_buffer[uart1_rx_index] = '\0';
                uart1_rx_index = 0U;
                uart1_frame_ready = 1U;
            }
            else if (uart1_rx_byte != '\r')
            {
                if (uart1_rx_index < (UART1_RX_BUFFER_SIZE - 1U))
                {
                    uart1_rx_buffer[uart1_rx_index++] = uart1_rx_byte;
                }
                else
                {
                    uart1_rx_index = 0U;
                }
            }
        }

        (void)HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        uart1_rx_index = 0U;
        uart1_frame_ready = 0U;

        (void)HAL_UART_Receive_IT(huart, &uart1_rx_byte, 1U);
    }
    else if (huart->Instance == USART2)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        (void)HAL_UART_Receive_IT(huart, &uart2_rx_byte, 1U);
    }
}
