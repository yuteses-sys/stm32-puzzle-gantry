#include "uart1.h"
#include "main.h"
#include "usart.h"
#include "Uart2.h"
#include "k230_uart.h"

#include <stdio.h>
#include <string.h>

#define ROS_UART_HANDLE            huart3
#define ROS_UART_INSTANCE          USART3
#define TEST_UART_HANDLE           huart1
#define TEST_UART_INSTANCE         USART1
#define UART1_SPEED_MIN_MM_S       (-32767 - 1)
#define UART1_SPEED_MAX_MM_S       32767
#define UART1_STEERING_MIN_CDEG    (-3000)
#define UART1_STEERING_MAX_CDEG    3000
#define UART1_TX_BUFFER_SIZE       64U
#define UART1_TX_TIMEOUT_MS        20U

/* ROS link uses USART3, USART1 is kept as a serial assistant test port. */
static uint8_t ros_rx_buffer[UART1_RX_BUFFER_SIZE];
static uint8_t test_rx_buffer[UART1_RX_BUFFER_SIZE];
static uint8_t ros_rx_index = 0U;
static uint8_t test_rx_index = 0U;
static volatile uint8_t ros_frame_ready = 0U;
static volatile uint8_t test_frame_ready = 0U;
static volatile uint8_t ros_rx_seen = 0U;
static uint8_t ros_rx_byte;
static uint8_t test_rx_byte;
static uint8_t uart2_rx_byte;

static uint8_t BSP_UART_SendToCommandPorts(const char *tx_buffer,
                                           uint16_t length)
{
    uint8_t tx_ok = 0U;

    if (HAL_UART_Transmit(&ROS_UART_HANDLE,
                          (uint8_t *)tx_buffer,
                          length,
                          UART1_TX_TIMEOUT_MS) == HAL_OK)
    {
        tx_ok = 1U;
    }

    if (HAL_UART_Transmit(&TEST_UART_HANDLE,
                          (uint8_t *)tx_buffer,
                          length,
                          UART1_TX_TIMEOUT_MS) == HAL_OK)
    {
        tx_ok = 1U;
    }

    return tx_ok;
}

static uint8_t BSP_UART_SendCommandAck(const ROS_Command_t *command)
{
    char tx_buffer[UART1_TX_BUFFER_SIZE];
    int length;

    if (command == NULL)
    {
        return 0U;
    }

    length = snprintf(tx_buffer,
                      sizeof(tx_buffer),
                      "ACK,%d,%d,%lu\r\n",
                      (int)command->speed_mm_s,
                      (int)command->steering_cdeg,
                      (unsigned long)command->update_tick);

    if ((length <= 0) || (length >= (int)sizeof(tx_buffer)))
    {
        return 0U;
    }

    return BSP_UART_SendToCommandPorts(tx_buffer, (uint16_t)length);
}

static void BSP_UART_HandleCommandByte(uint8_t rx_byte,
                                       uint8_t *rx_buffer,
                                       uint8_t *rx_index,
                                       volatile uint8_t *frame_ready)
{
    if (*frame_ready == 0U)
    {
        if (rx_byte == '\n')
        {
            rx_buffer[*rx_index] = '\0';
            *rx_index = 0U;
            *frame_ready = 1U;
        }
        else if (rx_byte != '\r')
        {
            if (*rx_index < (UART1_RX_BUFFER_SIZE - 1U))
            {
                rx_buffer[(*rx_index)++] = rx_byte;
            }
            else
            {
                *rx_index = 0U;
            }
        }
    }
}

static uint8_t BSP_UART_ParseCommand(uint8_t *rx_buffer,
                                     volatile uint8_t *frame_ready,
                                     ROS_Command_t *command)
{
    int speed;
    int steering;
    int result;
    char extra;

    if (*frame_ready == 0U)
    {
        return 0U;
    }

    result = sscanf((char *)rx_buffer,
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
        *frame_ready = 0U;
        command->valid = 0U;
        return 0U;
    }

    *frame_ready = 0U;
    command->speed_mm_s = (int16_t)speed;
    command->steering_cdeg = (int16_t)steering;
    command->update_tick = HAL_GetTick();
    command->valid = 1U;

    (void)BSP_UART_SendCommandAck(command);

    return 1U;
}

void BSP_UART_StartReceive(void)
{
    ros_rx_index = 0U;
    test_rx_index = 0U;
    ros_frame_ready = 0U;
    test_frame_ready = 0U;
    ros_rx_seen = 0U;

    if (HAL_UART_Receive_IT(&ROS_UART_HANDLE, &ros_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_UART_Receive_IT(&TEST_UART_HANDLE, &test_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }
}

uint8_t BSP_UART3_HasReceived(void)
{
    return ros_rx_seen;
}

uint8_t BSP_UART1_Process(ROS_Command_t *command)
{
    if (command == NULL)
    {
        return 0U;
    }

    if (BSP_UART_ParseCommand(ros_rx_buffer, &ros_frame_ready, command) != 0U)
    {
        return 1U;
    }

    return BSP_UART_ParseCommand(test_rx_buffer, &test_frame_ready, command);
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

    return BSP_UART_SendToCommandPorts(tx_buffer, (uint16_t)length);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Uart2_CheckReset(uart2_rx_byte);
        (void)HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1U);
    }
    else if (huart->Instance == ROS_UART_INSTANCE)
    {
        ros_rx_seen = 1U;
        BSP_UART_HandleCommandByte(ros_rx_byte,
                                   ros_rx_buffer,
                                   &ros_rx_index,
                                   &ros_frame_ready);
        (void)HAL_UART_Receive_IT(&ROS_UART_HANDLE, &ros_rx_byte, 1U);
    }
    else if (huart->Instance == TEST_UART_INSTANCE)
    {
        BSP_UART_HandleCommandByte(test_rx_byte,
                                   test_rx_buffer,
                                   &test_rx_index,
                                   &test_frame_ready);
        (void)HAL_UART_Receive_IT(&TEST_UART_HANDLE, &test_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5)
    {
        K230_UART_HandleError();
    }
    else if (huart->Instance == ROS_UART_INSTANCE)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        ros_rx_index = 0U;
        ros_frame_ready = 0U;

        (void)HAL_UART_Receive_IT(huart, &ros_rx_byte, 1U);
    }
    else if (huart->Instance == TEST_UART_INSTANCE)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        test_rx_index = 0U;
        test_frame_ready = 0U;

        (void)HAL_UART_Receive_IT(huart, &test_rx_byte, 1U);
    }
    else if (huart->Instance == USART2)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        (void)HAL_UART_Receive_IT(huart, &uart2_rx_byte, 1U);
    }
}
