#include "uart1.h"
#include "main.h"
#include "usart.h"
#include "Uart2.h"
#include "k230_uart.h"

#include <stdio.h>
#include <stdlib.h>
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
#define UART1_Y_TEST_MAX_PULSES    300U
#define UART1_TEST_FRAME_QUEUE_DEPTH 4U

/* ROS link uses USART3, USART1 is kept as a serial assistant test port. */
static uint8_t ros_rx_buffer[UART1_RX_BUFFER_SIZE];
static uint8_t test_rx_line_buffer[UART1_RX_BUFFER_SIZE];
static uint8_t test_rx_queue[UART1_TEST_FRAME_QUEUE_DEPTH][UART1_RX_BUFFER_SIZE];
static uint8_t ros_rx_index = 0U;
static uint8_t test_rx_index = 0U;
static uint8_t test_rx_discard = 0U;
static volatile uint8_t ros_frame_ready = 0U;
static volatile uint8_t test_rx_queue_head = 0U;
static volatile uint8_t test_rx_queue_tail = 0U;
static volatile uint8_t test_rx_queue_count = 0U;
static volatile uint8_t ros_rx_seen = 0U;
static volatile uint8_t test_binary_mode = 0U;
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

static void BSP_UART_ResetTestQueue(void)
{
    test_rx_index = 0U;
    test_rx_discard = 0U;
    test_rx_queue_head = 0U;
    test_rx_queue_tail = 0U;
    test_rx_queue_count = 0U;
}

static void BSP_UART_HandleTestByte(uint8_t rx_byte)
{
    uint8_t queue_tail;

    if (rx_byte == '\n')
    {
        if ((test_rx_discard == 0U) &&
            (test_rx_index != 0U) &&
            (test_rx_queue_count < UART1_TEST_FRAME_QUEUE_DEPTH))
        {
            test_rx_line_buffer[test_rx_index] = '\0';
            queue_tail = test_rx_queue_tail;
            memcpy(test_rx_queue[queue_tail],
                   test_rx_line_buffer,
                   (size_t)test_rx_index + 1U);
            test_rx_queue_tail =
                (uint8_t)((queue_tail + 1U) % UART1_TEST_FRAME_QUEUE_DEPTH);
            __DMB();
            ++test_rx_queue_count;
        }

        test_rx_index = 0U;
        test_rx_discard = 0U;
        return;
    }

    if (rx_byte == '\r')
    {
        return;
    }

    if (test_rx_discard != 0U)
    {
        return;
    }

    if (test_rx_index < (UART1_RX_BUFFER_SIZE - 1U))
    {
        test_rx_line_buffer[test_rx_index++] = rx_byte;
    }
    else
    {
        test_rx_index = 0U;
        test_rx_discard = 1U;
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

static uint8_t BSP_UART_ParseTestCommand(uint8_t *rx_buffer,
                                         BSP_UART_TestCommand_t *command)
{
    unsigned long plan_id;
    unsigned int mode_id;
    unsigned int job_id;
    unsigned int count;
    long pick_x;
    long pick_y;
    long place_x;
    long place_y;
    long target_x;
    long target_y;
    long target_z;
    char extra;
    int result;

    if ((rx_buffer == NULL) || (command == NULL))
    {
        return 0U;
    }
    memset(command, 0, sizeof(*command));

    if (strcmp((char *)rx_buffer, "STOP") == 0)
    {
        command->type = BSP_UART_TEST_COMMAND_STOP;
        return 1U;
    }
    if ((strcmp((char *)rx_buffer, "HOME") == 0) ||
        (strcmp((char *)rx_buffer, "HOME,XY") == 0))
    {
        command->type = BSP_UART_TEST_COMMAND_HOME_XY;
        return 1U;
    }
    if (strcmp((char *)rx_buffer, "SERVO,OFF") == 0)
    {
        command->type = BSP_UART_TEST_COMMAND_SERVO_OFF;
        return 1U;
    }
    result = sscanf((char *)rx_buffer, "SERVO,%u%c", &count, &extra);
    if ((result == 1) && (count <= 65535U))
    {
        command->type = BSP_UART_TEST_COMMAND_SERVO;
        command->servo_angle_deg = (uint16_t)count;
        return 1U;
    }
    result = sscanf((char *)rx_buffer,
                    "MOVE,%ld,%ld,%ld%c",
                    &target_x,
                    &target_y,
                    &target_z,
                    &extra);
    if ((result == 3) &&
        (target_x >= 0L) && (target_y >= 0L) && (target_z >= 0L))
    {
        command->type = BSP_UART_TEST_COMMAND_MOVE_XYZ;
        command->target_x_pulses = (int32_t)target_x;
        command->target_y_pulses = (int32_t)target_y;
        command->target_z_pulses = (int32_t)target_z;
        return 1U;
    }
    result = sscanf((char *)rx_buffer, "YTEST,%u%c", &count, &extra);
    if ((result == 1) && (count > 0U) && (count <= UART1_Y_TEST_MAX_PULSES))
    {
        command->type = BSP_UART_TEST_COMMAND_YTEST;
        command->test_pulses = (uint16_t)count;
        return 1U;
    }
    result = sscanf((char *)rx_buffer, "M12TEST,%u%c", &count, &extra);
    if ((result == 1) && (count > 0U) && (count <= UART1_Y_TEST_MAX_PULSES))
    {
        command->type = BSP_UART_TEST_COMMAND_M12TEST;
        command->test_pulses = (uint16_t)count;
        return 1U;
    }

    result = sscanf((char *)rx_buffer, "M3TEST,%u%c", &count, &extra);
    if ((result == 1) && (count > 0U) && (count <= UART1_Y_TEST_MAX_PULSES))
    {
        command->type = BSP_UART_TEST_COMMAND_M3TEST;
        command->test_pulses = (uint16_t)count;
        return 1U;
    }



    result = sscanf((char *)rx_buffer,
                    "PLAN,%lu,%u,%u%c",
                    &plan_id,
                    &mode_id,
                    &count,
                    &extra);
    if (result == 3)
    {
        if ((plan_id == 0UL) || (plan_id > 65535UL) ||
            (mode_id == 0U) || (mode_id > 255U) ||
            (count == 0U) || (count > 4U))
        {
            return 0U;
        }
        command->type = BSP_UART_TEST_COMMAND_PLAN;
        command->plan_id = (uint16_t)plan_id;
        command->mode_id = (uint8_t)mode_id;
        command->count = (uint8_t)count;
        return 1U;
    }

    result = sscanf((char *)rx_buffer,
                    "PLAN,%lu,%u%c",
                    &plan_id,
                    &mode_id,
                    &extra);
    if (result == 2)
    {
        if ((plan_id == 0UL) || (plan_id > 65535UL) ||
            (mode_id == 0U) || (mode_id > 255U))
        {
            return 0U;
        }
        command->type = BSP_UART_TEST_COMMAND_PLAN;
        command->plan_id = (uint16_t)plan_id;
        command->mode_id = (uint8_t)mode_id;
        command->count = 1U;
        return 1U;
    }

    result = sscanf((char *)rx_buffer,
                    "JOB,%lu,%u,%ld,%ld,%ld,%ld%c",
                    &plan_id,
                    &job_id,
                    &pick_x,
                    &pick_y,
                    &place_x,
                    &place_y,
                    &extra);
    if ((result == 6) && (plan_id > 0UL) && (plan_id <= 65535UL) &&
        (job_id <= 255U))
    {
        command->type = BSP_UART_TEST_COMMAND_JOB;
        command->plan_id = (uint16_t)plan_id;
        command->job_id = (uint8_t)job_id;
        command->pick_x_pulses = (int32_t)pick_x;
        command->pick_y_pulses = (int32_t)pick_y;
        command->place_x_pulses = (int32_t)place_x;
        command->place_y_pulses = (int32_t)place_y;
        return 1U;
    }

    result = sscanf((char *)rx_buffer, "DONE,%lu%c", &plan_id, &extra);
    if ((result == 1) && (plan_id > 0UL) && (plan_id <= 65535UL))
    {
        command->type = BSP_UART_TEST_COMMAND_DONE;
        command->plan_id = (uint16_t)plan_id;
        return 1U;
    }

    return 0U;
}

void BSP_UART_StartReceive(void)
{
    test_binary_mode = 0U;
    ros_rx_index = 0U;
    ros_frame_ready = 0U;
    BSP_UART_ResetTestQueue();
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

void BSP_UART_StartBinaryTestReceive(void)
{
    BSP_UART_ResetTestQueue();
    test_binary_mode = 1U;

    if (HAL_UART_Receive_IT(&TEST_UART_HANDLE, &test_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }
}
void BSP_UART_StartTextTestReceive(void)
{
    BSP_UART_ResetTestQueue();
    test_binary_mode = 0U;

    if (HAL_UART_Receive_IT(&TEST_UART_HANDLE, &test_rx_byte, 1U) != HAL_OK)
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

    return BSP_UART_ParseCommand(ros_rx_buffer,
                                 &ros_frame_ready,
                                 command);
}

uint8_t BSP_UART1_GetTestCommand(BSP_UART_TestCommand_t *command)
{
    uint8_t frame[UART1_RX_BUFFER_SIZE];
    uint8_t result;
    uint32_t primask;

    if (command == NULL)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (test_rx_queue_count == 0U)
    {
        if (primask == 0U)
        {
            __enable_irq();
        }
        return 0U;
    }

    memcpy(frame,
           test_rx_queue[test_rx_queue_head],
           UART1_RX_BUFFER_SIZE);
    test_rx_queue_head =
        (uint8_t)((test_rx_queue_head + 1U) % UART1_TEST_FRAME_QUEUE_DEPTH);
    --test_rx_queue_count;
    if (primask == 0U)
    {
        __enable_irq();
    }

    result = BSP_UART_ParseTestCommand(frame, command);
    return result;
}

uint8_t BSP_UART1_SendTestText(const char *text, uint16_t length)
{
    if ((text == NULL) || (length == 0U))
    {
        return 0U;
    }

    return (HAL_UART_Transmit(&TEST_UART_HANDLE,
                              (uint8_t *)text,
                              length,
                              UART1_TX_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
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
        if (test_binary_mode != 0U)
        {
            K230_UART_FeedByte(K230_UART_TRANSPORT_USART1, test_rx_byte);
        }
        else
        {
            BSP_UART_HandleTestByte(test_rx_byte);
        }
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

        BSP_UART_ResetTestQueue();

        (void)HAL_UART_Receive_IT(huart, &test_rx_byte, 1U);
    }
    else if (huart->Instance == USART2)
    {
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        (void)HAL_UART_Receive_IT(huart, &uart2_rx_byte, 1U);
    }
}
