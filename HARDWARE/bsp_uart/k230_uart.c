#include "k230_uart.h"

#include "main.h"
#include "usart.h"

#include <string.h>

#define K230_UART_HANDLE huart5
#define K230_UART_INSTANCE UART5

#define K230_UART_RX_DMA_BUFFER_SIZE 128U
#define K230_UART_RX_RING_SIZE 256U
#define K230_UART_RX_RING_MASK (K230_UART_RX_RING_SIZE - 1U)
#define K230_UART_TX_QUEUE_DEPTH 8U

typedef struct
{
    uint8_t data[K230_UART_MAX_FRAME_SIZE];
    uint16_t length;
} K230_UART_TxItem_t;

typedef struct
{
    uint8_t data[K230_UART_MAX_FRAME_SIZE];
    uint16_t used;
} K230_UART_Parser_t;

static uint8_t k230_rx_dma_buffer[K230_UART_RX_DMA_BUFFER_SIZE];
static uint8_t k230_rx_ring[K230_UART_RX_RING_SIZE];
static volatile uint16_t k230_rx_head;
static volatile uint16_t k230_rx_tail;
static volatile bool k230_rx_restart_pending;

static K230_UART_TxItem_t k230_tx_queue[K230_UART_TX_QUEUE_DEPTH];
static volatile uint8_t k230_tx_head;
static volatile uint8_t k230_tx_tail;
static volatile uint8_t k230_tx_count;
static volatile bool k230_tx_active;

static K230_UART_Parser_t k230_parser;
static K230_UART_FrameHandler_t k230_frame_handler;
static K230_UART_Stats_t k230_stats;
static uint16_t k230_tx_sequence;
static bool k230_initialized;
static K230_UART_Transport_t k230_transport;

static uint32_t K230_UART_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void K230_UART_ExitCritical(uint32_t primask)
{
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static uint16_t K230_UART_GetLe16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int16_t K230_UART_GetLeI16(const uint8_t *data)
{
    return (int16_t)K230_UART_GetLe16(data);
}

static uint32_t K230_UART_GetLe32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void K230_UART_PutLe16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void K230_UART_PutLe32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static UART_HandleTypeDef *K230_UART_GetTxHandle(void)
{
    if (k230_transport == K230_UART_TRANSPORT_USART1)
    {
        return &huart1;
    }

    return &K230_UART_HANDLE;
}

uint16_t K230_UART_Crc16CcittFalse(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t index;
    uint8_t bit;

    if ((data == NULL) && (length != 0U))
    {
        return 0U;
    }

    for (index = 0U; index < length; ++index)
    {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

static bool K230_UART_CrcSelfTest(void)
{
    static const uint8_t test_body[] =
    {
        0x01U, 0x03U, 0x01U, 0x00U, 0x34U,
        0x12U, 0x21U, 0x00U, 0xFFU
    };

    return (K230_UART_Crc16CcittFalse(test_body,
                                      (uint16_t)sizeof(test_body)) ==
            0x5F64U);
}

static HAL_StatusTypeDef K230_UART_StartReceive(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(&K230_UART_HANDLE,
                                          k230_rx_dma_buffer,
                                          K230_UART_RX_DMA_BUFFER_SIZE);
    if ((status == HAL_OK) && (K230_UART_HANDLE.hdmarx != NULL))
    {
        __HAL_DMA_DISABLE_IT(K230_UART_HANDLE.hdmarx, DMA_IT_HT);
    }

    k230_rx_restart_pending = (status != HAL_OK);
    return status;
}

static void K230_UART_PushRxBytes(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    for (index = 0U; index < length; ++index)
    {
        uint16_t next_head =
            (uint16_t)((k230_rx_head + 1U) & K230_UART_RX_RING_MASK);

        if (next_head == k230_rx_tail)
        {
            ++k230_stats.rx_overflows;
            break;
        }

        k230_rx_ring[k230_rx_head] = data[index];
        k230_rx_head = next_head;
        ++k230_stats.rx_bytes;
    }
}

static bool K230_UART_PopRxByte(uint8_t *data)
{
    if ((data == NULL) || (k230_rx_tail == k230_rx_head))
    {
        return false;
    }

    *data = k230_rx_ring[k230_rx_tail];
    k230_rx_tail =
        (uint16_t)((k230_rx_tail + 1U) & K230_UART_RX_RING_MASK);
    return true;
}

static void K230_UART_ParserDiscard(uint16_t count)
{
    if (count >= k230_parser.used)
    {
        k230_parser.used = 0U;
        return;
    }

    k230_parser.used = (uint16_t)(k230_parser.used - count);
    memmove(k230_parser.data,
            &k230_parser.data[count],
            k230_parser.used);
}

static void K230_UART_DispatchFrame(uint16_t payload_length)
{
    K230_UART_Frame_t frame;

    frame.type = k230_parser.data[3];
    frame.sequence = K230_UART_GetLe16(&k230_parser.data[6]);
    frame.plan_id = K230_UART_GetLe16(&k230_parser.data[8]);
    frame.payload_length = payload_length;

    if (payload_length != 0U)
    {
        memcpy(frame.payload,
               &k230_parser.data[10],
               payload_length);
    }

    ++k230_stats.valid_frames;
    if (k230_frame_handler != NULL)
    {
        k230_frame_handler(&frame);
    }
}

static void K230_UART_ParserProcess(void)
{
    uint16_t position;
    uint16_t payload_length;
    uint16_t frame_length;
    uint16_t expected_crc;
    uint16_t actual_crc;

    for (;;)
    {
        if (k230_parser.used < 2U)
        {
            return;
        }

        position = 0U;
        while ((uint16_t)(position + 1U) < k230_parser.used)
        {
            if ((k230_parser.data[position] == 0xA5U) &&
                (k230_parser.data[position + 1U] == 0x5AU))
            {
                break;
            }
            ++position;
        }

        if ((uint16_t)(position + 1U) >= k230_parser.used)
        {
            if (k230_parser.data[k230_parser.used - 1U] == 0xA5U)
            {
                k230_parser.data[0] = 0xA5U;
                k230_parser.used = 1U;
            }
            else
            {
                k230_parser.used = 0U;
            }
            return;
        }

        if (position != 0U)
        {
            K230_UART_ParserDiscard(position);
        }

        if (k230_parser.used < 10U)
        {
            return;
        }

        if (k230_parser.data[2] != K230_UART_PROTOCOL_VERSION)
        {
            ++k230_stats.version_errors;
            K230_UART_ParserDiscard(1U);
            continue;
        }

        payload_length = K230_UART_GetLe16(&k230_parser.data[4]);
        if (payload_length > K230_UART_MAX_PAYLOAD_SIZE)
        {
            ++k230_stats.length_errors;
            K230_UART_ParserDiscard(1U);
            continue;
        }

        frame_length = (uint16_t)(12U + payload_length);
        if (k230_parser.used < frame_length)
        {
            return;
        }

        expected_crc =
            K230_UART_GetLe16(&k230_parser.data[10U + payload_length]);
        actual_crc =
            K230_UART_Crc16CcittFalse(&k230_parser.data[2],
                                      (uint16_t)(8U + payload_length));

        if (actual_crc != expected_crc)
        {
            ++k230_stats.crc_errors;
            K230_UART_ParserDiscard(1U);
            continue;
        }

        K230_UART_DispatchFrame(payload_length);
        K230_UART_ParserDiscard(frame_length);
    }
}

static void K230_UART_ParserFeed(uint8_t data)
{
    if (k230_parser.used == K230_UART_MAX_FRAME_SIZE)
    {
        K230_UART_ParserDiscard(1U);
    }

    k230_parser.data[k230_parser.used] = data;
    ++k230_parser.used;
    K230_UART_ParserProcess();
}

static void K230_UART_TryStartTx(void)
{
    HAL_StatusTypeDef status;
    uint32_t primask;

    primask = K230_UART_EnterCritical();

    if (!k230_initialized || k230_tx_active || (k230_tx_count == 0U))
    {
        K230_UART_ExitCritical(primask);
        return;
    }

    k230_tx_active = true;
    status = HAL_UART_Transmit_IT(K230_UART_GetTxHandle(),
                                  k230_tx_queue[k230_tx_head].data,
                                  k230_tx_queue[k230_tx_head].length);
    if (status != HAL_OK)
    {
        k230_tx_active = false;
        ++k230_stats.uart_errors;
    }

    K230_UART_ExitCritical(primask);
}

static K230_UART_Result_t K230_UART_EnqueueTx(const uint8_t *data,
                                              uint16_t length)
{
    uint32_t primask;

    if ((data == NULL) ||
        (length == 0U) ||
        (length > K230_UART_MAX_FRAME_SIZE))
    {
        return K230_UART_ERROR_INVALID_ARGUMENT;
    }

    primask = K230_UART_EnterCritical();

    if (k230_tx_count >= K230_UART_TX_QUEUE_DEPTH)
    {
        ++k230_stats.tx_queue_full;
        K230_UART_ExitCritical(primask);
        return K230_UART_ERROR_TX_QUEUE_FULL;
    }

    memcpy(k230_tx_queue[k230_tx_tail].data, data, length);
    k230_tx_queue[k230_tx_tail].length = length;
    k230_tx_tail =
        (uint8_t)((k230_tx_tail + 1U) % K230_UART_TX_QUEUE_DEPTH);
    ++k230_tx_count;

    K230_UART_ExitCritical(primask);
    K230_UART_TryStartTx();

    return K230_UART_OK;
}

K230_UART_Result_t K230_UART_Init(K230_UART_FrameHandler_t frame_handler)
{
    uint32_t primask;

    if (!K230_UART_CrcSelfTest())
    {
        return K230_UART_ERROR_CRC_SELF_TEST;
    }

    primask = K230_UART_EnterCritical();
    k230_transport = K230_UART_TRANSPORT_UART5;

    k230_initialized = false;
    k230_rx_head = 0U;
    k230_rx_tail = 0U;
    k230_rx_restart_pending = false;
    k230_tx_head = 0U;
    k230_tx_tail = 0U;
    k230_tx_count = 0U;
    k230_tx_active = false;
    k230_parser.used = 0U;
    k230_frame_handler = frame_handler;
    k230_tx_sequence = 0U;
    memset(&k230_stats, 0, sizeof(k230_stats));
    k230_initialized = true;

    K230_UART_ExitCritical(primask);

    if (K230_UART_StartReceive() != HAL_OK)
    {
        k230_initialized = false;
        return K230_UART_ERROR_HAL;
    }



    return K230_UART_OK;
}

void K230_UART_SetTransport(K230_UART_Transport_t transport)
{
    if ((transport != K230_UART_TRANSPORT_UART5) &&
        (transport != K230_UART_TRANSPORT_USART1))
    {
        return;
    }

    if (!k230_tx_active)
    {
        k230_transport = transport;
    }
}

void K230_UART_FeedByte(K230_UART_Transport_t transport, uint8_t data)
{
    if (!k230_initialized || (transport != k230_transport))
    {
        return;
    }

    K230_UART_PushRxBytes(&data, 1U);
}

void K230_UART_Process(void)
{
    uint8_t data;

    if (!k230_initialized)
    {
        return;
    }

    if (k230_rx_restart_pending)
    {
        (void)K230_UART_StartReceive();
    }

    while (K230_UART_PopRxByte(&data))
    {
        K230_UART_ParserFeed(data);
    }

    K230_UART_TryStartTx();
}

void K230_UART_HandleError(void)
{
    if (!k230_initialized)
    {
        return;
    }

    ++k230_stats.uart_errors;
    (void)HAL_UART_AbortReceive(&K230_UART_HANDLE);
    __HAL_UART_CLEAR_OREFLAG(&K230_UART_HANDLE);
    k230_rx_restart_pending = true;
}

void K230_UART_GetStats(K230_UART_Stats_t *stats)
{
    uint32_t primask;

    if (stats == NULL)
    {
        return;
    }

    primask = K230_UART_EnterCritical();
    *stats = k230_stats;
    K230_UART_ExitCritical(primask);
}

K230_UART_Result_t K230_UART_SendFrame(uint8_t type,
                                      uint16_t plan_id,
                                      const uint8_t *payload,
                                      uint16_t payload_length)
{
    uint8_t frame[K230_UART_MAX_FRAME_SIZE];
    uint16_t frame_length;
    uint16_t crc;
    K230_UART_Result_t result;

    if (!k230_initialized)
    {
        return K230_UART_ERROR_NOT_INITIALIZED;
    }

    if ((payload_length > K230_UART_MAX_PAYLOAD_SIZE) ||
        ((payload_length != 0U) && (payload == NULL)))
    {
        return K230_UART_ERROR_INVALID_ARGUMENT;
    }

    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = K230_UART_PROTOCOL_VERSION;
    frame[3] = type;
    K230_UART_PutLe16(&frame[4], payload_length);
    K230_UART_PutLe16(&frame[6], k230_tx_sequence);
    K230_UART_PutLe16(&frame[8], plan_id);

    if (payload_length != 0U)
    {
        memcpy(&frame[10], payload, payload_length);
    }

    crc = K230_UART_Crc16CcittFalse(&frame[2],
                                    (uint16_t)(8U + payload_length));
    K230_UART_PutLe16(&frame[10U + payload_length], crc);
    frame_length = (uint16_t)(12U + payload_length);

    result = K230_UART_EnqueueTx(frame, frame_length);
    if (result == K230_UART_OK)
    {
        ++k230_tx_sequence;
    }

    return result;
}

K230_UART_Result_t K230_UART_SendHello(void)
{
    return K230_UART_SendFrame(K230_UART_MSG_HELLO, 0U, NULL, 0U);
}

K230_UART_Result_t K230_UART_SendStartReady(void)
{
    return K230_UART_SendFrame(K230_UART_MSG_START_READY,
                               0U,
                               NULL,
                               0U);
}

K230_UART_Result_t K230_UART_SendRequestJob(uint16_t plan_id,
                                           uint8_t job_id)
{
    return K230_UART_SendFrame(K230_UART_MSG_REQUEST_JOB,
                               plan_id,
                               &job_id,
                               1U);
}

K230_UART_Result_t K230_UART_SendJobAck(uint16_t plan_id, uint8_t job_id)
{
    return K230_UART_SendFrame(K230_UART_MSG_JOB_ACK,
                               plan_id,
                               &job_id,
                               1U);
}

K230_UART_Result_t K230_UART_SendJobDone(uint16_t plan_id, uint8_t job_id)
{
    return K230_UART_SendFrame(K230_UART_MSG_JOB_DONE,
                               plan_id,
                               &job_id,
                               1U);
}

K230_UART_Result_t K230_UART_SendHeadClear(uint16_t plan_id,
                                          uint8_t job_id)
{
    return K230_UART_SendFrame(K230_UART_MSG_HEAD_CLEAR,
                               plan_id,
                               &job_id,
                               1U);
}

K230_UART_Result_t K230_UART_SendJobFailed(uint16_t plan_id,
                                          uint8_t job_id,
                                          uint8_t reason)
{
    uint8_t payload[2];

    payload[0] = job_id;
    payload[1] = reason;
    return K230_UART_SendFrame(K230_UART_MSG_JOB_FAILED,
                               plan_id,
                               payload,
                               (uint16_t)sizeof(payload));
}

K230_UART_Result_t K230_UART_SendFault(uint16_t reason)
{
    uint8_t payload[2];

    K230_UART_PutLe16(payload, reason);
    return K230_UART_SendFrame(K230_UART_MSG_FAULT,
                               0U,
                               payload,
                               (uint16_t)sizeof(payload));
}

K230_UART_Result_t K230_UART_SendHeartbeat(uint8_t mcu_state)
{
    return K230_UART_SendFrame(K230_UART_MSG_MCU_HEARTBEAT,
                               0U,
                               &mcu_state,
                               1U);
}

K230_UART_Result_t K230_UART_SendStatus(uint8_t mcu_state,
                                         uint8_t active_job,
                                         uint32_t x_pulses,
                                         uint32_t y_pulses,
                                         uint32_t z_depth_pulses)
{
    uint8_t payload[14];

    payload[0] = mcu_state;
    payload[1] = active_job;
    K230_UART_PutLe32(&payload[2], x_pulses);
    K230_UART_PutLe32(&payload[6], y_pulses);
    K230_UART_PutLe32(&payload[10], z_depth_pulses);
    return K230_UART_SendFrame(K230_UART_MSG_MCU_STATUS,
                               0U,
                               payload,
                               (uint16_t)sizeof(payload));
}

bool K230_UART_DecodePlanReady(const K230_UART_Frame_t *frame,
                               K230_UART_PlanReady_t *plan)


{
    if ((frame == NULL) ||
        (plan == NULL) ||
        (frame->type != K230_UART_MSG_PLAN_READY) ||
        (frame->payload_length != 14U))
    {
        return false;
    }

    plan->mode_id = frame->payload[0];
    plan->count = frame->payload[1];
    plan->width_dmm = K230_UART_GetLe16(&frame->payload[2]);
    plan->height_dmm = K230_UART_GetLe16(&frame->payload[4]);
    plan->source_frame = K230_UART_GetLe32(&frame->payload[6]);
    plan->validity_ms = K230_UART_GetLe16(&frame->payload[10]);
    plan->confidence = K230_UART_GetLe16(&frame->payload[12]);
    return true;
}

bool K230_UART_DecodeJob(const K230_UART_Frame_t *frame,
                         K230_UART_Job_t *job)
{
    if ((frame == NULL) ||
        (job == NULL) ||
        ((frame->type != K230_UART_MSG_PICK_PLACE_JOB) &&
         (frame->type != K230_UART_MSG_CORRECT_JOB)) ||
        (frame->payload_length != 18U))
    {
        return false;
    }

    job->job_id = frame->payload[0];
    job->piece_id = frame->payload[1];
    job->pick_x_dmm = K230_UART_GetLeI16(&frame->payload[2]);
    job->pick_y_dmm = K230_UART_GetLeI16(&frame->payload[4]);
    job->place_x_dmm = K230_UART_GetLeI16(&frame->payload[6]);
    job->place_y_dmm = K230_UART_GetLeI16(&frame->payload[8]);
    job->rotation_ddeg = K230_UART_GetLeI16(&frame->payload[10]);
    job->clearance_dmm = K230_UART_GetLe16(&frame->payload[12]);
    job->confidence = K230_UART_GetLe16(&frame->payload[14]);
    job->flags = K230_UART_GetLe16(&frame->payload[16]);
    return true;
}

bool K230_UART_DecodeVerifyResult(const K230_UART_Frame_t *frame,
                                  K230_UART_VerifyResult_t *result)
{
    if ((frame == NULL) ||
        (result == NULL) ||
        (frame->type != K230_UART_MSG_VERIFY_OK) ||
        (frame->payload_length != 9U))
    {
        return false;
    }

    result->job_id = frame->payload[0];
    result->dx_dmm = K230_UART_GetLeI16(&frame->payload[1]);
    result->dy_dmm = K230_UART_GetLeI16(&frame->payload[3]);
    result->dtheta_ddeg = K230_UART_GetLeI16(&frame->payload[5]);
    result->confidence = K230_UART_GetLe16(&frame->payload[7]);
    return true;
}

bool K230_UART_DecodeVisionInvalid(const K230_UART_Frame_t *frame,
                                   K230_UART_VisionInvalid_t *result)
{
    if ((frame == NULL) ||
        (result == NULL) ||
        (frame->type != K230_UART_MSG_VISION_INVALID) ||
        (frame->payload_length != 5U))
    {
        return false;
    }

    result->reason = frame->payload[0];
    result->source_frame = K230_UART_GetLe32(&frame->payload[1]);
    return true;
}

bool K230_UART_DecodeReplan(const K230_UART_Frame_t *frame,
                            K230_UART_Replan_t *result)
{
    if ((frame == NULL) ||
        (result == NULL) ||
        (frame->type != K230_UART_MSG_REPLAN) ||
        (frame->payload_length != 2U))
    {
        return false;
    }

    result->reason = frame->payload[0];
    result->job_id = frame->payload[1];
    return true;
}

bool K230_UART_DecodeAllDone(const K230_UART_Frame_t *frame,
                             K230_UART_AllDone_t *result)
{
    if ((frame == NULL) ||
        (result == NULL) ||
        (frame->type != K230_UART_MSG_ALL_DONE) ||
        (frame->payload_length != 3U))
    {
        return false;
    }

    result->count = frame->payload[0];
    result->confidence = K230_UART_GetLe16(&frame->payload[1]);
    return true;
}

bool K230_UART_DecodeK230Heartbeat(const K230_UART_Frame_t *frame,
                                   K230_UART_K230Heartbeat_t *heartbeat)
{
    if ((frame == NULL) ||
        (heartbeat == NULL) ||
        (frame->type != K230_UART_MSG_K230_HEARTBEAT) ||
        (frame->payload_length != 4U))
    {
        return false;
    }

    heartbeat->state = frame->payload[0];
    heartbeat->active_job = frame->payload[1];
    heartbeat->flags = K230_UART_GetLe16(&frame->payload[2]);
    return true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance != K230_UART_INSTANCE)
    {
        return;
    }

    if (size > K230_UART_RX_DMA_BUFFER_SIZE)
    {
        size = K230_UART_RX_DMA_BUFFER_SIZE;
    }

    if (k230_transport == K230_UART_TRANSPORT_UART5)
    {
        K230_UART_PushRxBytes(k230_rx_dma_buffer, size);
    }
    (void)K230_UART_StartReceive();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    uint32_t primask;

    if (huart != K230_UART_GetTxHandle())
    {
        return;
    }

    primask = K230_UART_EnterCritical();

    if (k230_tx_active && (k230_tx_count != 0U))
    {
        k230_tx_head =
            (uint8_t)((k230_tx_head + 1U) % K230_UART_TX_QUEUE_DEPTH);
        --k230_tx_count;
        ++k230_stats.tx_frames;
    }
    k230_tx_active = false;

    K230_UART_ExitCritical(primask);
    K230_UART_TryStartTx();
}
