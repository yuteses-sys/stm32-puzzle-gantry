#ifndef K230_UART_H
#define K230_UART_H

#include <stdbool.h>
#include <stdint.h>

#define K230_UART_PROTOCOL_VERSION 0x01U
#define K230_UART_MAX_PAYLOAD_SIZE 64U
#define K230_UART_MAX_FRAME_SIZE (12U + K230_UART_MAX_PAYLOAD_SIZE)

#define K230_UART_JOB_FLAG_VALID 0x0001U
#define K230_UART_JOB_FLAG_CORRECTION 0x0002U

typedef enum
{
    K230_UART_MSG_HELLO = 0x01U,
    K230_UART_MSG_START_READY = 0x02U,
    K230_UART_MSG_REQUEST_JOB = 0x03U,
    K230_UART_MSG_JOB_ACK = 0x04U,
    K230_UART_MSG_JOB_DONE = 0x05U,
    K230_UART_MSG_HEAD_CLEAR = 0x06U,
    K230_UART_MSG_JOB_FAILED = 0x07U,
    K230_UART_MSG_FAULT = 0x08U,
    K230_UART_MSG_MCU_HEARTBEAT = 0x09U,

    K230_UART_MSG_VISION_INVALID = 0x80U,
    K230_UART_MSG_PLAN_READY = 0x81U,
    K230_UART_MSG_PICK_PLACE_JOB = 0x82U,
    K230_UART_MSG_VERIFY_OK = 0x83U,
    K230_UART_MSG_CORRECT_JOB = 0x84U,
    K230_UART_MSG_REPLAN = 0x85U,
    K230_UART_MSG_ALL_DONE = 0x86U,
    K230_UART_MSG_K230_HEARTBEAT = 0x87U
} K230_UART_MessageType_t;

typedef enum
{
    K230_UART_OK = 0U,
    K230_UART_ERROR_INVALID_ARGUMENT,
    K230_UART_ERROR_NOT_INITIALIZED,
    K230_UART_ERROR_HAL,
    K230_UART_ERROR_TX_QUEUE_FULL,
    K230_UART_ERROR_CRC_SELF_TEST
} K230_UART_Result_t;

typedef struct
{
    uint8_t type;
    uint16_t sequence;
    uint16_t plan_id;
    uint16_t payload_length;
    uint8_t payload[K230_UART_MAX_PAYLOAD_SIZE];
} K230_UART_Frame_t;

typedef struct
{
    uint8_t count;
    uint16_t width_dmm;
    uint16_t height_dmm;
    uint32_t source_frame;
    uint16_t validity_ms;
    uint16_t confidence;
} K230_UART_PlanReady_t;

typedef struct
{
    uint8_t job_id;
    uint8_t piece_id;
    int16_t pick_x_dmm;
    int16_t pick_y_dmm;
    int16_t place_x_dmm;
    int16_t place_y_dmm;
    int16_t rotation_ddeg;
    uint16_t clearance_dmm;
    uint16_t confidence;
    uint16_t flags;
} K230_UART_Job_t;

typedef struct
{
    uint8_t job_id;
    int16_t dx_dmm;
    int16_t dy_dmm;
    int16_t dtheta_ddeg;
    uint16_t confidence;
} K230_UART_VerifyResult_t;

typedef struct
{
    uint8_t reason;
    uint32_t source_frame;
} K230_UART_VisionInvalid_t;

typedef struct
{
    uint8_t reason;
    uint8_t job_id;
} K230_UART_Replan_t;

typedef struct
{
    uint8_t count;
    uint16_t confidence;
} K230_UART_AllDone_t;

typedef struct
{
    uint8_t state;
    uint8_t active_job;
    uint16_t flags;
} K230_UART_K230Heartbeat_t;

typedef struct
{
    uint32_t rx_bytes;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t length_errors;
    uint32_t version_errors;
    uint32_t rx_overflows;
    uint32_t tx_frames;
    uint32_t tx_queue_full;
    uint32_t uart_errors;
} K230_UART_Stats_t;

typedef void (*K230_UART_FrameHandler_t)(const K230_UART_Frame_t *frame);

K230_UART_Result_t K230_UART_Init(K230_UART_FrameHandler_t frame_handler);
void K230_UART_Process(void);
void K230_UART_HandleError(void);
void K230_UART_GetStats(K230_UART_Stats_t *stats);

uint16_t K230_UART_Crc16CcittFalse(const uint8_t *data, uint16_t length);

K230_UART_Result_t K230_UART_SendFrame(uint8_t type,
                                      uint16_t plan_id,
                                      const uint8_t *payload,
                                      uint16_t payload_length);
K230_UART_Result_t K230_UART_SendHello(void);
K230_UART_Result_t K230_UART_SendStartReady(void);
K230_UART_Result_t K230_UART_SendRequestJob(uint16_t plan_id,
                                           uint8_t job_id);
K230_UART_Result_t K230_UART_SendJobAck(uint16_t plan_id, uint8_t job_id);
K230_UART_Result_t K230_UART_SendJobDone(uint16_t plan_id, uint8_t job_id);
K230_UART_Result_t K230_UART_SendHeadClear(uint16_t plan_id,
                                          uint8_t job_id);
K230_UART_Result_t K230_UART_SendJobFailed(uint16_t plan_id,
                                          uint8_t job_id,
                                          uint8_t reason);
K230_UART_Result_t K230_UART_SendFault(uint16_t reason);
K230_UART_Result_t K230_UART_SendHeartbeat(uint8_t mcu_state);

bool K230_UART_DecodePlanReady(const K230_UART_Frame_t *frame,
                               K230_UART_PlanReady_t *plan);
bool K230_UART_DecodeJob(const K230_UART_Frame_t *frame,
                         K230_UART_Job_t *job);
bool K230_UART_DecodeVerifyResult(const K230_UART_Frame_t *frame,
                                  K230_UART_VerifyResult_t *result);
bool K230_UART_DecodeVisionInvalid(const K230_UART_Frame_t *frame,
                                   K230_UART_VisionInvalid_t *result);
bool K230_UART_DecodeReplan(const K230_UART_Frame_t *frame,
                            K230_UART_Replan_t *result);
bool K230_UART_DecodeAllDone(const K230_UART_Frame_t *frame,
                             K230_UART_AllDone_t *result);
bool K230_UART_DecodeK230Heartbeat(const K230_UART_Frame_t *frame,
                                   K230_UART_K230Heartbeat_t *heartbeat);

#endif /* K230_UART_H */
