#ifndef K230_UART_H
#define K230_UART_H

#include <stdbool.h>
#include <stdint.h>

#define K230_UART_PROTOCOL_VERSION 0x01U
#define K230_UART_MAX_PAYLOAD_SIZE 64U
#define K230_UART_MAX_FRAME_SIZE (12U + K230_UART_MAX_PAYLOAD_SIZE)

#define K230_UART_JOB_FLAG_VALID 0x0001U
#define K230_UART_JOB_FLAG_CORRECTION 0x0002U
#define K230_UART_JOB_FLAG_PULSE_COORDINATE 0x0004U
#define K230_UART_JOB_FLAG_DRY_RUN 0x0008U

typedef enum
{
    K230_UART_TRANSPORT_UART5 = 0U,
    K230_UART_TRANSPORT_USART1
} K230_UART_Transport_t;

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
    K230_UART_MSG_MCU_STATUS = 0x0AU,

    K230_UART_MSG_VISION_INVALID = 0x80U,
    K230_UART_MSG_PLAN_READY = 0x81U,
    K230_UART_MSG_PICK_PLACE_JOB = 0x82U,
    K230_UART_MSG_VERIFY_OK = 0x83U,
    K230_UART_MSG_CORRECT_JOB = 0x84U,
    K230_UART_MSG_REPLAN = 0x85U,
    K230_UART_MSG_ALL_DONE = 0x86U,
    K230_UART_MSG_K230_HEARTBEAT = 0x87U,
    K230_UART_MSG_STOP = 0x88U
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
    uint8_t mode_id;
    uint8_t count;
    uint16_t width_dmm;
    uint16_t height_dmm;
    uint32_t source_frame;
    uint16_t validity_ms;
    uint16_t confidence;
} K230_UART_PlanReady_t;

typedef struct
{
    uint8_t state;
    uint8_t active_job;
    uint32_t x_pulses;
    uint32_t y_pulses;
    uint32_t z_depth_pulses;
} K230_UART_McuStatus_t;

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

/**
 * @brief 初始化 K230 串口协议模块。
 *
 * 初始化接收环形缓冲区、发送队列、协议解析器和 CRC 自检，并启动
 * UART5 的 DMA 空闲接收。调用本函数前必须已经执行 MX_DMA_Init()
 * 和 MX_UART5_Init()。
 *
 * @param frame_handler 收到并校验通过一帧数据后的回调函数。允许传入
 *        NULL，此时仍会接收并统计数据，但不会向上层通知数据帧。
 * @return K230_UART_OK 初始化成功；其他返回值表示 CRC 自检或 HAL
 *         启动接收失败。
 *
 * @code
 * static void App_HandleK230Frame(const K230_UART_Frame_t *frame)
 * {
 *     // 在这里根据 frame->type 处理 K230 下发的数据。
 * }
 *
 * if (K230_UART_Init(App_HandleK230Frame) != K230_UART_OK)
 * {
 *     Error_Handler();
 * }
 * @endcode
 */
K230_UART_Result_t K230_UART_Init(K230_UART_FrameHandler_t frame_handler);
void K230_UART_SetTransport(K230_UART_Transport_t transport);
void K230_UART_FeedByte(K230_UART_Transport_t transport, uint8_t data);

/**
 * @brief 处理已经接收到的串口字节并启动等待中的发送。
 *
 * 本函数会从环形缓冲区取出数据，查找帧头，检查版本、长度和 CRC，
 * 最后调用 K230_UART_Init() 注册的回调函数。必须在主循环中持续调用，
 * 函数本身不会阻塞等待串口数据。
 *
 * @code
 * while (1)
 * {
 *     K230_UART_Process();
 *     // 其他非阻塞任务。
 * }
 * @endcode
 */
void K230_UART_Process(void);

/**
 * @brief 处理 UART5 接收错误并请求重新启动 DMA 接收。
 *
 * 该函数已经由工程中的 HAL_UART_ErrorCallback() 自动调用，正常情况
 * 下用户不需要手动调用。只有自行重写 HAL 串口错误回调时，才需要在
 * UART5 分支中调用本函数。
 *
 * @code
 * if (huart->Instance == UART5)
 * {
 *     K230_UART_HandleError();
 * }
 * @endcode
 */
void K230_UART_HandleError(void);

/**
 * @brief 获取当前串口通信统计数据。
 *
 * @param stats 用于保存统计结果的结构体地址；传入 NULL 时不执行操作。
 *
 * @code
 * K230_UART_Stats_t stats;
 * K230_UART_GetStats(&stats);
 * // stats.valid_frames：正确帧数。
 * // stats.crc_errors：CRC 错误帧数。
 * @endcode
 */
void K230_UART_GetStats(K230_UART_Stats_t *stats);

/**
 * @brief 计算 CRC16/CCITT-FALSE 校验值。
 *
 * 算法参数为多项式 0x1021、初始值 0xFFFF、不反转、结果不异或。
 * 一般情况下不需要直接调用，K230_UART_SendFrame() 和接收解析器会
 * 自动完成 CRC 计算与校验。
 *
 * @param data 待计算的数据地址；length 为 0 时允许传入 NULL。
 * @param length 数据长度，单位为字节。
 * @return 计算得到的 16 位 CRC；data 为 NULL 且 length 非 0 时返回 0。
 *
 * @code
 * uint8_t data[] = {0x01, 0x02, 0x03};
 * uint16_t crc = K230_UART_Crc16CcittFalse(data, sizeof(data));
 * @endcode
 */
uint16_t K230_UART_Crc16CcittFalse(const uint8_t *data, uint16_t length);

/**
 * @brief 按协议格式发送一帧自定义消息。
 *
 * 函数会自动添加帧头、协议版本、消息类型、数据长度、帧序号、
 * plan_id 和 CRC。数据会被复制到内部发送队列，函数返回后 payload
 * 指向的局部变量可以失效。发送采用中断方式，不会等待整帧发送完成。
 *
 * @param type 消息类型，优先使用 K230_UART_MessageType_t 中的定义。
 * @param plan_id 当前方案编号；与方案无关的消息可传入 0。
 * @param payload 有效载荷地址；payload_length 为 0 时允许传入 NULL。
 * @param payload_length 有效载荷长度，不能超过
 *        K230_UART_MAX_PAYLOAD_SIZE。
 * @return K230_UART_OK 表示成功加入发送队列；其他值表示未初始化、
 *         参数错误或发送队列已满。
 *
 * @code
 * uint8_t payload[2] = {0x12, 0x34};
 * K230_UART_SendFrame(0x20U, 1U, payload, sizeof(payload));
 * @endcode
 */
K230_UART_Result_t K230_UART_SendFrame(uint8_t type,
                                      uint16_t plan_id,
                                      const uint8_t *payload,
                                      uint16_t payload_length);

/**
 * @brief 向 K230 发送 STM32 上电握手消息。
 *
 * 通常在 K230_UART_Init() 成功后调用一次，用于通知 K230 STM32 已启动。
 *
 * @code
 * if (K230_UART_SendHello() != K230_UART_OK)
 * {
 *     // 记录发送失败或稍后重试。
 * }
 * @endcode
 */
K230_UART_Result_t K230_UART_SendHello(void);

/**
 * @brief 通知 K230 机械系统已经回零并处于安全待机位置。
 *
 * 只有电机完成回零、执行机构移到安全位置后才能调用，不能仅因为串口
 * 初始化成功就发送该消息。
 *
 * @code
 * if (axis_homed && mechanism_is_safe)
 * {
 *     K230_UART_SendStartReady();
 * }
 * @endcode
 */
K230_UART_Result_t K230_UART_SendStartReady(void);

/**
 * @brief 向 K230 请求当前方案中的指定任务。
 *
 * @param plan_id K230 下发的方案编号。
 * @param job_id 希望获取的任务编号。
 * @return 发送入队结果。
 *
 * @code
 * K230_UART_SendRequestJob(current_plan_id, next_job_id);
 * @endcode
 */
K230_UART_Result_t K230_UART_SendRequestJob(uint16_t plan_id,
                                           uint8_t job_id);

/**
 * @brief 通知 K230 已经接收并接受指定任务。
 *
 * 建议在任务数据解析成功、本地任务队列有空间且机械状态允许执行后调用。
 *
 * @param plan_id 任务所属的方案编号。
 * @param job_id 已接受的任务编号。
 * @return 发送入队结果。
 *
 * @code
 * K230_UART_SendJobAck(frame->plan_id, job.job_id);
 * @endcode
 */
K230_UART_Result_t K230_UART_SendJobAck(uint16_t plan_id, uint8_t job_id);

/**
 * @brief 通知 K230 指定任务已经执行完成。
 *
 * @param plan_id 任务所属的方案编号。
 * @param job_id 已完成的任务编号。
 * @return 发送入队结果。
 *
 * @code
 * if (motion_finished)
 * {
 *     K230_UART_SendJobDone(current_plan_id, current_job_id);
 * }
 * @endcode
 */
K230_UART_Result_t K230_UART_SendJobDone(uint16_t plan_id, uint8_t job_id);

/**
 * @brief 通知 K230 执行机构已经离开视觉拍摄区域。
 *
 * K230 可在收到该消息后进行复检或拍摄下一帧。
 *
 * @param plan_id 当前方案编号。
 * @param job_id 对应的任务编号。
 * @return 发送入队结果。
 *
 * @code
 * K230_UART_SendHeadClear(current_plan_id, current_job_id);
 * @endcode
 */
K230_UART_Result_t K230_UART_SendHeadClear(uint16_t plan_id,
                                          uint8_t job_id);

/**
 * @brief 通知 K230 指定任务执行失败。
 *
 * @param plan_id 任务所属的方案编号。
 * @param job_id 执行失败的任务编号。
 * @param reason 双方协议约定的失败原因编号。
 * @return 发送入队结果。
 *
 * @code
 * K230_UART_SendJobFailed(current_plan_id, current_job_id, 1U);
 * @endcode
 */
K230_UART_Result_t K230_UART_SendJobFailed(uint16_t plan_id,
                                          uint8_t job_id,
                                          uint8_t reason);

/**
 * @brief 向 K230 上报 STM32 或机械系统故障。
 *
 * @param reason 双方协议约定的 16 位故障编号。
 * @return 发送入队结果。
 *
 * @code
 * K230_UART_SendFault(2U);
 * @endcode
 */
K230_UART_Result_t K230_UART_SendFault(uint16_t reason);

/**
 * @brief 向 K230 发送 STM32 当前状态心跳。
 *
 * 建议由主循环中的定时任务周期调用，例如每 1000ms 发送一次。
 *
 * @param mcu_state 双方约定的 STM32 状态编号。
 * @return 发送入队结果。
 *
 * @code
 * if ((HAL_GetTick() - heartbeat_tick) >= 1000U)
 * {
 *     heartbeat_tick = HAL_GetTick();
 *     K230_UART_SendHeartbeat(mcu_state);
 * }
 * @endcode
 */
K230_UART_Result_t K230_UART_SendHeartbeat(uint8_t mcu_state);
K230_UART_Result_t K230_UART_SendStatus(uint8_t mcu_state,
                                         uint8_t active_job,
                                         uint32_t x_pulses,
                                         uint32_t y_pulses,
                                         uint32_t z_depth_pulses);

/**
 * @brief 将 PLAN_READY 消息的有效载荷解析为方案信息。
 *
 * @param frame 接收回调传入的数据帧。
 * @param plan 用于保存解析结果的结构体地址。
 * @return true 表示消息类型和长度正确且解析成功；false 表示不能解析。
 *
 * @code
 * K230_UART_PlanReady_t plan;
 * if (K230_UART_DecodePlanReady(frame, &plan))
 * {
 *     // 使用 plan.count、plan.width_dmm 等信息。
 * }
 * @endcode
 */
bool K230_UART_DecodePlanReady(const K230_UART_Frame_t *frame,
                               K230_UART_PlanReady_t *plan);

/**
 * @brief 将 PICK_PLACE_JOB 或 CORRECT_JOB 消息解析为任务参数。
 *
 * 解析结果包含任务编号、工件编号、拾取坐标、放置坐标、旋转角度、
 * 安全高度、置信度和标志位。dmm 表示 0.1mm，ddeg 表示 0.1 度。
 *
 * @param frame 接收回调传入的数据帧。
 * @param job 用于保存解析结果的任务结构体地址。
 * @return true 表示解析成功；false 表示类型或有效载荷长度不正确。
 *
 * @code
 * K230_UART_Job_t job;
 * if (K230_UART_DecodeJob(frame, &job))
 * {
 *     int16_t rotation_deg = job.rotation_ddeg / 10;
 * }
 * @endcode
 */
bool K230_UART_DecodeJob(const K230_UART_Frame_t *frame,
                         K230_UART_Job_t *job);

/**
 * @brief 将 VERIFY_OK 消息解析为视觉复检结果。
 *
 * @param frame 接收回调传入的数据帧。
 * @param result 用于保存位置和角度偏差、置信度的结构体地址。
 * @return true 表示解析成功；false 表示类型或长度不正确。
 *
 * @code
 * K230_UART_VerifyResult_t result;
 * if (K230_UART_DecodeVerifyResult(frame, &result))
 * {
 *     // result.dx_dmm 和 result.dy_dmm 为位置偏差。
 * }
 * @endcode
 */
bool K230_UART_DecodeVerifyResult(const K230_UART_Frame_t *frame,
                                  K230_UART_VerifyResult_t *result);

/**
 * @brief 将 VISION_INVALID 消息解析为视觉无效原因。
 *
 * @param frame 接收回调传入的数据帧。
 * @param result 用于保存原因编号和来源图像编号的结构体地址。
 * @return true 表示解析成功；false 表示类型或长度不正确。
 *
 * @code
 * K230_UART_VisionInvalid_t result;
 * if (K230_UART_DecodeVisionInvalid(frame, &result))
 * {
 *     // 根据 result.reason 决定等待还是上报故障。
 * }
 * @endcode
 */
bool K230_UART_DecodeVisionInvalid(const K230_UART_Frame_t *frame,
                                   K230_UART_VisionInvalid_t *result);

/**
 * @brief 将 REPLAN 消息解析为重新规划请求。
 *
 * @param frame 接收回调传入的数据帧。
 * @param result 用于保存重新规划原因和任务编号的结构体地址。
 * @return true 表示解析成功；false 表示类型或长度不正确。
 *
 * @code
 * K230_UART_Replan_t result;
 * if (K230_UART_DecodeReplan(frame, &result))
 * {
 *     // 停止领取旧方案中的后续任务。
 * }
 * @endcode
 */
bool K230_UART_DecodeReplan(const K230_UART_Frame_t *frame,
                            K230_UART_Replan_t *result);

/**
 * @brief 将 ALL_DONE 消息解析为全部任务完成信息。
 *
 * @param frame 接收回调传入的数据帧。
 * @param result 用于保存完成数量和置信度的结构体地址。
 * @return true 表示解析成功；false 表示类型或长度不正确。
 *
 * @code
 * K230_UART_AllDone_t result;
 * if (K230_UART_DecodeAllDone(frame, &result))
 * {
 *     // 进入任务完成状态。
 * }
 * @endcode
 */
bool K230_UART_DecodeAllDone(const K230_UART_Frame_t *frame,
                             K230_UART_AllDone_t *result);

/**
 * @brief 将 K230_HEARTBEAT 消息解析为 K230 状态信息。
 *
 * @param frame 接收回调传入的数据帧。
 * @param heartbeat 用于保存 K230 状态、当前任务和标志位的结构体地址。
 * @return true 表示解析成功；false 表示类型或长度不正确。
 *
 * @code
 * K230_UART_K230Heartbeat_t heartbeat;
 * if (K230_UART_DecodeK230Heartbeat(frame, &heartbeat))
 * {
 *     // 保存 heartbeat.state 或刷新通信超时计时。
 * }
 * @endcode
 */
bool K230_UART_DecodeK230Heartbeat(const K230_UART_Frame_t *frame,
                                   K230_UART_K230Heartbeat_t *heartbeat);

#endif /* K230_UART_H */
