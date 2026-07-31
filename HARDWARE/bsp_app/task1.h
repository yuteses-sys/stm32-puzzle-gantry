#ifndef TASK1_H
#define TASK1_H

#include "k230_uart.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Z 轴绝对高度参数：通常�?需要修改下面四项�?
 * 数值越大表示吸头越高，单位为�?�进脉冲�?
 */
#define TASK1_Z_BASE_HEIGHT_PULSES 230U
#define TASK1_Z_PICK_HEIGHT_PULSES 20U
#define TASK1_Z_TRANSPORT_HEIGHT_PULSES 500U
#define TASK1_Z_PLACE_HEIGHT_PULSES 200U

#if (TASK1_Z_TRANSPORT_HEIGHT_PULSES <= TASK1_Z_BASE_HEIGHT_PULSES) || \
    (TASK1_Z_TRANSPORT_HEIGHT_PULSES <= TASK1_Z_PICK_HEIGHT_PULSES) || \
    (TASK1_Z_TRANSPORT_HEIGHT_PULSES <= TASK1_Z_PLACE_HEIGHT_PULSES)
#error "Z transport height must be the highest height"
#endif

#if (TASK1_Z_PICK_HEIGHT_PULSES >= TASK1_Z_BASE_HEIGHT_PULSES) || \
    (TASK1_Z_PICK_HEIGHT_PULSES > TASK1_Z_PLACE_HEIGHT_PULSES)
#error "Z pick height must be below base and no higher than place"
#endif

/* 以下为内部位�?换算，不需要手动修改�? */
#define TASK1_Z_TRANSPORT_POSITION_PULSES 0U
#define TASK1_Z_BASE_POSITION_PULSES \
  (TASK1_Z_TRANSPORT_HEIGHT_PULSES - TASK1_Z_BASE_HEIGHT_PULSES)
#define TASK1_Z_PICK_POSITION_PULSES \
  (TASK1_Z_TRANSPORT_HEIGHT_PULSES - TASK1_Z_PICK_HEIGHT_PULSES)
#define TASK1_Z_PLACE_POSITION_PULSES \
  (TASK1_Z_TRANSPORT_HEIGHT_PULSES - TASK1_Z_PLACE_HEIGHT_PULSES)
#define TASK1_Z_MAX_POSITION_PULSES TASK1_Z_PICK_POSITION_PULSES

typedef enum
{
  TASK1_STATE_IDLE = 0U,
  TASK1_STATE_Z_BASE_START,
  TASK1_STATE_HOME_START_X,
  TASK1_STATE_HOME_X,
  TASK1_STATE_HOME_START_Y,
  TASK1_STATE_HOME_Y,
  TASK1_STATE_WAIT_PLAN,
  TASK1_STATE_EXECUTE,
  TASK1_STATE_HOME_FINISH_X,
  TASK1_STATE_HOME_FINISH_Y,
  TASK1_STATE_COMPLETE,
  TASK1_STATE_ABORTED,
  TASK1_STATE_ERROR
} Task1State_t;

typedef enum
{
  TASK1_ERROR_NONE = 0U,
  TASK1_ERROR_PLAN,
  TASK1_ERROR_JOB,
  TASK1_ERROR_PLAN_TIMEOUT,
  TASK1_ERROR_HOME_X,
  TASK1_ERROR_HOME_Y,
  TASK1_ERROR_Z,
  TASK1_ERROR_SERVO,
  TASK1_ERROR_MOTION,
  TASK1_ERROR_STOP
} Task1Error_t;

void Task1_Init(void);
bool Task1_Start(void);
void Task1_Abort(void);
void Task1_Process(void);
void Task1_HandleK230Frame(const K230_UART_Frame_t *frame);

Task1State_t Task1_GetState(void);
Task1Error_t Task1_GetLastError(void);
bool Task1_IsActive(void);
bool Task1_HasReadyPlan(void);
bool Task1_IsPlanReceiveComplete(void);
uint16_t Task1_GetPlanId(void);
uint8_t Task1_GetModeId(void);
uint8_t Task1_GetJobCount(void);
uint8_t Task1_GetReceivedJobCount(void);
uint8_t Task1_GetActiveJob(void);
uint32_t Task1_GetDisplayRevision(void);

bool Task1_ConvertXDeciMmToPulses(int16_t x_dmm, uint32_t *pulses);
bool Task1_ConvertYDeciMmToPulses(int16_t y_dmm, uint32_t *pulses);

#endif /* TASK1_H */
