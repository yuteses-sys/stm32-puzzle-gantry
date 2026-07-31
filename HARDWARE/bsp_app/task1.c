#include "task1.h"

#include "bsp_magnet_key.h"
#include "bsp_servo.h"
#include "gantry_axis.h"
#include "usart.h"

#include <string.h>

#define TASK1_MAX_JOBS 4U
#define TASK1_X_MIN_DMM 0
#define TASK1_X_MAX_DMM 2100
#define TASK1_Y_MIN_DMM 0
#define TASK1_Y_MAX_DMM 2450
#define TASK1_Y_ALIGNMENT_OFFSET_DMM (-250)
#define TASK1_X_OFFSET_PULSES 1500U
#define TASK1_X_MAX_PULSES 10000U
#define TASK1_Y_MAX_PULSES 9000U
#define TASK1_X_SCALE_NUMERATOR 37611U
#define TASK1_Y_SCALE_NUMERATOR 35433U
#define TASK1_SCALE_DENOMINATOR 10000U
#define TASK1_ROUNDING_TERM (TASK1_SCALE_DENOMINATOR / 2U)
#define TASK1_MOVE_PULSE_HZ 1500U
#define TASK1_MOVE_CHUNK_PULSES 30U
#define TASK1_Z_PULSE_HZ 1500U
#define TASK1_Z_CHUNK_PULSES 30U
#define TASK1_SERVO_MIN_SETTLE_MS 300U
#define TASK1_SERVO_MS_PER_DEG 8U
#define TASK1_SERVO_MAX_SETTLE_MS 2000U
#define TASK1_MAGNET_PICK_SETTLE_MS 300U
#define TASK1_MAGNET_RELEASE_SETTLE_MS 200U
#define TASK1_SERVO_ROTATION_RANGE_DEG \
  (BSP_SERVO_MAX_ANGLE_DEG - BSP_SERVO_MIN_ANGLE_DEG)
#define TASK1_MAX_ROTATION_DDEG \
  ((int32_t)TASK1_SERVO_ROTATION_RANGE_DEG * 10)
#define TASK1_MIN_ROTATION_DDEG (-TASK1_MAX_ROTATION_DDEG)
#define TASK1_SERVO_DIRECTION_REVERSED 1U
#define TASK1_HOME_CHUNK_PULSES 10U
#define TASK1_HOME_MAX_PULSES 20000U
#define TASK1_PLAN_ASSEMBLY_TIMEOUT_MS 1000U

typedef struct
{
  K230_UART_Job_t wire;
  uint32_t pick_x_pulses;
  uint32_t pick_y_pulses;
  uint32_t place_x_pulses;
  uint32_t place_y_pulses;
  uint16_t servo_pick_angle_deg;
  uint16_t servo_place_angle_deg;
} Task1Job_t;

typedef struct
{
  uint16_t plan_id;
  K230_UART_PlanReady_t info;
  Task1Job_t jobs[TASK1_MAX_JOBS];
  uint8_t received_mask;
  uint8_t ready;
  uint32_t started_tick;
} Task1Plan_t;

typedef enum
{
  TASK1_MOTION_IN_PROGRESS = 0U,
  TASK1_MOTION_COMPLETE,
  TASK1_MOTION_ERROR
} Task1MotionResult_t;

typedef enum
{
  TASK1_PHASE_MOVE_PICK_X = 0U,
  TASK1_PHASE_MOVE_PICK_Y,
  TASK1_PHASE_SERVO_PICK,
  TASK1_PHASE_SERVO_PICK_WAIT,
  TASK1_PHASE_Z_PICK_DOWN,
  TASK1_PHASE_MAGNET_ON,
  TASK1_PHASE_MAGNET_ON_WAIT,
  TASK1_PHASE_Z_PICK_UP,
  TASK1_PHASE_MOVE_PLACE_X,
  TASK1_PHASE_MOVE_PLACE_Y,
  TASK1_PHASE_SERVO_PLACE,
  TASK1_PHASE_SERVO_PLACE_WAIT,
  TASK1_PHASE_Z_PLACE_DOWN,
  TASK1_PHASE_MAGNET_OFF,
  TASK1_PHASE_MAGNET_OFF_WAIT,
  TASK1_PHASE_Z_RETURN_BASE,
  TASK1_PHASE_JOB_DONE
} Task1ExecutePhase_t;

static Task1State_t task1_state;
static Task1Error_t task1_last_error;
static Task1Plan_t task1_staging_plan;
static Task1Plan_t task1_active_plan;
static uint8_t task1_active_job;
static uint8_t task1_execute_phase;
static uint32_t task1_home_pulses;
static uint32_t task1_wait_deadline;
static uint32_t task1_display_revision;

static void Task1_TouchDisplay(void)
{
  ++task1_display_revision;
}

static void Task1_ClearPlan(Task1Plan_t *plan)
{
  if (plan != NULL)
  {
    memset(plan, 0, sizeof(*plan));
  }
}

static uint8_t Task1_ExpectedMask(uint8_t count)
{
  return (uint8_t)((1U << count) - 1U);
}

static bool Task1_PrepareServoAngles(int16_t rotation_ddeg,
                                     uint16_t *pick_angle_deg,
                                     uint16_t *place_angle_deg)
{
  int32_t signed_rotation = rotation_ddeg;
  uint32_t magnitude_ddeg;
  uint16_t magnitude_deg;
  uint16_t low_angle;

  if ((pick_angle_deg == NULL) || (place_angle_deg == NULL) ||
      (signed_rotation < TASK1_MIN_ROTATION_DDEG) ||
      (signed_rotation > TASK1_MAX_ROTATION_DDEG))
  {
    return false;
  }

  if (TASK1_SERVO_DIRECTION_REVERSED != 0U)
  {
    signed_rotation = -signed_rotation;
  }
  magnitude_ddeg = (uint32_t)((signed_rotation < 0) ?
                                  -signed_rotation : signed_rotation);
  magnitude_deg = (uint16_t)((magnitude_ddeg + 5U) / 10U);
  low_angle = (uint16_t)(BSP_SERVO_MIN_ANGLE_DEG +
                         ((TASK1_SERVO_ROTATION_RANGE_DEG -
                           magnitude_deg) / 2U));

  if (signed_rotation >= 0)
  {
    *pick_angle_deg = low_angle;
    *place_angle_deg = (uint16_t)(low_angle + magnitude_deg);
  }
  else
  {
    *pick_angle_deg = (uint16_t)(low_angle + magnitude_deg);
    *place_angle_deg = low_angle;
  }
  return true;
}

bool Task1_ConvertXDeciMmToPulses(int16_t x_dmm, uint32_t *pulses)
{
  uint32_t scaled;
  uint32_t result;

  if ((pulses == NULL) ||
      (x_dmm < TASK1_X_MIN_DMM) ||
      (x_dmm > TASK1_X_MAX_DMM))
  {
    return false;
  }

  scaled = (uint32_t)x_dmm * TASK1_X_SCALE_NUMERATOR;
  result = TASK1_X_OFFSET_PULSES +
           ((scaled + TASK1_ROUNDING_TERM) /
            TASK1_SCALE_DENOMINATOR);
  if ((result < TASK1_X_OFFSET_PULSES) ||
      (result > TASK1_X_MAX_PULSES))
  {
    return false;
  }

  *pulses = result;
  return true;
}

bool Task1_ConvertYDeciMmToPulses(int16_t y_dmm, uint32_t *pulses)
{
  int32_t aligned_y_dmm;
  uint32_t scaled;
  uint32_t result;

  if ((pulses == NULL) ||
      (y_dmm < TASK1_Y_MIN_DMM) ||
      (y_dmm > TASK1_Y_MAX_DMM))
  {
    return false;
  }

  aligned_y_dmm = (int32_t)y_dmm + TASK1_Y_ALIGNMENT_OFFSET_DMM;
  if (aligned_y_dmm < 0)
  {
    aligned_y_dmm = 0;
  }

  scaled = (uint32_t)aligned_y_dmm * TASK1_Y_SCALE_NUMERATOR;
  result = (scaled + TASK1_ROUNDING_TERM) /
           TASK1_SCALE_DENOMINATOR;
  if (result > TASK1_Y_MAX_PULSES)
  {
    return false;
  }

  *pulses = result;
  return true;
}


static bool Task1_IsFrameIgnoredWhileExecuting(void)
{
  return (task1_state == TASK1_STATE_EXECUTE) ||
         (task1_state == TASK1_STATE_HOME_FINISH_X) ||
         (task1_state == TASK1_STATE_HOME_FINISH_Y);
}

static void Task1_RecordReceiveError(Task1Error_t error,
                                     const char *message)
{
  Task1_ClearPlan(&task1_staging_plan);
  task1_last_error = error;
  Task1_TouchDisplay();
  if (message != NULL)
  {
    Debug_UART1_Printf("TASK1_RX_ERROR,%s\r\n", message);
  }
}

static bool Task1_PrepareJob(const K230_UART_Job_t *wire,
                             Task1Job_t *job)
{
  if ((wire == NULL) || (job == NULL) ||
      ((wire->flags & K230_UART_JOB_FLAG_VALID) == 0U) ||
      ((wire->flags & K230_UART_JOB_FLAG_PULSE_COORDINATE) != 0U))
  {
    return false;
  }

  memset(job, 0, sizeof(*job));
  job->wire = *wire;
  return Task1_ConvertXDeciMmToPulses(
             wire->pick_x_dmm, &job->pick_x_pulses) &&
         Task1_ConvertYDeciMmToPulses(
             wire->pick_y_dmm, &job->pick_y_pulses) &&
         Task1_ConvertXDeciMmToPulses(
             wire->place_x_dmm, &job->place_x_pulses) &&
         Task1_ConvertYDeciMmToPulses(
             wire->place_y_dmm, &job->place_y_pulses) &&
         Task1_PrepareServoAngles(
             wire->rotation_ddeg,
             &job->servo_pick_angle_deg,
             &job->servo_place_angle_deg);
}

static void Task1_HandlePlanFrame(const K230_UART_Frame_t *frame)
{
  K230_UART_PlanReady_t plan;

  if (!K230_UART_DecodePlanReady(frame, &plan))
  {
    Task1_RecordReceiveError(TASK1_ERROR_PLAN, "DECODE");
    return;
  }
  if ((frame->plan_id == 0U) ||
      ((plan.mode_id != 1U) && (plan.mode_id != 2U)) ||
      (plan.count == 0U) || (plan.count > TASK1_MAX_JOBS))
  {
    Task1_RecordReceiveError(TASK1_ERROR_PLAN, "RANGE");
    return;
  }

  Task1_ClearPlan(&task1_staging_plan);
  task1_staging_plan.plan_id = frame->plan_id;
  task1_staging_plan.info = plan;
  task1_staging_plan.started_tick = HAL_GetTick();
  task1_last_error = TASK1_ERROR_NONE;
  Task1_TouchDisplay();
  Debug_UART1_Printf("PLAN_RX,id=%u,mode=%u,count=%u,conf=%u\r\n",
                     (unsigned int)frame->plan_id,
                     (unsigned int)plan.mode_id,
                     (unsigned int)plan.count,
                     (unsigned int)plan.confidence);
}

static void Task1_HandleJobFrame(const K230_UART_Frame_t *frame)
{
  K230_UART_Job_t wire;
  Task1Job_t converted;
  uint8_t bit;

  if (!K230_UART_DecodeJob(frame, &wire))
  {
    Task1_RecordReceiveError(TASK1_ERROR_JOB, "DECODE");
    return;
  }
  if ((task1_staging_plan.plan_id == 0U) ||
      (frame->plan_id != task1_staging_plan.plan_id) ||
      (wire.job_id >= task1_staging_plan.info.count))
  {
    Task1_RecordReceiveError(TASK1_ERROR_JOB, "ID");
    return;
  }
  if (!Task1_PrepareJob(&wire, &converted))
  {
    Task1_RecordReceiveError(TASK1_ERROR_JOB, "RANGE");
    return;
  }

  bit = (uint8_t)(1U << wire.job_id);
  if ((task1_staging_plan.received_mask & bit) != 0U)
  {
    Task1_RecordReceiveError(TASK1_ERROR_JOB, "DUPLICATE");
    return;
  }

  task1_staging_plan.jobs[wire.job_id] = converted;
  task1_staging_plan.received_mask |= bit;
  Debug_UART1_Printf(
      "JOB_RX,id=%u,pick=%d.%u,%d.%u,place=%d.%u,%d.%u,rot_ddeg=%d\r\n",
      (unsigned int)wire.job_id,
      (int)(wire.pick_x_dmm / 10),
      (unsigned int)(wire.pick_x_dmm % 10),
      (int)(wire.pick_y_dmm / 10),
      (unsigned int)(wire.pick_y_dmm % 10),
      (int)(wire.place_x_dmm / 10),
      (unsigned int)(wire.place_x_dmm % 10),
      (int)(wire.place_y_dmm / 10),
      (unsigned int)(wire.place_y_dmm % 10),
      (int)wire.rotation_ddeg);
  Debug_UART1_Printf(
      "JOB_PULSE,id=%u,pick=%lu,%lu,place=%lu,%lu\r\n",
      (unsigned int)wire.job_id,
      (unsigned long)converted.pick_x_pulses,
      (unsigned long)converted.pick_y_pulses,
      (unsigned long)converted.place_x_pulses,
      (unsigned long)converted.place_y_pulses);
  Debug_UART1_Printf(
      "JOB_SERVO,id=%u,relative=%d.%u,pick=%u,place=%u\r\n",
      (unsigned int)wire.job_id,
      (int)(wire.rotation_ddeg / 10),
      (unsigned int)((wire.rotation_ddeg < 0) ?
                         -(wire.rotation_ddeg % 10) :
                         (wire.rotation_ddeg % 10)),
      (unsigned int)converted.servo_pick_angle_deg,
      (unsigned int)converted.servo_place_angle_deg);

  if (task1_staging_plan.received_mask ==
      Task1_ExpectedMask(task1_staging_plan.info.count))
  {
    K230_UART_Stats_t stats;

    task1_staging_plan.ready = 1U;
    task1_last_error = TASK1_ERROR_NONE;
    K230_UART_GetStats(&stats);
    Debug_UART1_Printf(
        "PLAN_READY,id=%u,frames=%lu,crc=%lu,len=%lu,ver=%lu\r\n",
        (unsigned int)task1_staging_plan.plan_id,
        (unsigned long)stats.valid_frames,
        (unsigned long)stats.crc_errors,
        (unsigned long)stats.length_errors,
        (unsigned long)stats.version_errors);
  }
  Task1_TouchDisplay();
}

void Task1_HandleK230Frame(const K230_UART_Frame_t *frame)
{
  if ((frame == NULL) || Task1_IsFrameIgnoredWhileExecuting())
  {
    return;
  }

  if (frame->type == K230_UART_MSG_PLAN_READY)
  {
    Task1_HandlePlanFrame(frame);
  }
  else if (frame->type == K230_UART_MSG_PICK_PLACE_JOB)
  {
    Task1_HandleJobFrame(frame);
  }
}

static void Task1_EnterError(Task1Error_t error, const char *message)
{
  GantryAxis_CancelHome(GANTRY_AXIS_X);
  GantryAxis_CancelHome(GANTRY_AXIS_Y);
  GantryAxis_StopAll();
  BSP_Magnet_Off();
  if (BSP_Servo_IsInitialized())
  {
    (void)BSP_Servo_Stop();
  }
  Task1_ClearPlan(&task1_staging_plan);
  Task1_ClearPlan(&task1_active_plan);
  task1_last_error = error;
  task1_state = TASK1_STATE_ERROR;
  BSP_Alarm_On();
  Task1_TouchDisplay();
  Debug_UART1_Printf("TASK1_ERROR,%u,%s\r\n",
                     (unsigned int)error,
                     (message != NULL) ? message : "UNKNOWN");
}

static bool Task1_BeginHome(GantryAxis_t axis)
{
  GantryAxisResult_t result = GantryAxis_BeginHome(axis);

  task1_home_pulses = 0U;
  if (result != GANTRY_AXIS_OK)
  {
    Task1_EnterError((axis == GANTRY_AXIS_X) ?
                         TASK1_ERROR_HOME_X : TASK1_ERROR_HOME_Y,
                     "HOME_BEGIN");
    return false;
  }
  return true;
}

static Task1MotionResult_t Task1_ProcessHome(GantryAxis_t axis)
{
  GantryAxisResult_t result;
  uint32_t remaining;
  uint32_t chunk;
  bool complete = false;

  if (task1_home_pulses >= TASK1_HOME_MAX_PULSES)
  {
    GantryAxis_CancelHome(axis);
    return TASK1_MOTION_ERROR;
  }

  remaining = TASK1_HOME_MAX_PULSES - task1_home_pulses;
  chunk = (remaining > TASK1_HOME_CHUNK_PULSES) ?
              TASK1_HOME_CHUNK_PULSES : remaining;
  result = GantryAxis_HomeChunk(axis, chunk, &complete);
  if (result != GANTRY_AXIS_OK)
  {
    GantryAxis_CancelHome(axis);
    return TASK1_MOTION_ERROR;
  }
  if (complete)
  {
    return TASK1_MOTION_COMPLETE;
  }

  task1_home_pulses += chunk;
  return TASK1_MOTION_IN_PROGRESS;
}

static uint32_t Task1_GetAxisPosition(GantryAxis_t axis)
{
  return (axis == GANTRY_AXIS_X) ?
             GantryAxis_GetXPositionPulses() :
             GantryAxis_GetYPositionPulses();
}

static Task1MotionResult_t Task1_MoveAxisTo(GantryAxis_t axis,
                                            uint32_t target)
{
  uint32_t current = Task1_GetAxisPosition(axis);
  uint32_t difference;
  uint32_t chunk;
  GantryDirection_t direction;
  GantryAxisResult_t result;

  if (current == target)
  {
    return TASK1_MOTION_COMPLETE;
  }

  difference = (current > target) ?
                   (current - target) : (target - current);
  chunk = (difference > TASK1_MOVE_CHUNK_PULSES) ?
              TASK1_MOVE_CHUNK_PULSES : difference;
  direction = (target > current) ?
                  GANTRY_DIRECTION_AWAY_FROM_MOTOR :
                  GANTRY_DIRECTION_TOWARD_MOTOR;

  if ((GantryAxis_SetSpeed(axis, TASK1_MOVE_PULSE_HZ) !=
       GANTRY_AXIS_OK) ||
      (GantryAxis_SetDirection(axis, direction) != GANTRY_AXIS_OK))
  {
    return TASK1_MOTION_ERROR;
  }

  result = GantryAxis_Move(axis, chunk);
  current = Task1_GetAxisPosition(axis);
  if (current == target)
  {
    return TASK1_MOTION_COMPLETE;
  }
  if ((result == GANTRY_AXIS_ERROR_HOME_SWITCH_TRIGGERED) &&
      (target == 0U) && (current == 0U))
  {
    return TASK1_MOTION_COMPLETE;
  }

  return (result == GANTRY_AXIS_OK) ?
             TASK1_MOTION_IN_PROGRESS : TASK1_MOTION_ERROR;
}

static Task1MotionResult_t Task1_MoveZTo(uint32_t target)
{
  uint32_t current = GantryAxis_GetZPositionPulses();
  uint32_t difference;
  uint32_t chunk;
  GantryDirection_t direction;
  GantryAxisResult_t result;

  if (!GantryAxis_IsZReferenced() ||
      (target > TASK1_Z_MAX_POSITION_PULSES))
  {
    return TASK1_MOTION_ERROR;
  }
  if (current == target)
  {
    return TASK1_MOTION_COMPLETE;
  }

  difference = (current > target) ?
                   (current - target) : (target - current);
  chunk = (difference > TASK1_Z_CHUNK_PULSES) ?
              TASK1_Z_CHUNK_PULSES : difference;
  direction = (target > current) ?
                  GANTRY_DIRECTION_DOWN : GANTRY_DIRECTION_UP;

  if ((GantryAxis_SetSpeed(GANTRY_AXIS_Z, TASK1_Z_PULSE_HZ) !=
       GANTRY_AXIS_OK) ||
      (GantryAxis_SetDirection(GANTRY_AXIS_Z, direction) !=
       GANTRY_AXIS_OK))
  {
    return TASK1_MOTION_ERROR;
  }

  result = GantryAxis_Move(GANTRY_AXIS_Z, chunk);
  current = GantryAxis_GetZPositionPulses();
  if (current == target)
  {
    return TASK1_MOTION_COMPLETE;
  }
  return (result == GANTRY_AXIS_OK) ?
             TASK1_MOTION_IN_PROGRESS : TASK1_MOTION_ERROR;
}

static void Task1_BeginWait(uint32_t duration_ms)
{
  task1_wait_deadline = HAL_GetTick() + duration_ms;
}

static bool Task1_IsWaitComplete(void)
{
  return ((int32_t)(HAL_GetTick() - task1_wait_deadline) >= 0);
}

static uint32_t Task1_ServoSettleMs(uint16_t current_angle_deg,
                                    uint16_t target_angle_deg)
{
  uint32_t angle_delta;
  uint32_t settle_ms;

  angle_delta = (current_angle_deg >= target_angle_deg) ?
                    (uint32_t)(current_angle_deg - target_angle_deg) :
                    (uint32_t)(target_angle_deg - current_angle_deg);
  settle_ms = TASK1_SERVO_MIN_SETTLE_MS +
              angle_delta * TASK1_SERVO_MS_PER_DEG;
  return (settle_ms <= TASK1_SERVO_MAX_SETTLE_MS) ?
             settle_ms : TASK1_SERVO_MAX_SETTLE_MS;
}

static void Task1_AdvanceExecutePhase(void)
{
  ++task1_execute_phase;
  Task1_TouchDisplay();
}

static void Task1_ActivateStagingPlan(void)
{
  if (BSP_Servo_Init() != BSP_SERVO_OK)
  {
    Task1_EnterError(TASK1_ERROR_SERVO, "SERVO_INIT");
    return;
  }

  task1_active_plan = task1_staging_plan;
  Task1_ClearPlan(&task1_staging_plan);
  task1_active_job = 0U;
  task1_execute_phase = TASK1_PHASE_MOVE_PICK_X;
  task1_wait_deadline = 0U;
  task1_state = TASK1_STATE_EXECUTE;
  task1_last_error = TASK1_ERROR_NONE;
  Task1_TouchDisplay();
  Debug_UART1_Printf("TASK1_RUN,plan=%u,mode=%u,count=%u\r\n",
                     (unsigned int)task1_active_plan.plan_id,
                     (unsigned int)task1_active_plan.info.mode_id,
                     (unsigned int)task1_active_plan.info.count);
  Debug_UART1_Printf(
      "TASK1_ACTUATOR,Z_BASE=%u,Z_PICK=%u,Z_MOVE=%u,Z_PLACE=%u\r\n",
      (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PICK_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_TRANSPORT_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PLACE_HEIGHT_PULSES);
}

static void Task1_ProcessExecute(void)
{
  Task1Job_t *job;
  Task1MotionResult_t result;
  uint32_t servo_settle_ms;

  if (task1_active_job >= task1_active_plan.info.count)
  {
    task1_state = TASK1_STATE_HOME_FINISH_X;
    Task1_TouchDisplay();
    return;
  }

  job = &task1_active_plan.jobs[task1_active_job];
  switch ((Task1ExecutePhase_t)task1_execute_phase)
  {
    case TASK1_PHASE_MOVE_PICK_X:
      result = Task1_MoveAxisTo(GANTRY_AXIS_X, job->pick_x_pulses);
      break;

    case TASK1_PHASE_MOVE_PICK_Y:
      result = Task1_MoveAxisTo(GANTRY_AXIS_Y, job->pick_y_pulses);
      break;

    case TASK1_PHASE_SERVO_PICK:
      servo_settle_ms = Task1_ServoSettleMs(
          BSP_Servo_GetTargetAngle(), job->servo_pick_angle_deg);
      if (BSP_Servo_SetAngle(job->servo_pick_angle_deg) != BSP_SERVO_OK)
      {
        Task1_EnterError(TASK1_ERROR_SERVO, "SERVO_PICK");
        return;
      }
      Debug_UART1_Printf("SERVO_PICK,job=%u,angle=%u,wait_ms=%lu\r\n",
                         (unsigned int)task1_active_job,
                         (unsigned int)job->servo_pick_angle_deg,
                         (unsigned long)servo_settle_ms);
      Task1_BeginWait(servo_settle_ms);
      Task1_AdvanceExecutePhase();
      return;

    case TASK1_PHASE_SERVO_PICK_WAIT:
      if (Task1_IsWaitComplete())
      {
        Task1_AdvanceExecutePhase();
      }
      return;

    case TASK1_PHASE_Z_PICK_DOWN:
      result = Task1_MoveZTo(TASK1_Z_PICK_POSITION_PULSES);
      break;

    case TASK1_PHASE_MAGNET_ON:
      BSP_Magnet_On();
      Debug_UART1_Printf("MAGNET_ON,job=%u\r\n",
                         (unsigned int)task1_active_job);
      Task1_BeginWait(TASK1_MAGNET_PICK_SETTLE_MS);
      Task1_AdvanceExecutePhase();
      return;

    case TASK1_PHASE_MAGNET_ON_WAIT:
      if (Task1_IsWaitComplete())
      {
        Task1_AdvanceExecutePhase();
      }
      return;

    case TASK1_PHASE_Z_PICK_UP:
      result = Task1_MoveZTo(TASK1_Z_TRANSPORT_POSITION_PULSES);
      break;

    case TASK1_PHASE_MOVE_PLACE_X:
      result = Task1_MoveAxisTo(GANTRY_AXIS_X, job->place_x_pulses);
      break;

    case TASK1_PHASE_MOVE_PLACE_Y:
      result = Task1_MoveAxisTo(GANTRY_AXIS_Y, job->place_y_pulses);
      break;

    case TASK1_PHASE_SERVO_PLACE:
      servo_settle_ms = Task1_ServoSettleMs(
          BSP_Servo_GetTargetAngle(), job->servo_place_angle_deg);
      if (BSP_Servo_SetAngle(job->servo_place_angle_deg) != BSP_SERVO_OK)
      {
        Task1_EnterError(TASK1_ERROR_SERVO, "SERVO_PLACE");
        return;
      }
      Debug_UART1_Printf("SERVO_PLACE,job=%u,angle=%u,wait_ms=%lu\r\n",
                         (unsigned int)task1_active_job,
                         (unsigned int)job->servo_place_angle_deg,
                         (unsigned long)servo_settle_ms);
      Task1_BeginWait(servo_settle_ms);
      Task1_AdvanceExecutePhase();
      return;

    case TASK1_PHASE_SERVO_PLACE_WAIT:
      if (Task1_IsWaitComplete())
      {
        Task1_AdvanceExecutePhase();
      }
      return;

    case TASK1_PHASE_Z_PLACE_DOWN:
      result = Task1_MoveZTo(TASK1_Z_PLACE_POSITION_PULSES);
      break;

    case TASK1_PHASE_MAGNET_OFF:
      BSP_Magnet_Off();
      Debug_UART1_Printf("MAGNET_OFF,job=%u\r\n",
                         (unsigned int)task1_active_job);
      Task1_BeginWait(TASK1_MAGNET_RELEASE_SETTLE_MS);
      Task1_AdvanceExecutePhase();
      return;

    case TASK1_PHASE_MAGNET_OFF_WAIT:
      if (Task1_IsWaitComplete())
      {
        Task1_AdvanceExecutePhase();
      }
      return;

    case TASK1_PHASE_Z_RETURN_BASE:
      result = Task1_MoveZTo(TASK1_Z_BASE_POSITION_PULSES);
      break;

    case TASK1_PHASE_JOB_DONE:
      Debug_UART1_Printf("JOB_DONE,plan=%u,job=%u\r\n",
                         (unsigned int)task1_active_plan.plan_id,
                         (unsigned int)task1_active_job);
      ++task1_active_job;
      task1_execute_phase = TASK1_PHASE_MOVE_PICK_X;
      Task1_TouchDisplay();
      if (task1_active_job >= task1_active_plan.info.count)
      {
        BSP_Magnet_Off();
        (void)BSP_Servo_Stop();
        task1_state = TASK1_STATE_HOME_FINISH_X;
      }
      return;

    default:
      Task1_EnterError(TASK1_ERROR_MOTION, "PHASE");
      return;
  }

  if (result == TASK1_MOTION_ERROR)
  {
    Task1_EnterError(
        ((task1_execute_phase == TASK1_PHASE_Z_PICK_DOWN) ||
         (task1_execute_phase == TASK1_PHASE_Z_PICK_UP) ||
         (task1_execute_phase == TASK1_PHASE_Z_PLACE_DOWN) ||
         (task1_execute_phase == TASK1_PHASE_Z_RETURN_BASE)) ?
            TASK1_ERROR_Z : TASK1_ERROR_MOTION,
        "MOVE");
  }
  else if (result == TASK1_MOTION_COMPLETE)
  {
    Task1_AdvanceExecutePhase();
  }
}

static void Task1_CheckAssemblyTimeout(void)
{
  if ((task1_staging_plan.plan_id != 0U) &&
      (task1_staging_plan.ready == 0U) &&
      ((HAL_GetTick() - task1_staging_plan.started_tick) >=
       TASK1_PLAN_ASSEMBLY_TIMEOUT_MS))
  {
    Task1_RecordReceiveError(TASK1_ERROR_PLAN_TIMEOUT, "TIMEOUT");
  }
}

void Task1_Init(void)
{
  Task1_ClearPlan(&task1_staging_plan);
  Task1_ClearPlan(&task1_active_plan);
  task1_state = TASK1_STATE_IDLE;
  task1_last_error = TASK1_ERROR_NONE;
  task1_active_job = 0U;
  task1_execute_phase = 0U;
  task1_home_pulses = 0U;
  task1_wait_deadline = 0U;
  task1_display_revision = 1U;

}

bool Task1_Start(void)
{
  if (Task1_IsActive())
  {
    return false;
  }

  BSP_Alarm_Off();
  BSP_Magnet_Off();
  if (BSP_Servo_IsInitialized())
  {
    (void)BSP_Servo_Stop();
  }
  GantryAxis_StopAll();
  GantryAxis_SetZMaxDescentPulses(TASK1_Z_MAX_POSITION_PULSES);
  if ((GantryAxis_SetZSpeed(TASK1_Z_PULSE_HZ) != GANTRY_AXIS_OK) ||
      !GantryAxis_IsZReferenced())
  {
    Task1_EnterError(TASK1_ERROR_Z, "Z_REFERENCE");
    return false;
  }
  Task1_ClearPlan(&task1_active_plan);
  task1_active_job = 0U;
  task1_execute_phase = 0U;
  task1_home_pulses = 0U;
  task1_wait_deadline = 0U;
  task1_last_error = TASK1_ERROR_NONE;
  task1_state = TASK1_STATE_Z_BASE_START;
  Task1_TouchDisplay();
  Debug_UART1_Printf("TASK1_START,Z_POS=%lu,Z_BASE=%u\r\n",
                     (unsigned long)GantryAxis_GetZPositionPulses(),
                     (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES);
  return true;
}

void Task1_Abort(void)
{
  GantryAxis_CancelHome(GANTRY_AXIS_X);
  GantryAxis_CancelHome(GANTRY_AXIS_Y);
  GantryAxis_StopAll();
  BSP_Magnet_Off();
  if (BSP_Servo_IsInitialized())
  {
    (void)BSP_Servo_Stop();
  }
  Task1_ClearPlan(&task1_staging_plan);
  Task1_ClearPlan(&task1_active_plan);
  task1_active_job = 0U;
  task1_execute_phase = 0U;
  task1_home_pulses = 0U;
  task1_wait_deadline = 0U;
  task1_last_error = TASK1_ERROR_STOP;
  task1_state = TASK1_STATE_ABORTED;
  BSP_Alarm_On();
  Task1_TouchDisplay();
  Debug_UART1_Printf("TASK1_ABORT\r\n");
}

void Task1_Process(void)
{
  Task1MotionResult_t result;

  Task1_CheckAssemblyTimeout();

  switch (task1_state)
  {
    case TASK1_STATE_Z_BASE_START:
      result = Task1_MoveZTo(TASK1_Z_BASE_POSITION_PULSES);
      if (result == TASK1_MOTION_ERROR)
      {
        Task1_EnterError(TASK1_ERROR_Z, "START_Z_BASE");
      }
      else if (result == TASK1_MOTION_COMPLETE)
      {
        task1_state = TASK1_STATE_HOME_START_X;
        Task1_TouchDisplay();
      }
      break;

    case TASK1_STATE_HOME_START_X:
      if (Task1_BeginHome(GANTRY_AXIS_X))
      {
        task1_state = TASK1_STATE_HOME_X;
      }
      break;

    case TASK1_STATE_HOME_X:
      result = Task1_ProcessHome(GANTRY_AXIS_X);
      if (result == TASK1_MOTION_ERROR)
      {
        Task1_EnterError(TASK1_ERROR_HOME_X, "HOME_X");
      }
      else if (result == TASK1_MOTION_COMPLETE)
      {
        task1_state = TASK1_STATE_HOME_START_Y;
        Task1_TouchDisplay();
      }
      break;

    case TASK1_STATE_HOME_START_Y:
      if (Task1_BeginHome(GANTRY_AXIS_Y))
      {
        task1_state = TASK1_STATE_HOME_Y;
      }
      break;

    case TASK1_STATE_HOME_Y:
      result = Task1_ProcessHome(GANTRY_AXIS_Y);
      if (result == TASK1_MOTION_ERROR)
      {
        Task1_EnterError(TASK1_ERROR_HOME_Y, "HOME_Y");
      }
      else if (result == TASK1_MOTION_COMPLETE)
      {
        if (task1_staging_plan.ready != 0U)
        {
          Task1_ActivateStagingPlan();
        }
        else
        {
          task1_state = TASK1_STATE_WAIT_PLAN;
          Task1_TouchDisplay();
        }
      }
      break;

    case TASK1_STATE_WAIT_PLAN:
      if (task1_staging_plan.ready != 0U)
      {
        Task1_ActivateStagingPlan();
      }
      break;

    case TASK1_STATE_EXECUTE:
      Task1_ProcessExecute();
      break;

    case TASK1_STATE_HOME_FINISH_X:
      if (task1_execute_phase == 0U)
      {
        if (!Task1_BeginHome(GANTRY_AXIS_X))
        {
          break;
        }
        task1_execute_phase = 1U;
      }
      result = Task1_ProcessHome(GANTRY_AXIS_X);
      if (result == TASK1_MOTION_ERROR)
      {
        Task1_EnterError(TASK1_ERROR_HOME_X, "FINISH_HOME_X");
      }
      else if (result == TASK1_MOTION_COMPLETE)
      {
        task1_state = TASK1_STATE_HOME_FINISH_Y;
        task1_execute_phase = 0U;
        Task1_TouchDisplay();
      }
      break;

    case TASK1_STATE_HOME_FINISH_Y:
      if (task1_execute_phase == 0U)
      {
        if (!Task1_BeginHome(GANTRY_AXIS_Y))
        {
          break;
        }
        task1_execute_phase = 1U;
      }
      result = Task1_ProcessHome(GANTRY_AXIS_Y);
      if (result == TASK1_MOTION_ERROR)
      {
        Task1_EnterError(TASK1_ERROR_HOME_Y, "FINISH_HOME_Y");
      }
      else if (result == TASK1_MOTION_COMPLETE)
      {
        BSP_Magnet_Off();
        if (BSP_Servo_IsInitialized())
        {
          (void)BSP_Servo_Stop();
        }
        Task1_ClearPlan(&task1_active_plan);
        Task1_ClearPlan(&task1_staging_plan);
        task1_active_job = 0U;
        task1_execute_phase = 0U;
        task1_state = TASK1_STATE_COMPLETE;
        BSP_Alarm_On();
        Task1_TouchDisplay();
        Debug_UART1_Printf("TASK1_COMPLETE,X=0,Y=0,Z=%lu\r\n",
                           (unsigned long)
                               GantryAxis_GetZPositionPulses());
      }
      break;

    case TASK1_STATE_IDLE:
    case TASK1_STATE_COMPLETE:
    case TASK1_STATE_ABORTED:
    case TASK1_STATE_ERROR:
    default:
      break;
  }
}

Task1State_t Task1_GetState(void)
{
  return task1_state;
}

Task1Error_t Task1_GetLastError(void)
{
  return task1_last_error;
}

bool Task1_IsActive(void)
{
  return (task1_state == TASK1_STATE_Z_BASE_START) ||
         (task1_state == TASK1_STATE_HOME_START_X) ||
         (task1_state == TASK1_STATE_HOME_X) ||
         (task1_state == TASK1_STATE_HOME_START_Y) ||
         (task1_state == TASK1_STATE_HOME_Y) ||
         (task1_state == TASK1_STATE_WAIT_PLAN) ||
         (task1_state == TASK1_STATE_EXECUTE) ||
         (task1_state == TASK1_STATE_HOME_FINISH_X) ||
         (task1_state == TASK1_STATE_HOME_FINISH_Y);
}

bool Task1_HasReadyPlan(void)
{
  return (task1_staging_plan.ready != 0U);
}

bool Task1_IsPlanReceiveComplete(void)
{
  return (task1_staging_plan.ready != 0U) ||
         (task1_active_plan.plan_id != 0U);
}

uint16_t Task1_GetPlanId(void)
{
  return (task1_active_plan.plan_id != 0U) ?
             task1_active_plan.plan_id : task1_staging_plan.plan_id;
}

uint8_t Task1_GetModeId(void)
{
  return (task1_active_plan.plan_id != 0U) ?
             task1_active_plan.info.mode_id :
             task1_staging_plan.info.mode_id;
}

uint8_t Task1_GetJobCount(void)
{
  return (task1_active_plan.plan_id != 0U) ?
             task1_active_plan.info.count :
             task1_staging_plan.info.count;
}

uint8_t Task1_GetReceivedJobCount(void)
{
  uint8_t mask;
  uint8_t count = 0U;

  if (task1_active_plan.plan_id != 0U)
  {
    return task1_active_plan.info.count;
  }

  mask = task1_staging_plan.received_mask;
  while (mask != 0U)
  {
    count = (uint8_t)(count + (mask & 1U));
    mask >>= 1;
  }
  return count;
}

uint8_t Task1_GetActiveJob(void)
{
  return task1_active_job;
}

uint32_t Task1_GetDisplayRevision(void)
{
  return task1_display_revision;
}
