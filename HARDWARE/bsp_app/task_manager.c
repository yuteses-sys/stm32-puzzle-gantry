#include "task_manager.h"

#include "bsp_oled.h"
#include "gantry_axis.h"
#include "task1.h"
#include "usart.h"

#include <stdio.h>

static uint8_t task_manager_selected_task;
static uint32_t task_manager_last_revision;
static uint8_t task_manager_force_display;

static const char *TaskManager_StateText(Task1State_t state)
{
  switch (state)
  {
    case TASK1_STATE_IDLE:
      return "READY";
    case TASK1_STATE_Z_BASE_START:
      return "Z BASE START";
    case TASK1_STATE_HOME_START_X:
    case TASK1_STATE_HOME_X:
      return "HOME X";
    case TASK1_STATE_HOME_START_Y:
    case TASK1_STATE_HOME_Y:
      return "HOME Y";
    case TASK1_STATE_WAIT_PLAN:
      return "WAIT PLAN";
    case TASK1_STATE_EXECUTE:
      return "PICK PLACE";
    case TASK1_STATE_HOME_FINISH_X:
      return "RETURN X";
    case TASK1_STATE_HOME_FINISH_Y:
      return "RETURN Y";
    case TASK1_STATE_COMPLETE:
      return "COMPLETE";
    case TASK1_STATE_ABORTED:
      return "ABORTED";
    case TASK1_STATE_ERROR:
      return "ERROR";
    default:
      return "UNKNOWN";
  }
}

static void TaskManager_UpdateDisplay(void)
{
  char line[24];
  uint32_t z_position;
  uint32_t z_height;

  BSP_OLED_ClearBuffer();
  (void)snprintf(line, sizeof(line), "TASK:%u/%u",
                 (unsigned int)task_manager_selected_task,
                 (unsigned int)TASK_MANAGER_SLOT_COUNT);
  BSP_OLED_ShowString(0U, 0U, line, 1U);

  if (task_manager_selected_task != 1U)
  {
    BSP_OLED_ShowString(0U, 16U, "NOT IMPLEMENTED", 1U);
    BSP_OLED_ShowString(0U, 32U, "SHORT:SELECT", 1U);
    BSP_OLED_ShowString(0U, 48U, "LONG:NO ACTION", 1U);
    BSP_OLED_Refresh();
    return;
  }

  BSP_OLED_ShowString(0U, 16U,
                      TaskManager_StateText(Task1_GetState()), 1U);
  if (Task1_IsPlanReceiveComplete())
  {
    (void)snprintf(line, sizeof(line), "RX:COMPLETE M:%u",
                   (unsigned int)Task1_GetModeId());
  }
  else if (Task1_GetPlanId() != 0U)
  {
    (void)snprintf(line, sizeof(line), "RX:%u/%u PLAN:%u",
                   (unsigned int)Task1_GetReceivedJobCount(),
                   (unsigned int)Task1_GetJobCount(),
                   (unsigned int)Task1_GetPlanId());
  }
  else if (Task1_GetLastError() != TASK1_ERROR_NONE)
  {
    (void)snprintf(line, sizeof(line), "RX:ERROR %u",
                   (unsigned int)Task1_GetLastError());
  }
  else
  {
    (void)snprintf(line, sizeof(line), "RX:WAIT");
  }
  BSP_OLED_ShowString(0U, 32U, line, 1U);

  z_position = GantryAxis_GetZPositionPulses();
  z_height = (z_position <= TASK1_Z_TRANSPORT_HEIGHT_PULSES) ?
                 (TASK1_Z_TRANSPORT_HEIGHT_PULSES - z_position) : 0U;
  (void)snprintf(line, sizeof(line), "J:%u Z:%lu M:%u",
                 (unsigned int)Task1_GetActiveJob(),
                 (unsigned long)z_height,
                 BSP_Magnet_IsOn() ? 1U : 0U);
  BSP_OLED_ShowString(0U, 48U, line, 1U);
  BSP_OLED_Refresh();
}

void TaskManager_Init(void)
{
  task_manager_selected_task = 1U;
  task_manager_last_revision = 0U;
  task_manager_force_display = 1U;
  Task1_Init();
  Debug_UART1_Printf("TASK_MANAGER,READY,SLOTS=3,SELECTED=1\r\n");
  TaskManager_UpdateDisplay();
  task_manager_last_revision = Task1_GetDisplayRevision();
  task_manager_force_display = 0U;
}

void TaskManager_HandleKeyEvent(BSP_KeyEvent_t event)
{
  if (event == BSP_KEY_EVENT_NONE)
  {
    return;
  }

  if (event == BSP_KEY_EVENT_SHORT_PRESS)
  {
    if (Task1_IsActive())
    {
      Debug_UART1_Printf("KEY_SHORT,IGNORED,RUNNING\r\n");
      return;
    }

    BSP_Alarm_Off();
    task_manager_selected_task =
        (uint8_t)((task_manager_selected_task %
                   TASK_MANAGER_SLOT_COUNT) + 1U);
    task_manager_force_display = 1U;
    Debug_UART1_Printf("TASK_SELECT,%u\r\n",
                       (unsigned int)task_manager_selected_task);
    return;
  }

  if (event != BSP_KEY_EVENT_LONG_PRESS)
  {
    return;
  }

  if (Task1_IsActive())
  {
    Task1_Abort();
    task_manager_force_display = 1U;
    return;
  }

  if (task_manager_selected_task == 1U)
  {
    if (!Task1_Start())
    {
      Debug_UART1_Printf("TASK1_START,REJECTED\r\n");
    }
  }
  else
  {
    BSP_Alarm_Off();
    Debug_UART1_Printf("TASK%u,NOT_IMPLEMENTED\r\n",
                       (unsigned int)task_manager_selected_task);
  }
  task_manager_force_display = 1U;
}

void TaskManager_RequestStop(void)
{
  Task1_Abort();
  task_manager_force_display = 1U;
}

void TaskManager_RequestDisplayRefresh(void)
{
  task_manager_force_display = 1U;
}

void TaskManager_HandleK230Frame(const K230_UART_Frame_t *frame)
{
  if (frame == NULL)
  {
    return;
  }

  if ((frame->type == K230_UART_MSG_STOP) ||
      (frame->type == K230_UART_MSG_REPLAN) ||
      (frame->type == K230_UART_MSG_VISION_INVALID))
  {
    Debug_UART1_Printf("K230_STOP,type=%u\r\n",
                       (unsigned int)frame->type);
    TaskManager_RequestStop();
    return;
  }

  Task1_HandleK230Frame(frame);
}

void TaskManager_Process(void)
{
  uint32_t revision;

  Task1_Process();
  revision = Task1_GetDisplayRevision();
  if (task_manager_force_display ||
      (revision != task_manager_last_revision))
  {
    TaskManager_UpdateDisplay();
    task_manager_last_revision = revision;
    task_manager_force_display = 0U;
  }
}

uint8_t TaskManager_GetSelectedTask(void)
{
  return task_manager_selected_task;
}
