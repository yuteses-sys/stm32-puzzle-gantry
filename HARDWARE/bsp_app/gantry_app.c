#include "gantry_app.h"

#include "bsp_magnet_key.h"
#include "bsp_oled.h"
#include "gantry_axis.h"
#include "bsp_servo.h"
#include "k230_uart.h"
#include "task1.h"
#include "task_manager.h"
#include "uart1.h"
#include "usart.h"

#define APP_AXIS_PULSE_HZ 1500U
#define APP_FIRMWARE_VERSION "V4.7-T1Z130-400"

static void App_HandleK230Frame(const K230_UART_Frame_t *frame)
{
  TaskManager_HandleK230Frame(frame);
}

static void App_ProcessTextCommand(void)
{
  BSP_UART_TestCommand_t command;

  if (BSP_UART1_GetTestCommand(&command) == 0U)
  {
    return;
  }

  if (command.type == BSP_UART_TEST_COMMAND_STOP)
  {
    Debug_UART1_Printf("STOP_ACCEPTED\r\n");
    TaskManager_RequestStop();
  }
  else if (command.type == BSP_UART_TEST_COMMAND_SERVO)
  {
    BSP_ServoResult_t servo_result;

    if (Task1_IsActive())
    {
      Debug_UART1_Printf("SERVO_TEST,IGNORED,RUNNING\r\n");
      return;
    }
    if (!BSP_Servo_IsInitialized() &&
        (BSP_Servo_Init() != BSP_SERVO_OK))
    {
      Debug_UART1_Printf("SERVO_TEST,ERROR,INIT\r\n");
      return;
    }
    servo_result = BSP_Servo_SetAngle(command.servo_angle_deg);
    if (servo_result == BSP_SERVO_OK)
    {
      Debug_UART1_Printf("SERVO_TEST,ANGLE=%u\r\n",
                         (unsigned int)command.servo_angle_deg);
    }
    else
    {
      Debug_UART1_Printf("SERVO_TEST,ERROR,ANGLE=%u,CODE=%u\r\n",
                         (unsigned int)command.servo_angle_deg,
                         (unsigned int)servo_result);
    }
  }
  else if (command.type == BSP_UART_TEST_COMMAND_SERVO_OFF)
  {
    if (BSP_Servo_IsInitialized())
    {
      (void)BSP_Servo_Stop();
    }
    Debug_UART1_Printf("SERVO_TEST,OFF\r\n");
  }
  else
  {
    Debug_UART1_Printf("COMMAND_IGNORED,type=%u\r\n",
                       (unsigned int)command.type);
  }
}

GantryAppResult_t GantryApp_Init(void)
{
  BSP_Magnet_Off();
  GantryAxis_Init();
  if ((GantryAxis_SetXSpeed(APP_AXIS_PULSE_HZ) != GANTRY_AXIS_OK) ||
      (GantryAxis_SetYSpeed(APP_AXIS_PULSE_HZ) != GANTRY_AXIS_OK) ||
      (GantryAxis_SetZSpeed(APP_AXIS_PULSE_HZ) != GANTRY_AXIS_OK))
  {
    return GANTRY_APP_ERROR_AXIS_INIT;
  }

  BSP_OLED_Init();
  TaskManager_Init();

  if (K230_UART_Init(App_HandleK230Frame) != K230_UART_OK)
  {
    return GANTRY_APP_ERROR_UART_INIT;
  }
  K230_UART_SetTransport(K230_UART_TRANSPORT_UART5);
  BSP_UART_StartTextTestReceive();

  Debug_UART1_Printf("Z_STARTUP_LIFT,BEGIN,pulses=%u\r\n",
                     (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES);
  if (GantryAxis_LiftZToSafeReference(
          TASK1_Z_BASE_HEIGHT_PULSES) != GANTRY_AXIS_OK)
  {
    BSP_Magnet_Off();
    GantryAxis_StopAll();
    Debug_UART1_Printf("Z_STARTUP_LIFT,ERROR\r\n");
    return GANTRY_APP_ERROR_AXIS_INIT;
  }
  GantryAxis_SetZMaxDescentPulses(TASK1_Z_MAX_POSITION_PULSES);
  if (GantryAxis_SetZReferencedPosition(
          TASK1_Z_BASE_POSITION_PULSES) != GANTRY_AXIS_OK)
  {
    GantryAxis_StopAll();
    Debug_UART1_Printf("Z_WORK_REFERENCE,ERROR\r\n");
    return GANTRY_APP_ERROR_AXIS_INIT;
  }
  Debug_UART1_Printf("Z_STARTUP_LIFT,DONE,pulses=%u\r\n",
                     (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES);
  Debug_UART1_Printf(
      "Z_WORK_REFERENCE,BASE=%u,PICK=%u,TRANSPORT=%u,PLACE=%u\r\n",
      (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PICK_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_TRANSPORT_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PLACE_HEIGHT_PULSES);
  TaskManager_RequestDisplayRefresh();

  Debug_UART1_Printf("HELLO,STM32,GANTRY,%s\r\n",
                     APP_FIRMWARE_VERSION);
  Debug_UART1_Printf(
      "SAFE_IDLE,Z=%u,PICK=%u,TRANSPORT=%u,PLACE=%u,MAGNET=OFF\r\n",
      (unsigned int)TASK1_Z_BASE_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PICK_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_TRANSPORT_HEIGHT_PULSES,
      (unsigned int)TASK1_Z_PLACE_HEIGHT_PULSES);
  return GANTRY_APP_OK;
}

void GantryApp_Process(void)
{
  K230_UART_Process();
  BSP_Key_Process();
  TaskManager_HandleKeyEvent(BSP_Key_GetEvent());
  App_ProcessTextCommand();
  TaskManager_Process();
}
