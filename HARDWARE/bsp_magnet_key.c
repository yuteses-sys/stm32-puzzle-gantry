#include "bsp_magnet_key.h"

#include "main.h"

#define BSP_TASK_KEY_PIN GPIO_PIN_0
#define BSP_TASK_KEY_GPIO_PORT GPIOE

static GPIO_PinState bsp_key_raw_state;
static GPIO_PinState bsp_key_stable_state;
static uint32_t bsp_key_state_change_tick;
static uint32_t bsp_key_press_tick;
static BSP_KeyEvent_t bsp_key_event;
static bool bsp_key_long_press_reported;
static bool bsp_magnet_enabled;
static bool bsp_alarm_enabled;

static bool BSP_Key_IsPressed(GPIO_PinState state)
{
  return (state == GPIO_PIN_RESET);
}

void BSP_MagnetKey_Init(void)
{
  GPIO_InitTypeDef gpio_init = {0};
  GPIO_PinState key_state =
      GPIO_PIN_SET;

  gpio_init.Pin = BSP_TASK_KEY_PIN;
  gpio_init.Mode = GPIO_MODE_INPUT;
  gpio_init.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BSP_TASK_KEY_GPIO_PORT, &gpio_init);
  key_state = HAL_GPIO_ReadPin(BSP_TASK_KEY_GPIO_PORT,
                              BSP_TASK_KEY_PIN);

  BSP_Magnet_Off();
  bsp_key_raw_state = key_state;
  bsp_key_stable_state = key_state;
  bsp_key_state_change_tick = HAL_GetTick();
  bsp_key_press_tick = HAL_GetTick();
  bsp_key_event = BSP_KEY_EVENT_NONE;
  bsp_key_long_press_reported = false;
}

void BSP_Magnet_Set(bool enabled)
{
  HAL_GPIO_WritePin(Magnet_GPIO_Port, Magnet_Pin,
                    enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
  bsp_magnet_enabled = enabled;
}

void BSP_Magnet_On(void)
{
  BSP_Magnet_Set(true);
}

void BSP_Magnet_Off(void)
{
  BSP_Magnet_Set(false);
}

bool BSP_Magnet_IsOn(void)
{
  return bsp_magnet_enabled;
}

void BSP_Alarm_Init(void)
{
  BSP_Alarm_Off();
}

void BSP_Alarm_On(void)
{
  /* PE8 LED is active-low on the current controller board. */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
  bsp_alarm_enabled = true;
}

void BSP_Alarm_Off(void)
{
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_RESET);
  bsp_alarm_enabled = false;
}

bool BSP_Alarm_IsOn(void)
{
  return bsp_alarm_enabled;
}

void BSP_Key_Process(void)
{
  GPIO_PinState key_state =
      HAL_GPIO_ReadPin(BSP_TASK_KEY_GPIO_PORT,
                       BSP_TASK_KEY_PIN);
  uint32_t now = HAL_GetTick();

  if (key_state != bsp_key_raw_state)
  {
    bsp_key_raw_state = key_state;
    bsp_key_state_change_tick = now;
  }

  if ((key_state != bsp_key_stable_state) &&
      ((now - bsp_key_state_change_tick) >= BSP_KEY_DEBOUNCE_TIME_MS))
  {
    bsp_key_stable_state = key_state;
    if (BSP_Key_IsPressed(bsp_key_stable_state))
    {
      bsp_key_press_tick = now;
      bsp_key_long_press_reported = false;
    }
    else if (!bsp_key_long_press_reported)
    {
      bsp_key_event = BSP_KEY_EVENT_SHORT_PRESS;
    }
  }

  if (BSP_Key_IsPressed(bsp_key_stable_state) &&
      !bsp_key_long_press_reported &&
      ((now - bsp_key_press_tick) >= BSP_KEY_LONG_PRESS_TIME_MS))
  {
    bsp_key_event = BSP_KEY_EVENT_LONG_PRESS;
    bsp_key_long_press_reported = true;
  }
}

BSP_KeyEvent_t BSP_Key_GetEvent(void)
{
  BSP_KeyEvent_t event = bsp_key_event;

  bsp_key_event = BSP_KEY_EVENT_NONE;
  return event;
}
