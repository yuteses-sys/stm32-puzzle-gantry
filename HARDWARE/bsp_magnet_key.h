#ifndef BSP_MAGNET_KEY_H
#define BSP_MAGNET_KEY_H

#include <stdbool.h>
#include <stdint.h>

/* 按键采用上拉输入，按下为低电平。 */
#define BSP_KEY_DEBOUNCE_TIME_MS 20U
#define BSP_KEY_LONG_PRESS_TIME_MS 800U

typedef enum
{
  BSP_KEY_EVENT_NONE = 0U,
  BSP_KEY_EVENT_SHORT_PRESS,
  BSP_KEY_EVENT_LONG_PRESS
} BSP_KeyEvent_t;

/* 初始化电磁铁为关闭状态，并初始化按键检测状态。 */
void BSP_MagnetKey_Init(void);

/* 电磁铁控制接口。enabled 为 true 时吸合，为 false 时释放。 */
void BSP_Magnet_Set(bool enabled);
void BSP_Magnet_On(void);
void BSP_Magnet_Off(void);
bool BSP_Magnet_IsOn(void);

/* 声光报警接口：LED 与有源蜂鸣器同步控制。 */
void BSP_Alarm_Init(void);
void BSP_Alarm_On(void);
void BSP_Alarm_Off(void);
bool BSP_Alarm_IsOn(void);

/*
 * 需在主循环中周期调用。按键释放后产生一次短按或长按事件。
 * 通过 BSP_Key_GetEvent() 读取事件；读取后事件会被清除。
 */
void BSP_Key_Process(void);
BSP_KeyEvent_t BSP_Key_GetEvent(void);

#endif /* BSP_MAGNET_KEY_H */

