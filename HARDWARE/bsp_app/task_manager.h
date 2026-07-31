#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include "bsp_magnet_key.h"
#include "k230_uart.h"

#include <stdint.h>

#define TASK_MANAGER_SLOT_COUNT 3U

void TaskManager_Init(void);
void TaskManager_Process(void);
void TaskManager_HandleKeyEvent(BSP_KeyEvent_t event);
void TaskManager_HandleK230Frame(const K230_UART_Frame_t *frame);
void TaskManager_RequestStop(void);
void TaskManager_RequestDisplayRefresh(void);
uint8_t TaskManager_GetSelectedTask(void);

#endif /* TASK_MANAGER_H */
