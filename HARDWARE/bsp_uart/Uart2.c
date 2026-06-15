#include "Uart2.h"
#include "main.h"
#include "usart.h"

void Uart2_CheckReset(uint8_t ch)
{
    static const char cmd[] = "reset";
    static uint8_t index = 0;

    if (ch == (uint8_t)cmd[index])
    {
        index++;
        if (index >= 5U)
        {
            index = 0;
            NVIC_SystemReset();
        }
    }
    else
    {
        index = (ch == (uint8_t)'r') ? 1U : 0U;
    }
}
