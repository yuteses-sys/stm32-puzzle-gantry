#include "bsp_delay.h"

void BSP_Delay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void BSP_Delay_us(uint32_t delay_us)
{
    const uint32_t cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    const uint32_t start_cycles = DWT->CYCCNT;
    const uint32_t delay_cycles = delay_us * cycles_per_us;

    while ((uint32_t)(DWT->CYCCNT - start_cycles) < delay_cycles)
    {
    }
}
