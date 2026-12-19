#include "bsp_timer.h"
#include "stm32f10x.h"

static volatile uint32_t milliseconds;

void SysTick_Handler(void);

bool Timer_Init(void)
{
    SystemCoreClockUpdate();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return SysTick_Config(SystemCoreClock / 1000u) == 0;
}

void SysTick_Handler(void)
{
    ++milliseconds;
}

uint32_t Timer_Now(void)
{
    return milliseconds;
}

uint32_t Timer_Pclk(bool apb2)
{
    uint32_t prescaler = (RCC->CFGR >> (apb2 ? 11 : 8)) & 7u;
    return SystemCoreClock >> (prescaler < 4u ? 0u : prescaler - 3u);
}

void Timer_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000u) * us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        __NOP();
    }
}
