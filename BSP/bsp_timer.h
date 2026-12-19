#ifndef BSP_TIMER_H
#define BSP_TIMER_H

#include <stdbool.h>
#include <stdint.h>

bool Timer_Init(void);
uint32_t Timer_Now(void);
uint32_t Timer_Pclk(bool apb2);
void Timer_DelayUs(uint32_t us);

#endif
