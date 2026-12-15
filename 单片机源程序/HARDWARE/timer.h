#ifndef __TIMER_H
#define __TIMER_H

#include "sys.h"

#define SAMPLE_TIMER_CLK_HZ 84000000.0f
#define SAMPLE_TIMER_PSC    0
#define SAMPLE_TIMER_ARR    327
#define SAMPLE_RATE_HZ      (SAMPLE_TIMER_CLK_HZ / ((SAMPLE_TIMER_PSC) + 1.0f) / ((SAMPLE_TIMER_ARR) + 1.0f))

extern TIM_HandleTypeDef TIM3_Handler;

void TIM3_SampleClock_Init(u16 arr, u16 psc);
void TIM3_SampleClock_Start(void);
void TIM3_SampleClock_Stop(void);
void TIM3_SampleClock_Restart(void);

#endif
