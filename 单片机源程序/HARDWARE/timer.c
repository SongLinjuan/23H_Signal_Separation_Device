#include "timer.h"

TIM_HandleTypeDef TIM3_Handler;

void TIM3_SampleClock_Init(u16 arr, u16 psc)
{
    TIM_MasterConfigTypeDef master_config;

    TIM3_Handler.Instance = TIM3;
    TIM3_Handler.Init.Prescaler = psc;
    TIM3_Handler.Init.CounterMode = TIM_COUNTERMODE_UP;
    TIM3_Handler.Init.Period = arr;
    TIM3_Handler.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&TIM3_Handler);

    master_config.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master_config.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&TIM3_Handler, &master_config);

    HAL_TIM_Base_Stop(&TIM3_Handler);
}

void TIM3_SampleClock_Start(void)
{
    HAL_TIM_Base_Start(&TIM3_Handler);
}

void TIM3_SampleClock_Stop(void)
{
    HAL_TIM_Base_Stop(&TIM3_Handler);
}

void TIM3_SampleClock_Restart(void)
{
    HAL_TIM_Base_Stop(&TIM3_Handler);
    __HAL_TIM_SET_COUNTER(&TIM3_Handler, 0);
    HAL_TIM_Base_Start(&TIM3_Handler);
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();
    }
}
