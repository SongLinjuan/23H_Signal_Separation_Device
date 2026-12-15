#include "adc.h"
#include "delay.h"

#define ADC_SAMPLE_TIME ADC_SAMPLETIME_56CYCLES

ADC_HandleTypeDef ADC1_Handler;
ADC_HandleTypeDef ADC2_Handler;
ADC_HandleTypeDef ADC3_Handler;

DMA_HandleTypeDef ADC1_DMA_Handler;
DMA_HandleTypeDef ADC2_DMA_Handler;
DMA_HandleTypeDef ADC3_DMA_Handler;

static void ADC_Common_Init(ADC_HandleTypeDef *hadc, ADC_TypeDef *instance)
{
    hadc->Instance = instance;
    hadc->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc->Init.Resolution = ADC_RESOLUTION_12B;
    hadc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc->Init.ScanConvMode = DISABLE;
    hadc->Init.EOCSelection = DISABLE;
    hadc->Init.ContinuousConvMode = DISABLE;
    hadc->Init.NbrOfConversion = 1;
    hadc->Init.DiscontinuousConvMode = DISABLE;
    hadc->Init.NbrOfDiscConversion = 0;
    hadc->Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
    hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc->Init.DMAContinuousRequests = ENABLE;
    HAL_ADC_Init(hadc);
}

static void ADC_Config_Channel(ADC_HandleTypeDef *hadc, u32 channel)
{
    ADC_ChannelConfTypeDef chan;

    chan.Channel = channel;
    chan.Rank = 1;
    chan.SamplingTime = ADC_SAMPLE_TIME;
    chan.Offset = 0;
    HAL_ADC_ConfigChannel(hadc, &chan);
}

void MY_ADC_Init(void)
{
    ADC_Common_Init(&ADC1_Handler, ADC1);
    ADC_Common_Init(&ADC2_Handler, ADC2);
    ADC_Common_Init(&ADC3_Handler, ADC3);

    /* ADC1: PA5/C, ADC2: PA7/A feedback, ADC3: PA3/B feedback. */
    ADC_Config_Channel(&ADC1_Handler, ADC_CHANNEL_5);
    ADC_Config_Channel(&ADC2_Handler, ADC_CHANNEL_7);
    ADC_Config_Channel(&ADC3_Handler, ADC_CHANNEL_3);
}

void ADC_Start_DMA_Triple(u16 *adc1_data, u16 *adc2_data, u16 *adc3_data, u16 len)
{
    HAL_ADC_Stop_DMA(&ADC1_Handler);
    HAL_ADC_Stop_DMA(&ADC2_Handler);
    HAL_ADC_Stop_DMA(&ADC3_Handler);

    ADC_Config_Channel(&ADC1_Handler, ADC_CHANNEL_5);
    ADC_Config_Channel(&ADC2_Handler, ADC_CHANNEL_7);
    ADC_Config_Channel(&ADC3_Handler, ADC_CHANNEL_3);

    HAL_ADC_Start_DMA(&ADC1_Handler, (u32 *)adc1_data, len);
    HAL_ADC_Start_DMA(&ADC2_Handler, (u32 *)adc2_data, len);
    HAL_ADC_Start_DMA(&ADC3_Handler, (u32 *)adc3_data, len);
}

void ADC1_Start_DMA_Dual(u16 *pData, u16 frames)
{
    (void)pData;
    (void)frames;
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef gpio_init;

    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio_init.Mode = GPIO_MODE_ANALOG;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;

    if (hadc->Instance == ADC1)
    {
        __HAL_RCC_ADC1_CLK_ENABLE();

        gpio_init.Pin = GPIO_PIN_5;
        HAL_GPIO_Init(GPIOA, &gpio_init);

        ADC1_DMA_Handler.Instance = DMA2_Stream4;
        ADC1_DMA_Handler.Init.Channel = DMA_CHANNEL_0;
        ADC1_DMA_Handler.Init.Direction = DMA_PERIPH_TO_MEMORY;
        ADC1_DMA_Handler.Init.PeriphInc = DMA_PINC_DISABLE;
        ADC1_DMA_Handler.Init.MemInc = DMA_MINC_ENABLE;
        ADC1_DMA_Handler.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        ADC1_DMA_Handler.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        ADC1_DMA_Handler.Init.Mode = DMA_NORMAL;
        ADC1_DMA_Handler.Init.Priority = DMA_PRIORITY_HIGH;
        ADC1_DMA_Handler.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&ADC1_DMA_Handler);
        __HAL_LINKDMA(hadc, DMA_Handle, ADC1_DMA_Handler);

        HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
    }
    else if (hadc->Instance == ADC2)
    {
        __HAL_RCC_ADC2_CLK_ENABLE();

        gpio_init.Pin = GPIO_PIN_7;
        HAL_GPIO_Init(GPIOA, &gpio_init);

        ADC2_DMA_Handler.Instance = DMA2_Stream2;
        ADC2_DMA_Handler.Init.Channel = DMA_CHANNEL_1;
        ADC2_DMA_Handler.Init.Direction = DMA_PERIPH_TO_MEMORY;
        ADC2_DMA_Handler.Init.PeriphInc = DMA_PINC_DISABLE;
        ADC2_DMA_Handler.Init.MemInc = DMA_MINC_ENABLE;
        ADC2_DMA_Handler.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        ADC2_DMA_Handler.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        ADC2_DMA_Handler.Init.Mode = DMA_NORMAL;
        ADC2_DMA_Handler.Init.Priority = DMA_PRIORITY_HIGH;
        ADC2_DMA_Handler.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&ADC2_DMA_Handler);
        __HAL_LINKDMA(hadc, DMA_Handle, ADC2_DMA_Handler);

        HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    }
    else if (hadc->Instance == ADC3)
    {
        __HAL_RCC_ADC3_CLK_ENABLE();

        gpio_init.Pin = GPIO_PIN_3;
        HAL_GPIO_Init(GPIOA, &gpio_init);

        ADC3_DMA_Handler.Instance = DMA2_Stream1;
        ADC3_DMA_Handler.Init.Channel = DMA_CHANNEL_2;
        ADC3_DMA_Handler.Init.Direction = DMA_PERIPH_TO_MEMORY;
        ADC3_DMA_Handler.Init.PeriphInc = DMA_PINC_DISABLE;
        ADC3_DMA_Handler.Init.MemInc = DMA_MINC_ENABLE;
        ADC3_DMA_Handler.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        ADC3_DMA_Handler.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
        ADC3_DMA_Handler.Init.Mode = DMA_NORMAL;
        ADC3_DMA_Handler.Init.Priority = DMA_PRIORITY_HIGH;
        ADC3_DMA_Handler.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&ADC3_DMA_Handler);
        __HAL_LINKDMA(hadc, DMA_Handle, ADC3_DMA_Handler);

        HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    }
}

u16 Get_Adc(u32 ch)
{
    ADC_Config_Channel(&ADC1_Handler, ch);
    HAL_ADC_Start(&ADC1_Handler);
    HAL_ADC_PollForConversion(&ADC1_Handler, 10);
    return (u16)HAL_ADC_GetValue(&ADC1_Handler);
}

u16 Get_Adc_Average(u32 ch, u8 times)
{
    u32 temp_val = 0;
    u8 t;

    for (t = 0; t < times; t++)
    {
        temp_val += Get_Adc(ch);
        delay_ms(5);
    }

    return temp_val / times;
}

void ADC1_Start_DMA(u16 *pData, u16 len)
{
    HAL_ADC_Start_DMA(&ADC1_Handler, (u32 *)pData, len);
}
