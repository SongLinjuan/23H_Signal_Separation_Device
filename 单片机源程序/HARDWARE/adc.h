#ifndef __ADC_H
#define __ADC_H

#include "sys.h"

extern ADC_HandleTypeDef ADC1_Handler;
extern ADC_HandleTypeDef ADC2_Handler;
extern ADC_HandleTypeDef ADC3_Handler;

void MY_ADC_Init(void);
u16 Get_Adc(u32 ch);
u16 Get_Adc_Average(u32 ch, u8 times);
void ADC1_Start_DMA(u16 *pData, u16 len);
void ADC1_Start_DMA_Dual(u16 *pData, u16 frames);
void ADC_Start_DMA_Triple(u16 *adc1_data, u16 *adc2_data, u16 *adc3_data, u16 len);

#endif
