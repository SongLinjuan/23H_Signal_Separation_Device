#include "sample.h"
#include "adc.h"
#include "timer.h"

volatile u8 sample_ready = 0;
volatile u8 sample_done_mask = 0;

u16 adc_buf[FFT_LENGTH];      /* ADC1 PA5: mixed/input signal C */
u16 adc_fb1_buf[FFT_LENGTH];  /* ADC2 PA7: DDS1/A' feedback */
u16 adc_fb2_buf[FFT_LENGTH];  /* ADC3 PA3: DDS2/B' feedback */

void sample_init(void)
{
    sample_ready = 0;
    sample_done_mask = 0;
}

void sample_start_frame(void)
{
    sample_ready = 0;
    sample_done_mask = 0;

    TIM3_SampleClock_Stop();
    ADC_Start_DMA_Triple(adc_buf, adc_fb1_buf, adc_fb2_buf, FFT_LENGTH);
    TIM3_SampleClock_Restart();
}

void sample_mark_adc_done(u8 adc_index)
{
    if (adc_index < 3)
    {
        sample_done_mask |= (u8)(1U << adc_index);
    }

    if ((sample_done_mask & 0x07U) == 0x07U)
    {
        TIM3_SampleClock_Stop();
        sample_ready = 1;
    }
}

void sample_split_dual_frame(void)
{
}
