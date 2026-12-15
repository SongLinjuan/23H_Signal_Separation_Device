#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "adc.h"
#include "fft_app.h"
#include "timer.h"
#include "sample.h"

static float fft_mag_buf[FFT_LENGTH];

int main(void)
{
    float freq1;
    float freq2;
    u16 peak1;
    u16 peak2;
    u32 wait_cnt;

    HAL_Init();
    Stm32_Clock_Init(336, 8, 2, 7);
    delay_init(168);
    uart_init(115200);
    printf("boot\r\n");
    TIM3_SampleClock_Init(SAMPLE_TIMER_ARR, SAMPLE_TIMER_PSC);
    printf("tim3 ok, fs=%.1fHz\r\n", SAMPLE_RATE_HZ);
    MY_ADC_Init();
    printf("adc ok\r\n");
    sample_init();
    printf("sample init ok, fft_len=%d\r\n", FFT_LENGTH);

    while (1)
    {
        printf("sample start\r\n");
        sample_start_frame();
        wait_cnt = 0;
        while (!sample_ready)
        {
            delay_ms(1);
            wait_cnt++;
            if (wait_cnt > 2000)
            {
                printf("sample timeout\r\n");
                break;
            }
        }

        if (!sample_ready)
        {
            continue;
        }

        printf("sample done, adc0=%d, adc1=%d\r\n", adc_buf[0], adc_buf[1]);

        fft_app_run_from_adc_u16(adc_buf, fft_mag_buf, FFT_LENGTH);
        printf("fft done\r\n");
        fft_app_find_two_peaks(fft_mag_buf, FFT_LENGTH, &peak1, &peak2);
        freq1 = (float)peak1 * SAMPLE_RATE_HZ / FFT_LENGTH;
        freq2 = (float)peak2 * SAMPLE_RATE_HZ / FFT_LENGTH;

        printf("p1=%d, f1=%.2fHz, p2=%d, f2=%.2fHz\r\n", peak1, freq1, peak2, freq2);
        delay_ms(1000);
    }
}
