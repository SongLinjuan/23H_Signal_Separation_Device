#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "ad9833.h"

int main(void)
{
    float dds1_freq = 20000.0f;
    float dds2_freq = 30000.0f;

    HAL_Init();
    Stm32_Clock_Init(336, 8, 2, 7);
    delay_init(168);
    uart_init(115200);
    delay_ms(500);

    printf("dual dds fixed test boot\r\n");
    AD9833_Init();
    printf("ad9833 x2 init ok\r\n");

    AD9833_SetFrequencyQuick(AD9833_DEV1, dds1_freq, AD9833_OUT_SINUS);
    AD9833_ClearReset(AD9833_DEV1);
    AD9833_SetFrequencyQuick(AD9833_DEV2, dds2_freq, AD9833_OUT_SINUS);
    AD9833_ClearReset(AD9833_DEV2);
    printf("dds1=%.1fHz, dds2=%.1fHz\r\n", dds1_freq, dds2_freq);

    while (1)
    {
        delay_ms(1000);
    }
}
