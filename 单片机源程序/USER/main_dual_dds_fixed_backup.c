#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "ad9833.h"

int main(void)
{
    HAL_Init();
    Stm32_Clock_Init(336, 8, 2, 7);
    delay_init(168);
    uart_init(115200);
    delay_ms(500);

    printf("dual dds fixed test boot\r\n");
    AD9833_Init();
    printf("ad9833 x2 init ok\r\n");

    AD9833_SetFrequencyQuick(AD9833_DEV1, 20000.0f, AD9833_OUT_SINUS);
    AD9833_SetFrequencyQuick(AD9833_DEV2, 30000.0f, AD9833_OUT_SINUS);
    printf("dds1=20000.0Hz, dds2=30000.0Hz\r\n");

    while (1)
    {
        delay_ms(1000);
    }
}
