#include "ad9833.h"
#include "delay.h"

static u16 ad9833_wave_mode[2] = {AD9833_OUT_SINUS, AD9833_OUT_SINUS};

static void AD9833_Select(AD9833_Device dev, u8 level)
{
    if (dev == AD9833_DEV1)
    {
        AD9833_FSYNC1 = level;
    }
    else
    {
        AD9833_FSYNC2 = level;
    }
}

static void AD9833_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init;

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio_init.Pin = GPIO_PIN_1 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    AD9833_FSYNC1 = 1;
    AD9833_FSYNC2 = 1;
    AD9833_SCLK = 1;
    AD9833_SDATA = 1;
}

static void AD9833_WriteBytes(AD9833_Device dev, const u8 *buf, u8 len)
{
    u8 i;
    u8 j;
    u8 data;

    AD9833_SCLK = 1;
    delay_us(1);
    AD9833_Select(dev, 0);
    delay_us(1);

    for (i = 0; i < len; i++)
    {
        data = buf[i];
        for (j = 0; j < 8; j++)
        {
            AD9833_SDATA = (data & 0x80) ? 1 : 0;
            delay_us(1);
            AD9833_SCLK = 0;
            delay_us(1);
            data <<= 1;
            AD9833_SCLK = 1;
            delay_us(1);
        }
    }

    AD9833_SDATA = 1;
    delay_us(1);
    AD9833_Select(dev, 1);
    delay_us(1);
}

void AD9833_Init(void)
{
    AD9833_GPIO_Init();
    ad9833_wave_mode[AD9833_DEV1] = AD9833_OUT_SINUS;
    ad9833_wave_mode[AD9833_DEV2] = AD9833_OUT_SINUS;
    delay_ms(10);
    AD9833_WriteReg(AD9833_DEV1, AD9833_B28 | AD9833_RESET | ad9833_wave_mode[AD9833_DEV1]);
    AD9833_WriteReg(AD9833_DEV2, AD9833_B28 | AD9833_RESET | ad9833_wave_mode[AD9833_DEV2]);
}

void AD9833_Reset(AD9833_Device dev)
{
    AD9833_WriteReg(dev, AD9833_B28 | AD9833_RESET | ad9833_wave_mode[dev]);
}

void AD9833_ClearReset(AD9833_Device dev)
{
    AD9833_WriteReg(dev, AD9833_B28 | ad9833_wave_mode[dev]);
}

void AD9833_WriteReg(AD9833_Device dev, u16 reg_value)
{
    u8 data[2];

    data[0] = (u8)(reg_value >> 8);
    data[1] = (u8)(reg_value & 0xFF);
    AD9833_WriteBytes(dev, data, 2);
}

void AD9833_SetFrequency(AD9833_Device dev, u16 reg, float fout_hz, u16 type)
{
    u16 freq_hi = reg;
    u16 freq_lo = reg;
    u32 freq_word;

    ad9833_wave_mode[dev] = type;
    freq_word = (u32)((268435456.0f / AD9833_MCLK_HZ) * fout_hz);
    freq_hi |= (freq_word & 0xFFFC000UL) >> 14;
    freq_lo |= (freq_word & 0x3FFFU);

    AD9833_WriteReg(dev, AD9833_B28 | AD9833_RESET | ad9833_wave_mode[dev]);
    AD9833_WriteReg(dev, freq_lo);
    AD9833_WriteReg(dev, freq_hi);
    AD9833_WriteReg(dev, AD9833_B28 | ad9833_wave_mode[dev]);
}

void AD9833_SetFrequencyQuick(AD9833_Device dev, float fout_hz, u16 type)
{
    AD9833_SetFrequency(dev, AD9833_REG_FREQ0, fout_hz, type);
}

void AD9833_SetFrequencyNoReset(AD9833_Device dev, u16 reg, float fout_hz, u16 type)
{
    u16 freq_hi = reg;
    u16 freq_lo = reg;
    u32 freq_word;

    ad9833_wave_mode[dev] = type;
    freq_word = (u32)((268435456.0f / AD9833_MCLK_HZ) * fout_hz);
    freq_hi |= (freq_word & 0xFFFC000UL) >> 14;
    freq_lo |= (freq_word & 0x3FFFU);

    AD9833_WriteReg(dev, AD9833_B28 | ad9833_wave_mode[dev]);
    AD9833_WriteReg(dev, freq_lo);
    AD9833_WriteReg(dev, freq_hi);
    AD9833_WriteReg(dev, AD9833_B28 | ad9833_wave_mode[dev]);
}

void AD9833_SetFrequencyQuickNoReset(AD9833_Device dev, float fout_hz, u16 type)
{
    AD9833_SetFrequencyNoReset(dev, AD9833_REG_FREQ0, fout_hz, type);
}

void AD9833_SetPhase(AD9833_Device dev, u16 reg, u16 val)
{
    u16 phase = reg | val;
    AD9833_WriteReg(dev, phase);
}

void AD9833_SetWave(AD9833_Device dev, u16 type)
{
    ad9833_wave_mode[dev] = type;
    AD9833_WriteReg(dev, AD9833_B28 | ad9833_wave_mode[dev]);
}
