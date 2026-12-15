#ifndef __AD9833_H
#define __AD9833_H

#include "sys.h"

/* Two AD9833 modules:
 * DDS1 FSYNC -> PB12
 * DDS2 FSYNC -> PB1
 * SCLK  -> PB13
 * SDATA -> PB15
 */
#define AD9833_FSYNC1    PBout(12)
#define AD9833_FSYNC2    PBout(1)
#define AD9833_SCLK      PBout(13)
#define AD9833_SDATA     PBout(15)

#define AD9833_MCLK_HZ   25000000.0f

#define AD9833_REG_CMD      (0 << 14)
#define AD9833_REG_FREQ0    (1 << 14)
#define AD9833_REG_FREQ1    (2 << 14)
#define AD9833_REG_PHASE0   (6 << 13)
#define AD9833_REG_PHASE1   (7 << 13)

#define AD9833_B28          (1 << 13)
#define AD9833_HLB          (1 << 12)
#define AD9833_FSEL0        (0 << 11)
#define AD9833_FSEL1        (1 << 11)
#define AD9833_PSEL0        (0 << 10)
#define AD9833_PSEL1        (1 << 10)
#define AD9833_RESET        (1 << 8)
#define AD9833_OPBITEN      (1 << 5)
#define AD9833_DIV2         (1 << 3)
#define AD9833_MODE         (1 << 1)

#define AD9833_OUT_SINUS      ((0 << 5) | (0 << 1) | (0 << 3))
#define AD9833_OUT_TRIANGLE   ((0 << 5) | (1 << 1) | (0 << 3))

typedef enum
{
    AD9833_DEV1 = 0,
    AD9833_DEV2 = 1
} AD9833_Device;

void AD9833_Init(void);
void AD9833_Reset(AD9833_Device dev);
void AD9833_ClearReset(AD9833_Device dev);
void AD9833_WriteReg(AD9833_Device dev, u16 reg_value);
void AD9833_SetFrequency(AD9833_Device dev, u16 reg, float fout_hz, u16 type);
void AD9833_SetFrequencyQuick(AD9833_Device dev, float fout_hz, u16 type);
void AD9833_SetFrequencyNoReset(AD9833_Device dev, u16 reg, float fout_hz, u16 type);
void AD9833_SetFrequencyQuickNoReset(AD9833_Device dev, float fout_hz, u16 type);
void AD9833_SetPhase(AD9833_Device dev, u16 reg, u16 val);
void AD9833_SetWave(AD9833_Device dev, u16 type);

#endif
