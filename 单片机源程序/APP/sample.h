#ifndef __SAMPLE_H
#define __SAMPLE_H

#include "sys.h"
#include "fft_app.h"

extern volatile u8 sample_ready;
extern volatile u8 sample_done_mask;
extern u16 adc_buf[FFT_LENGTH];
extern u16 adc_fb1_buf[FFT_LENGTH];
extern u16 adc_fb2_buf[FFT_LENGTH];

void sample_init(void);
void sample_start_frame(void);
void sample_split_dual_frame(void);
void sample_mark_adc_done(u8 adc_index);

#endif
