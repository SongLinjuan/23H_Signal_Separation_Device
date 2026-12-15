#ifndef __FFT_APP_H
#define __FFT_APP_H

#include "sys.h"

#define FFT_LENGTH 1024

void fft_app_run_from_adc_u16(const u16 *adc_buf, float *fft_mag_buf, u16 sample_count);
void fft_app_run_complex_from_adc_u16(const u16 *adc_buf, float *fft_complex_buf, float *fft_mag_buf, u16 sample_count);
float fft_app_get_phase_rad(const float *fft_complex_buf, u16 bin);
u16 fft_app_find_peak_index(const float *fft_mag_buf, u16 sample_count);
void fft_app_find_two_peaks(const float *fft_mag_buf, u16 sample_count, u16 *peak1, u16 *peak2);

#endif
