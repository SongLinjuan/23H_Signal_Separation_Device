#include "fft_app.h"
#include "arm_math.h"

static float fft_inputbuf[FFT_LENGTH * 2];
static float hann_window[FFT_LENGTH];
static u8 hann_window_ready = 0;

static void fft_app_prepare_hann_window(void)
{
    u16 i;

    if (hann_window_ready)
    {
        return;
    }

    for (i = 0; i < FFT_LENGTH; i++)
    {
        hann_window[i] = 0.5f - 0.5f * arm_cos_f32((2.0f * PI * i) / (FFT_LENGTH - 1));
    }

    hann_window_ready = 1;
}

static float fft_app_atan2_approx(float y, float x)
{
    float abs_y = y;
    float angle;
    float r;

    if (abs_y < 0.0f)
    {
        abs_y = -abs_y;
    }
    abs_y += 0.0000001f;

    if (x < 0.0f)
    {
        r = (x + abs_y) / (abs_y - x);
        angle = 2.35619449f;
    }
    else
    {
        r = (x - abs_y) / (x + abs_y);
        angle = 0.78539816f;
    }

    angle += (0.1963f * r * r - 0.9817f) * r;

    return (y < 0.0f) ? -angle : angle;
}

void fft_app_run_complex_from_adc_u16(const u16 *adc_buf, float *fft_complex_buf, float *fft_mag_buf, u16 sample_count)
{
    arm_cfft_radix4_instance_f32 scfft;
    float mean = 0.0f;
    u16 i;

    if ((adc_buf == 0) || (fft_complex_buf == 0) || (fft_mag_buf == 0) || (sample_count != FFT_LENGTH))
    {
        return;
    }

    fft_app_prepare_hann_window();

    for (i = 0; i < sample_count; i++)
    {
        mean += adc_buf[i];
    }
    mean /= sample_count;

    for (i = 0; i < sample_count; i++)
    {
        fft_complex_buf[2 * i] = ((float)adc_buf[i] - mean) * hann_window[i];
        fft_complex_buf[2 * i + 1] = 0.0f;
    }

    arm_cfft_radix4_init_f32(&scfft, FFT_LENGTH, 0, 1);
    arm_cfft_radix4_f32(&scfft, fft_complex_buf);
    arm_cmplx_mag_f32(fft_complex_buf, fft_mag_buf, FFT_LENGTH);
}

void fft_app_run_from_adc_u16(const u16 *adc_buf, float *fft_mag_buf, u16 sample_count)
{
    fft_app_run_complex_from_adc_u16(adc_buf, fft_inputbuf, fft_mag_buf, sample_count);
}

float fft_app_get_phase_rad(const float *fft_complex_buf, u16 bin)
{
    if ((fft_complex_buf == 0) || (bin >= FFT_LENGTH))
    {
        return 0.0f;
    }

    return fft_app_atan2_approx(fft_complex_buf[2 * bin + 1], fft_complex_buf[2 * bin]);
}

u16 fft_app_find_peak_index(const float *fft_mag_buf, u16 sample_count)
{
    u16 i;
    u16 peak_index = 1;
    float peak_value;

    if ((fft_mag_buf == 0) || (sample_count < 2))
    {
        return 0;
    }

    peak_value = fft_mag_buf[1];
    for (i = 2; i < (sample_count / 2); i++)
    {
        if (fft_mag_buf[i] > peak_value)
        {
            peak_value = fft_mag_buf[i];
            peak_index = i;
        }
    }

    return peak_index;
}

void fft_app_find_two_peaks(const float *fft_mag_buf, u16 sample_count, u16 *peak1, u16 *peak2)
{
    u16 i;
    u16 first_peak = 0;
    u16 second_peak = 0;
    float first_value = 0.0f;
    float second_value = 0.0f;
    u16 guard_bins = 3;

    if ((fft_mag_buf == 0) || (peak1 == 0) || (peak2 == 0) || (sample_count < 4))
    {
        return;
    }

    for (i = 1; i < (sample_count / 2); i++)
    {
        if (fft_mag_buf[i] > first_value)
        {
            first_value = fft_mag_buf[i];
            first_peak = i;
        }
    }

    for (i = 1; i < (sample_count / 2); i++)
    {
        if ((i + guard_bins >= first_peak) && (i <= first_peak + guard_bins))
        {
            continue;
        }

        if (fft_mag_buf[i] > second_value)
        {
            second_value = fft_mag_buf[i];
            second_peak = i;
        }
    }

    if ((second_peak != 0) && (second_peak < first_peak))
    {
        u16 temp = first_peak;
        first_peak = second_peak;
        second_peak = temp;
    }

    *peak1 = first_peak;
    *peak2 = second_peak;
}
