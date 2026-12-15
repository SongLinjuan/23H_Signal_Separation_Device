#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "adc.h"
#include "fft_app.h"
#include "timer.h"
#include "sample.h"
#include "ad9833.h"
#include "st7735.h"

static float fft_mag_buf[FFT_LENGTH];
static float fft_fb_mag_buf[FFT_LENGTH];
static float fft_fb2_mag_buf[FFT_LENGTH];
static float fft_in_complex_buf[FFT_LENGTH * 2];
static float fft_fb_complex_buf[FFT_LENGTH * 2];
static float fft_fb2_complex_buf[FFT_LENGTH * 2];

#define DDS_FREQ_UPDATE_HZ     0.02f
#define DDS1_MANUAL_OFFSET_HZ  0.085f
#define DDS2_MANUAL_OFFSET_HZ  0.0f
#define FREQ_QUANT_STEP_HZ     5000.0f
#define WAVE_FREQ_MIN_HZ       20000.0f
#define WAVE_FREQ_MAX_HZ       100000.0f
#define WAVE_FREQ_TOL_HZ       1500.0f
#define WAVE_SINE_RATIO_MIN    0.92f
#define WAVE_TRI_RATIO_MAX     0.88f
#define PHASE_LOCK_KP          0.020f
#define PHASE_DEADBAND_DEG     3.0f
#define PHASE_STEP_LIMIT_WORD  16.0f
#define FREQ_TRIM_KI           0.040f
#define FREQ_ERR_LPF_ALPHA     0.60f
#define FREQ_ERR_REJECT_HZ     3.0f
#define FREQ_TRIM_DEADBAND_HZ  0.04f
#define FREQ_TRIM_LIMIT_HZ     3.0f
#define FREQ_ACQUIRE_MIN_HZ    0.12f
#define FREQ_ACQUIRE_GAIN      1.00f
#define TARGET_FREQ_RESET_HZ   100.0f
#define PHASE_FREQ_TRIM_KI     0.030f
#define PHASE_FREQ_LPF_ALPHA   0.94f
#define PHASE_FREQ_DEADBAND_HZ 0.003f
#define PHASE_STEP_REJECT_DEG  45.0f
#define PHASE_TRIM_STEP_LIMIT_HZ 0.0030f
#define PHASE_DT_MIN_SEC       0.05f
#define PHASE_DT_MAX_SEC       2.0f
#define PHASE_SET_SIGN         1.0f
#define PHASE_FREQ_SIGN        -1.0f
#define PHASE_LOCK_TARGET_RAD  PI_F
#define PHASE_FB_MIN_MAG       500.0f
#define PHASE_FB_SIGN          -1.0f
#define FREQ_TRIM_SIGN         1.0f
#define PI_F                   3.14159265f
#define TWO_PI_F               6.28318531f
#define RAD_TO_DEG_F           57.2957795f
#define SINGLE_PEAK_LOCK_TEST  0
#define USE_LOWEST_PEAK_TEST   0
#define SCREEN_RUN_PERIODIC_UPDATE 0
#define DEBUG_PRINT_PERIOD_MS  250U
#define LOOP_IDLE_DELAY_MS     50U
#define ADC_SCAN_CHANNELS      1.0f
#define FFT_FREQ_RATE_HZ       (SAMPLE_RATE_HZ / ADC_SCAN_CHANNELS)
#define LOWEST_PEAK_RATIO      0.20f

/*
 * User interface pin map:
 * Encoder A/B/KEY -> PB10/PB11/PA8
 * Start key       -> PC0, active low
 * TFT ST7735      -> PC10 SCLK, PC12 MOSI, PC11 RES, PD2 DC, PB0 CS
 */
#define ENC_S1_GPIO_PORT      GPIOB
#define ENC_S1_PIN            GPIO_PIN_10
#define ENC_S2_GPIO_PORT      GPIOB
#define ENC_S2_PIN            GPIO_PIN_11
#define ENC_KEY_GPIO_PORT     GPIOA
#define ENC_KEY_PIN           GPIO_PIN_8

#define START_KEY_GPIO_PORT   GPIOC
#define START_KEY_PIN         GPIO_PIN_0

#define PHASE_STEP_DEG        5
#define PHASE_MIN_DEG         0
#define PHASE_MAX_DEG         180
#define PHASE_HARMONIC_REF_OFFSET_DEG 90

typedef enum
{
    APP_WAIT_START = 0,
    APP_RUNNING
} app_state_t;

typedef struct
{
    float freq_hz;
    float sin_mag;
    float tri_mag;
} wave_calib_t;

typedef enum
{
    WAVE_UNKNOWN = 0,
    WAVE_SINE,
    WAVE_TRIANGLE
} wave_type_t;

typedef struct
{
    u8 valid;
    float freq_hz;
    u16 mode;
} dds_track_t;

typedef struct
{
    u8 valid;
    u8 has_last_err;
    u8 freq_acquired;
    float target_freq_hz;
    float phase_word;
    float freq_trim_hz;
    float freq_err_lpf_hz;
    float phase_freq_err_lpf_hz;
    float last_err_rad;
    float last_err_deg;
    u32 last_tick_ms;
} phase_lock_t;

static const wave_calib_t g_wave_calib[] =
{
    {20007.62f, 160650.0f, 130300.0f},
    {30011.43f, 160400.0f, 130050.0f},
    {40015.24f, 160100.0f, 129800.0f},
    {50019.05f, 159550.0f, 129300.0f},
    {60022.87f, 158900.0f, 128950.0f},
    {70026.68f, 158050.0f, 128200.0f},
    {80030.48f, 156850.0f, 127500.0f},
    {90034.30f, 155350.0f, 126550.0f},
    {100038.11f, 153250.0f, 125450.0f},
};

static s16 g_phase_deg = 0;
static app_state_t g_app_state = APP_WAIT_START;
static u32 g_run_start_tick = 0;
static u8 g_screen_run_full_refresh = 1;

static const char *wave_type_name(wave_type_t type);

static float abs_f32(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float phase_deg_to_rad(s16 phase_deg)
{
    return ((float)phase_deg) * (PI_F / 180.0f);
}

static float phase_setting_to_output_rad(s16 phase_deg, u8 harmonic_n)
{
    s16 n = (harmonic_n == 0) ? 1 : (s16)harmonic_n;
    return phase_deg_to_rad((s16)(phase_deg + ((n - 1) * PHASE_HARMONIC_REF_OFFSET_DEG)));
}

static void encoder_init(void)
{
    GPIO_InitTypeDef gpio_init;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio_init.Pin = ENC_S1_PIN | ENC_S2_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ENC_S1_GPIO_PORT, &gpio_init);

    gpio_init.Pin = ENC_KEY_PIN;
    HAL_GPIO_Init(ENC_KEY_GPIO_PORT, &gpio_init);
}

static void start_key_init(void)
{
    GPIO_InitTypeDef gpio_init;

    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio_init.Pin = START_KEY_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(START_KEY_GPIO_PORT, &gpio_init);
}

static u8 start_key_poll(void)
{
    static u8 key_last = 1;
    static u8 key_stable = 1;
    static u32 key_tick = 0;
    u8 key_now;
    u32 now;

    now = HAL_GetTick();
    key_now = (HAL_GPIO_ReadPin(START_KEY_GPIO_PORT, START_KEY_PIN) == GPIO_PIN_SET) ? 1 : 0;

    if (key_now != key_last)
    {
        key_last = key_now;
        key_tick = now;
    }
    else if ((now - key_tick) >= 20U)
    {
        if (key_stable != key_now)
        {
            key_stable = key_now;
            if (key_stable == 0)
            {
                return 1;
            }
        }
    }

    return 0;
}

static u8 encoder_read_ab(void)
{
    u8 a = (HAL_GPIO_ReadPin(ENC_S1_GPIO_PORT, ENC_S1_PIN) == GPIO_PIN_SET) ? 1 : 0;
    u8 b = (HAL_GPIO_ReadPin(ENC_S2_GPIO_PORT, ENC_S2_PIN) == GPIO_PIN_SET) ? 1 : 0;

    return (u8)((a << 1) | b);
}

static u8 encoder_poll(void)
{
    static const s8 trans_table[16] =
    {
        0, -1,  1,  0,
        1,  0,  0, -1,
       -1,  0,  0,  1,
        0,  1, -1,  0
    };
    static u32 last_tick = 0;
    static u8 last_ab = 0xFF;
    static s8 step_acc = 0;
    static u8 key_last = 1;
    static u8 key_stable = 1;
    static u32 key_tick = 0;
    u32 now;
    u8 ab;
    u8 key_now;
    s8 delta;
    u8 changed = 0;

    now = HAL_GetTick();
    if (now == last_tick)
    {
        return 0;
    }
    last_tick = now;

    ab = encoder_read_ab();
    key_now = (HAL_GPIO_ReadPin(ENC_KEY_GPIO_PORT, ENC_KEY_PIN) == GPIO_PIN_SET) ? 1 : 0;
    if (g_app_state != APP_WAIT_START)
    {
        last_ab = ab;
        step_acc = 0;
        key_last = key_now;
        key_stable = key_now;
        key_tick = now;
        return 0;
    }

    if (last_ab == 0xFF)
    {
        last_ab = ab;
    }
    else if (ab != last_ab)
    {
        delta = trans_table[(last_ab << 2) | ab];
        if (delta != 0)
        {
            step_acc += delta;
            if (step_acc >= 4)
            {
                step_acc = 0;
                if (g_phase_deg < PHASE_MAX_DEG)
                {
                    g_phase_deg += PHASE_STEP_DEG;
                    if (g_phase_deg > PHASE_MAX_DEG)
                    {
                        g_phase_deg = PHASE_MAX_DEG;
                    }
                    changed = 1;
                }
            }
            else if (step_acc <= -4)
            {
                step_acc = 0;
                if (g_phase_deg > PHASE_MIN_DEG)
                {
                    g_phase_deg -= PHASE_STEP_DEG;
                    if (g_phase_deg < PHASE_MIN_DEG)
                    {
                        g_phase_deg = PHASE_MIN_DEG;
                    }
                    changed = 1;
                }
            }
        }
        last_ab = ab;
    }

    if (key_now != key_last)
    {
        key_last = key_now;
        key_tick = now;
    }
    else if ((now - key_tick) >= 20U)
    {
        if (key_stable != key_now)
        {
            key_stable = key_now;
            if (key_stable == 0)
            {
                g_phase_deg = 0;
                changed = 1;
            }
        }
    }

    return changed;
}

static void screen_show_wait(u8 force)
{
    char line[32];
    static s16 last_phase_deg = -32768;

    if (!force && (last_phase_deg == g_phase_deg))
    {
        return;
    }
    last_phase_deg = g_phase_deg;

    if (force)
    {
        ST7735_FillScreen(ST7735_BLACK);
        ST7735_DrawString(6, 8, "SEPARATOR READY", ST7735_YELLOW, ST7735_BLACK);
        ST7735_DrawString(6, 28, "WAIT START KEY", ST7735_CYAN, ST7735_BLACK);
        ST7735_DrawString(6, 68, "ENC: SET PHASE", ST7735_GREEN, ST7735_BLACK);
        ST7735_DrawString(6, 88, "SET BEFORE RUN", ST7735_GREEN, ST7735_BLACK);
        ST7735_DrawString(6, 108, "START: RUN", ST7735_MAGENTA, ST7735_BLACK);
        ST7735_DrawString(6, 48, "PHI:", ST7735_WHITE, ST7735_BLACK);
        ST7735_DrawString(48, 48, " DEG", ST7735_WHITE, ST7735_BLACK);
    }
    else
    {
        ST7735_FillRect(30, 48, 18, 8, ST7735_BLACK);
    }

    sprintf(line, "%3d", g_phase_deg);
    ST7735_DrawString(30, 48, line, ST7735_WHITE, ST7735_BLACK);
}

static void screen_show_run(float freq1,
                            wave_type_t type1,
                            u8 lock1,
                            float freq2,
                            wave_type_t type2,
                            u8 lock2)
{
    char line[32];

    if (g_screen_run_full_refresh)
    {
        g_screen_run_full_refresh = 0;
        ST7735_FillScreen(ST7735_BLACK);
        ST7735_DrawString(6, 8, "RUNNING", ST7735_YELLOW, ST7735_BLACK);
        ST7735_DrawString(6, 108, "START: RE-ARM", ST7735_MAGENTA, ST7735_BLACK);
    }
    else
    {
        ST7735_FillRect(6, 28, 118, 72, ST7735_BLACK);
    }

    sprintf(line, "A:%6.1fk %s L%d", freq1 / 1000.0f, wave_type_name(type1), lock1);
    ST7735_DrawString(6, 28, line, ST7735_WHITE, ST7735_BLACK);
    sprintf(line, "B:%6.1fk %s L%d", freq2 / 1000.0f, wave_type_name(type2), lock2);
    ST7735_DrawString(6, 48, line, ST7735_WHITE, ST7735_BLACK);
    sprintf(line, "PHI:%3d DEG", g_phase_deg);
    ST7735_DrawString(6, 68, line, ST7735_CYAN, ST7735_BLACK);
}

static float fft_app_refine_peak_freq(const float *mag_buf, u16 peak)
{
    float left;
    float center;
    float right;
    float denom;
    float delta = 0.0f;

    if ((mag_buf == 0) || (peak <= 1) || (peak >= (FFT_LENGTH / 2 - 1)))
    {
        return (float)peak * FFT_FREQ_RATE_HZ / FFT_LENGTH;
    }

    left = mag_buf[peak - 1];
    center = mag_buf[peak];
    right = mag_buf[peak + 1];
    denom = left - (2.0f * center) + right;

    if (abs_f32(denom) > 0.0001f)
    {
        delta = 0.5f * (left - right) / denom;
        if (delta > 0.5f)
        {
            delta = 0.5f;
        }
        else if (delta < -0.5f)
        {
            delta = -0.5f;
        }
    }

    return ((float)peak + delta) * FFT_FREQ_RATE_HZ / FFT_LENGTH;
}

static float quantize_freq_hz(float freq_hz)
{
    float n;

    if (freq_hz < FREQ_QUANT_STEP_HZ)
    {
        return FREQ_QUANT_STEP_HZ;
    }

    n = (freq_hz / FREQ_QUANT_STEP_HZ) + 0.5f;
    return ((float)((u32)n)) * FREQ_QUANT_STEP_HZ;
}

static u16 fft_app_find_lowest_significant_peak(const float *mag_buf, u16 sample_count)
{
    u16 i;
    u16 max_peak;
    float threshold;

    max_peak = fft_app_find_peak_index(mag_buf, sample_count);
    if ((mag_buf == 0) || (max_peak == 0))
    {
        return max_peak;
    }

    threshold = mag_buf[max_peak] * LOWEST_PEAK_RATIO;

    for (i = 2; i < (sample_count / 2 - 1); i++)
    {
        if ((mag_buf[i] >= threshold) &&
            (mag_buf[i] >= mag_buf[i - 1]) &&
            (mag_buf[i] >= mag_buf[i + 1]))
        {
            return i;
        }
    }

    return max_peak;
}

static void dds_track_apply(dds_track_t *track, AD9833_Device dev, float freq_hz, u16 mode)
{
    if ((track->valid == 0) ||
        (track->mode != mode) ||
        (abs_f32(freq_hz - track->freq_hz) >= DDS_FREQ_UPDATE_HZ))
    {
        if (track->valid == 0)
        {
            AD9833_SetFrequencyQuick(dev, freq_hz, mode);
        }
        else
        {
            AD9833_SetFrequencyQuickNoReset(dev, freq_hz, mode);
        }
        track->freq_hz = freq_hz;
        track->mode = mode;
        track->valid = 1;
    }
}

static float wrap_phase_rad(float x)
{
    while (x > PI_F)
    {
        x -= TWO_PI_F;
    }

    while (x < -PI_F)
    {
        x += TWO_PI_F;
    }

    return x;
}

static u16 phase_word_from_float(float phase_word)
{
    while (phase_word >= 4096.0f)
    {
        phase_word -= 4096.0f;
    }

    while (phase_word < 0.0f)
    {
        phase_word += 4096.0f;
    }

    return ((u16)(phase_word + 0.5f)) & 0x0FFF;
}

static void phase_lock_update_freq_trim(phase_lock_t *lock, float freq_error_hz)
{
    if (lock == 0)
    {
        return;
    }

    if (abs_f32(freq_error_hz) <= FREQ_ERR_REJECT_HZ)
    {
        if (lock->freq_acquired == 0)
        {
            if (abs_f32(freq_error_hz) > FREQ_ACQUIRE_MIN_HZ)
            {
                lock->freq_trim_hz += FREQ_TRIM_SIGN * FREQ_ACQUIRE_GAIN * freq_error_hz;
            }
            lock->freq_err_lpf_hz = freq_error_hz;
            lock->freq_acquired = 1;
        }

        lock->freq_err_lpf_hz =
            FREQ_ERR_LPF_ALPHA * lock->freq_err_lpf_hz +
            (1.0f - FREQ_ERR_LPF_ALPHA) * freq_error_hz;
    }

    if (abs_f32(lock->freq_err_lpf_hz) > FREQ_TRIM_DEADBAND_HZ)
    {
        lock->freq_trim_hz += FREQ_TRIM_SIGN * FREQ_TRIM_KI * lock->freq_err_lpf_hz;
    }

    if (lock->freq_trim_hz > FREQ_TRIM_LIMIT_HZ)
    {
        lock->freq_trim_hz = FREQ_TRIM_LIMIT_HZ;
    }
    else if (lock->freq_trim_hz < -FREQ_TRIM_LIMIT_HZ)
    {
        lock->freq_trim_hz = -FREQ_TRIM_LIMIT_HZ;
    }
}

static void dds_track_clear(dds_track_t *track)
{
    if (track == 0)
    {
        return;
    }

    track->valid = 0;
    track->freq_hz = 0.0f;
    track->mode = 0;
}

static void phase_lock_clear(phase_lock_t *lock)
{
    if (lock == 0)
    {
        return;
    }

    lock->valid = 0;
    lock->has_last_err = 0;
    lock->freq_acquired = 0;
    lock->target_freq_hz = 0.0f;
    lock->phase_word = 0.0f;
    lock->freq_trim_hz = 0.0f;
    lock->freq_err_lpf_hz = 0.0f;
    lock->phase_freq_err_lpf_hz = 0.0f;
    lock->last_err_rad = 0.0f;
    lock->last_err_deg = 0.0f;
    lock->last_tick_ms = 0;
}

static void phase_lock_reset_for_target(phase_lock_t *lock, float target_freq_hz)
{
    if (lock == 0)
    {
        return;
    }

    if ((lock->target_freq_hz <= 0.0f) ||
        (abs_f32(target_freq_hz - lock->target_freq_hz) > TARGET_FREQ_RESET_HZ))
    {
        phase_lock_clear(lock);
        lock->target_freq_hz = target_freq_hz;
        lock->last_tick_ms = HAL_GetTick();
    }
}

static void phase_lock_update_phase_slope_trim(phase_lock_t *lock, float err_rad)
{
    u32 now_ms;
    float dt_s;
    float phase_step_rad;
    float phase_freq_error_hz;
    float trim_step_hz;

    if (lock == 0)
    {
        return;
    }

    now_ms = HAL_GetTick();
    if (lock->has_last_err == 0)
    {
        lock->last_err_rad = err_rad;
        lock->last_tick_ms = now_ms;
        lock->has_last_err = 1;
        return;
    }

    dt_s = ((float)(now_ms - lock->last_tick_ms)) * 0.001f;
    lock->last_tick_ms = now_ms;

    if ((dt_s < PHASE_DT_MIN_SEC) || (dt_s > PHASE_DT_MAX_SEC))
    {
        lock->last_err_rad = err_rad;
        return;
    }

    phase_step_rad = wrap_phase_rad(err_rad - lock->last_err_rad);
    lock->last_err_rad = err_rad;

    if (abs_f32(phase_step_rad) > (PHASE_STEP_REJECT_DEG * PI_F / 180.0f))
    {
        lock->phase_freq_err_lpf_hz = 0.0f;
        return;
    }

    phase_freq_error_hz = phase_step_rad / (TWO_PI_F * dt_s);
    if (abs_f32(phase_freq_error_hz) <= FREQ_ERR_REJECT_HZ)
    {
        lock->phase_freq_err_lpf_hz =
            PHASE_FREQ_LPF_ALPHA * lock->phase_freq_err_lpf_hz +
            (1.0f - PHASE_FREQ_LPF_ALPHA) * phase_freq_error_hz;
    }

    if (abs_f32(lock->phase_freq_err_lpf_hz) > PHASE_FREQ_DEADBAND_HZ)
    {
        trim_step_hz = PHASE_FREQ_SIGN * PHASE_FREQ_TRIM_KI * lock->phase_freq_err_lpf_hz;
        if (trim_step_hz > PHASE_TRIM_STEP_LIMIT_HZ)
        {
            trim_step_hz = PHASE_TRIM_STEP_LIMIT_HZ;
        }
        else if (trim_step_hz < -PHASE_TRIM_STEP_LIMIT_HZ)
        {
            trim_step_hz = -PHASE_TRIM_STEP_LIMIT_HZ;
        }
        lock->freq_trim_hz += trim_step_hz;
    }

    if (lock->freq_trim_hz > FREQ_TRIM_LIMIT_HZ)
    {
        lock->freq_trim_hz = FREQ_TRIM_LIMIT_HZ;
    }
    else if (lock->freq_trim_hz < -FREQ_TRIM_LIMIT_HZ)
    {
        lock->freq_trim_hz = -FREQ_TRIM_LIMIT_HZ;
    }
}

static u8 dds_phase_lock_apply(phase_lock_t *lock,
                               AD9833_Device dev,
                               float input_phase,
                               float feedback_phase,
                               float target_offset_rad,
                               float freq_error_hz,
                               float feedback_mag,
                               u8 phase_slope_enable)
{
    float err_rad;
    float err_word;
    float delta_word;

    if ((lock == 0) || (feedback_mag < PHASE_FB_MIN_MAG))
    {
        return 0;
    }

    if (lock->valid == 0)
    {
        lock->phase_word = 0.0f;
        lock->freq_trim_hz = 0.0f;
        lock->freq_err_lpf_hz = 0.0f;
        lock->phase_freq_err_lpf_hz = 0.0f;
        lock->has_last_err = 0;
        lock->freq_acquired = 0;
        lock->last_tick_ms = HAL_GetTick();
        lock->valid = 1;
    }

    err_rad = wrap_phase_rad(input_phase + target_offset_rad - feedback_phase - PHASE_LOCK_TARGET_RAD);
    lock->last_err_deg = err_rad * RAD_TO_DEG_F;

    phase_lock_update_freq_trim(lock, freq_error_hz);
    if (phase_slope_enable)
    {
        phase_lock_update_phase_slope_trim(lock, err_rad);
    }

    err_word = err_rad * (4096.0f / TWO_PI_F);
    if (abs_f32(lock->last_err_deg) > PHASE_DEADBAND_DEG)
    {
        delta_word = PHASE_FB_SIGN * PHASE_LOCK_KP * err_word;
        if (delta_word > PHASE_STEP_LIMIT_WORD)
        {
            delta_word = PHASE_STEP_LIMIT_WORD;
        }
        else if (delta_word < -PHASE_STEP_LIMIT_WORD)
        {
            delta_word = -PHASE_STEP_LIMIT_WORD;
        }

        lock->phase_word += delta_word;
        AD9833_SetPhase(dev, AD9833_REG_PHASE0, phase_word_from_float(lock->phase_word));
    }

    return 1;
}

static u8 dds_harmonic_phase_lock_apply(phase_lock_t *lock,
                                        AD9833_Device dev,
                                        float ref_feedback_phase,
                                        float feedback_phase,
                                        u8 harmonic_n,
                                        float target_offset_rad,
                                        float freq_error_hz,
                                        float feedback_mag,
                                        u8 phase_slope_enable)
{
    float err_rad;
    float err_word;
    float delta_word;

    if ((lock == 0) || (harmonic_n == 0) || (feedback_mag < PHASE_FB_MIN_MAG))
    {
        return 0;
    }

    if (lock->valid == 0)
    {
        lock->phase_word = 0.0f;
        lock->freq_trim_hz = 0.0f;
        lock->freq_err_lpf_hz = 0.0f;
        lock->phase_freq_err_lpf_hz = 0.0f;
        lock->has_last_err = 0;
        lock->freq_acquired = 0;
        lock->last_tick_ms = HAL_GetTick();
        lock->valid = 1;
    }

    err_rad = wrap_phase_rad(((float)harmonic_n * ref_feedback_phase) +
                             target_offset_rad - feedback_phase - PHASE_LOCK_TARGET_RAD);
    lock->last_err_deg = err_rad * RAD_TO_DEG_F;

    phase_lock_update_freq_trim(lock, freq_error_hz);
    if (phase_slope_enable)
    {
        phase_lock_update_phase_slope_trim(lock, err_rad);
    }

    err_word = err_rad * (4096.0f / TWO_PI_F);
    if (abs_f32(lock->last_err_deg) > PHASE_DEADBAND_DEG)
    {
        delta_word = PHASE_FB_SIGN * PHASE_LOCK_KP * err_word;
        if (delta_word > PHASE_STEP_LIMIT_WORD)
        {
            delta_word = PHASE_STEP_LIMIT_WORD;
        }
        else if (delta_word < -PHASE_STEP_LIMIT_WORD)
        {
            delta_word = -PHASE_STEP_LIMIT_WORD;
        }

        lock->phase_word += delta_word;
        AD9833_SetPhase(dev, AD9833_REG_PHASE0, phase_word_from_float(lock->phase_word));
    }

    return 1;
}

static u8 get_harmonic_multiple(float base_freq_hz, float harmonic_freq_hz, u8 *n_out)
{
    float ratio;
    u8 n;
    float expected;
    float err;

    if (n_out)
    {
        *n_out = 0;
    }

    if ((base_freq_hz < WAVE_FREQ_MIN_HZ) || (harmonic_freq_hz <= base_freq_hz))
    {
        return 0;
    }

    ratio = (harmonic_freq_hz / base_freq_hz) + 0.5f;
    n = (u8)ratio;
    if (n < 2)
    {
        return 0;
    }

    expected = base_freq_hz * (float)n;
    err = harmonic_freq_hz - expected;
    if (err < 0.0f)
    {
        err = -err;
    }

    if (err > 1.0f)
    {
        return 0;
    }

    if (n_out)
    {
        *n_out = n;
    }
    return 1;
}

static const char *wave_type_name(wave_type_t type)
{
    if (type == WAVE_SINE)
    {
        return "sin";
    }
    if (type == WAVE_TRIANGLE)
    {
        return "tri";
    }
    return "unknown";
}

static u16 wave_type_to_dds_mode(wave_type_t type)
{
    if (type == WAVE_TRIANGLE)
    {
        return AD9833_OUT_TRIANGLE;
    }

    return AD9833_OUT_SINUS;
}

static float interp_wave_mag_ref(float freq_hz, u8 use_tri_mag)
{
    u8 i;
    float f0;
    float f1;
    float m0;
    float m1;
    float t;
    const u8 calib_count = sizeof(g_wave_calib) / sizeof(g_wave_calib[0]);

    if (freq_hz <= g_wave_calib[0].freq_hz)
    {
        return use_tri_mag ? g_wave_calib[0].tri_mag : g_wave_calib[0].sin_mag;
    }

    for (i = 0; i < (calib_count - 1); i++)
    {
        f0 = g_wave_calib[i].freq_hz;
        f1 = g_wave_calib[i + 1].freq_hz;

        if ((freq_hz >= f0) && (freq_hz <= f1))
        {
            m0 = use_tri_mag ? g_wave_calib[i].tri_mag : g_wave_calib[i].sin_mag;
            m1 = use_tri_mag ? g_wave_calib[i + 1].tri_mag : g_wave_calib[i + 1].sin_mag;
            t = (freq_hz - f0) / (f1 - f0);
            return m0 + t * (m1 - m0);
        }
    }

    return use_tri_mag ? g_wave_calib[calib_count - 1].tri_mag : g_wave_calib[calib_count - 1].sin_mag;
}

static wave_type_t wave_classify(float freq_hz, float mag, float *ratio_out)
{
    float freq_q;
    float df;
    float ratio;
    float sin_ref;
    float tri_ref;
    float sin_err;
    float tri_err;

    freq_q = quantize_freq_hz(freq_hz);
    df = freq_hz - freq_q;
    if (df < 0.0f)
    {
        df = -df;
    }

    if ((freq_q < WAVE_FREQ_MIN_HZ) || (freq_q > WAVE_FREQ_MAX_HZ) || (df > WAVE_FREQ_TOL_HZ))
    {
        if (ratio_out)
        {
            *ratio_out = 0.0f;
        }
        return WAVE_UNKNOWN;
    }

    sin_ref = interp_wave_mag_ref(freq_q, 0);
    tri_ref = interp_wave_mag_ref(freq_q, 1);
    if (sin_ref <= 0.0f)
    {
        if (ratio_out)
        {
            *ratio_out = 0.0f;
        }
        return WAVE_UNKNOWN;
    }

    ratio = mag / sin_ref;
    if (ratio_out)
    {
        *ratio_out = ratio;
    }

    if (ratio >= WAVE_SINE_RATIO_MIN)
    {
        return WAVE_SINE;
    }

    if (ratio <= WAVE_TRI_RATIO_MAX)
    {
        return WAVE_TRIANGLE;
    }

    sin_err = mag - sin_ref;
    if (sin_err < 0.0f)
    {
        sin_err = -sin_err;
    }

    tri_err = mag - tri_ref;
    if (tri_err < 0.0f)
    {
        tri_err = -tri_err;
    }

    return (tri_err < sin_err) ? WAVE_TRIANGLE : WAVE_SINE;
}

int main(void)
{
    float freq1;
    float freq2;
    float dds_freq1;
    float dds_freq2;
    float dds_write_freq1;
    float dds_write_freq2;
    float mag1;
    float mag2;
    float fb1_mag;
    float fb1_peak_freq;
    float fb1_peak_mag;
    float fb2_mag;
    float fb2_peak_freq;
    float fb2_peak_mag;
    float phase_in1;
    float phase_fb1;
    float phase_in2;
    float phase_fb2;
    float ratio1;
    float ratio2;
    u16 peak1;
    u16 peak2;
    u16 fb1_peak;
    u16 fb2_peak;
    u32 wait_cnt;
    wave_type_t type1;
    wave_type_t type2;
    dds_track_t dds1 = {0, 0.0f, 0};
    dds_track_t dds2 = {0, 0.0f, 0};
    phase_lock_t phase1 = {0};
    phase_lock_t phase2 = {0};
    u8 phase1_locked;
    u8 phase2_locked;
    u8 harmonic_phase_mode;
    u8 harmonic_n;
    u8 ui_changed;
    u8 debug_due;
    u32 screen_tick = 0;
    u32 debug_tick = 0;

    HAL_Init();
    Stm32_Clock_Init(336, 8, 2, 7);
    delay_init(168);
    uart_init(115200);
    delay_ms(500);

#if SINGLE_PEAK_LOCK_TEST
    printf("single peak phase lock test boot\r\n");
#else
    printf("triple adc dual dds feedback test boot\r\n");
#endif
    TIM3_SampleClock_Init(SAMPLE_TIMER_ARR, SAMPLE_TIMER_PSC);
    printf("tim3 ok, fs=%.1fHz, fft_fs=%.1fHz\r\n", SAMPLE_RATE_HZ, FFT_FREQ_RATE_HZ);
    MY_ADC_Init();
    printf("adc ok\r\n");
    sample_init();
    printf("sample init ok, fft_len=%d\r\n", FFT_LENGTH);
    AD9833_Init();
    encoder_init();
    start_key_init();
    ST7735_Init();
    printf("ad9833 x2 init ok\r\n");
    printf("encoder ok, phase=%ddeg\r\n", g_phase_deg);
    printf("start key ok\r\n");
    printf("tft ok\r\n");
    AD9833_Reset(AD9833_DEV1);
    AD9833_Reset(AD9833_DEV2);
    screen_show_wait(1);

    while (1)
    {
        ui_changed = encoder_poll();
        if (g_app_state == APP_WAIT_START)
        {
            if (start_key_poll())
            {
                g_app_state = APP_RUNNING;
                g_run_start_tick = HAL_GetTick();
                dds_track_clear(&dds1);
                dds_track_clear(&dds2);
                phase_lock_clear(&phase1);
                phase_lock_clear(&phase2);
                g_screen_run_full_refresh = 1;
                screen_tick = 0;
                debug_tick = 0;
                printf("start pressed, run begin, phase=%ddeg\r\n", g_phase_deg);
            }
            if (ui_changed)
            {
                screen_show_wait(0);
            }
            delay_ms(10);
            continue;
        }

        if (start_key_poll())
        {
            g_app_state = APP_WAIT_START;
            AD9833_Reset(AD9833_DEV1);
            AD9833_Reset(AD9833_DEV2);
            printf("re-arm to wait state\r\n");
            g_screen_run_full_refresh = 1;
            screen_show_wait(1);
            delay_ms(50);
            continue;
        }

        if (ui_changed)
        {
            g_screen_run_full_refresh = 1;
        }

        debug_due = ((HAL_GetTick() - debug_tick) >= DEBUG_PRINT_PERIOD_MS) ? 1 : 0;
        if (debug_due)
        {
            printf("sample start\r\n");
        }
        sample_start_frame();
        wait_cnt = 0;
        while (!sample_ready)
        {
            if (start_key_poll())
            {
                g_app_state = APP_WAIT_START;
                AD9833_Reset(AD9833_DEV1);
                AD9833_Reset(AD9833_DEV2);
                printf("re-arm to wait state\r\n");
                g_screen_run_full_refresh = 1;
                screen_show_wait(1);
                delay_ms(50);
                break;
            }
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

        if (g_app_state == APP_WAIT_START)
        {
            continue;
        }

        fft_app_run_complex_from_adc_u16(adc_buf, fft_in_complex_buf, fft_mag_buf, FFT_LENGTH);
        fft_app_run_complex_from_adc_u16(adc_fb1_buf, fft_fb_complex_buf, fft_fb_mag_buf, FFT_LENGTH);
        fft_app_run_complex_from_adc_u16(adc_fb2_buf, fft_fb2_complex_buf, fft_fb2_mag_buf, FFT_LENGTH);
        fft_app_find_two_peaks(fft_mag_buf, FFT_LENGTH, &peak1, &peak2);

#if SINGLE_PEAK_LOCK_TEST
#if USE_LOWEST_PEAK_TEST
        peak1 = fft_app_find_lowest_significant_peak(fft_mag_buf, FFT_LENGTH);
#else
        peak1 = fft_app_find_peak_index(fft_mag_buf, FFT_LENGTH);
#endif
        peak2 = 0;
#endif

        freq1 = fft_app_refine_peak_freq(fft_mag_buf, peak1);
        dds_freq1 = quantize_freq_hz(freq1);
#if SINGLE_PEAK_LOCK_TEST
        freq2 = 0.0f;
        dds_freq2 = 0.0f;
#else
        freq2 = fft_app_refine_peak_freq(fft_mag_buf, peak2);
        dds_freq2 = quantize_freq_hz(freq2);
#endif
        mag1 = fft_mag_buf[peak1];
#if SINGLE_PEAK_LOCK_TEST
        mag2 = 0.0f;
#else
        mag2 = fft_mag_buf[peak2];
#endif
        fb1_mag = fft_fb_mag_buf[peak1];
        fb1_peak = fft_app_find_peak_index(fft_fb_mag_buf, FFT_LENGTH);
        fb1_peak_freq = fft_app_refine_peak_freq(fft_fb_mag_buf, fb1_peak);
        fb1_peak_mag = fft_fb_mag_buf[fb1_peak];
        fb2_mag = fft_fb2_mag_buf[peak2];
        fb2_peak = fft_app_find_peak_index(fft_fb2_mag_buf, FFT_LENGTH);
        fb2_peak_freq = fft_app_refine_peak_freq(fft_fb2_mag_buf, fb2_peak);
        fb2_peak_mag = fft_fb2_mag_buf[fb2_peak];
        type1 = wave_classify(freq1, mag1, &ratio1);
#if SINGLE_PEAK_LOCK_TEST
        type2 = WAVE_UNKNOWN;
        ratio2 = 0.0f;
#else
        type2 = wave_classify(freq2, mag2, &ratio2);
#endif
        harmonic_phase_mode = 0;
        harmonic_n = 0;
        if ((type1 == WAVE_SINE) && (type2 == WAVE_SINE))
        {
            harmonic_phase_mode = get_harmonic_multiple(dds_freq1, dds_freq2, &harmonic_n);
        }

        phase_lock_reset_for_target(&phase1, dds_freq1);
#if !SINGLE_PEAK_LOCK_TEST
        phase_lock_reset_for_target(&phase2, dds_freq2);
#endif

#if SINGLE_PEAK_LOCK_TEST
        dds_write_freq2 = 0.0f;
#else
        dds_write_freq2 = dds_freq2;
#endif
        dds_write_freq1 = dds_freq1 + DDS1_MANUAL_OFFSET_HZ + phase1.freq_trim_hz;
        dds_write_freq2 += DDS2_MANUAL_OFFSET_HZ + phase2.freq_trim_hz;

#if SINGLE_PEAK_LOCK_TEST
        dds_track_apply(&dds1, AD9833_DEV1, dds_write_freq1, wave_type_to_dds_mode(type1));
#else
        dds_track_apply(&dds1, AD9833_DEV1, dds_write_freq1, wave_type_to_dds_mode(type1));
#endif
#if !SINGLE_PEAK_LOCK_TEST
        dds_track_apply(&dds2, AD9833_DEV2, dds_write_freq2, wave_type_to_dds_mode(type2));
#endif
        phase_in1 = fft_app_get_phase_rad(fft_in_complex_buf, peak1);
        phase_fb1 = fft_app_get_phase_rad(fft_fb_complex_buf, peak1);
        phase1_locked = dds_phase_lock_apply(&phase1, AD9833_DEV1, phase_in1, phase_fb1,
                                             0.0f, freq1 - fb1_peak_freq, fb1_mag,
                                             1);
        phase_in2 = fft_app_get_phase_rad(fft_in_complex_buf, peak2);
        phase_fb2 = fft_app_get_phase_rad(fft_fb2_complex_buf, peak2);
        if (harmonic_phase_mode)
        {
            phase2_locked = dds_harmonic_phase_lock_apply(&phase2,
                                                          AD9833_DEV2,
                                                          phase_fb1,
                                                          phase_fb2,
                                                          harmonic_n,
                                                          PHASE_SET_SIGN * phase_setting_to_output_rad(g_phase_deg, harmonic_n),
                                                          freq2 - fb2_peak_freq,
                                                          fb2_mag,
                                                          1);
        }
        else
        {
            phase2_locked = dds_phase_lock_apply(&phase2, AD9833_DEV2, phase_in2, phase_fb2,
                                                 0.0f, freq2 - fb2_peak_freq, fb2_mag,
                                                 1);
        }

        if (g_screen_run_full_refresh ||
            (SCREEN_RUN_PERIODIC_UPDATE && ((HAL_GetTick() - screen_tick) >= 2000U)))
        {
            screen_tick = HAL_GetTick();
            screen_show_run(freq1, type1, phase1_locked, freq2, type2, phase2_locked);
        }

#if SINGLE_PEAK_LOCK_TEST
        if (debug_due)
        {
            printf("p=%d, fm=%.2fHz, fd=%.2fHz, ft=%.2fHz, m=%.1f, r=%.3f, t=%s, ",
                   peak1, freq1, dds_freq1, dds_write_freq1, mag1, ratio1, wave_type_name(type1));
            printf("fbp=%d, fbf=%.2fHz, fbm=%.1f, fb@p=%.1f, e1=%.1fdeg, trim=%.3fHz, pw=%.0f, phi=%ddeg, lock1=%d\r\n",
                   fb1_peak, fb1_peak_freq, fb1_peak_mag, fb1_mag,
                   phase1.last_err_deg, phase1.freq_trim_hz, phase1.phase_word, g_phase_deg, phase1_locked);
        }
#else
        if (debug_due)
        {
            printf("p1=%d, fm1=%.2fHz, fd1=%.2fHz, ft1=%.2fHz, m1=%.1f, r1=%.3f, t1=%s, ",
                   peak1, freq1, dds_freq1, dds_write_freq1, mag1, ratio1, wave_type_name(type1));
            printf("fb1p=%d, fbf1=%.2fHz, fbm1=%.1f, fb1@p=%.1f, e1=%.1fdeg, trim1=%.3fHz, pw1=%.0f, lock1=%d, ",
                   fb1_peak, fb1_peak_freq, fb1_peak_mag, fb1_mag,
                   phase1.last_err_deg, phase1.freq_trim_hz, phase1.phase_word, phase1_locked);
            printf("p2=%d, fm2=%.2fHz, fd2=%.2fHz, ft2=%.2fHz, m2=%.1f, r2=%.3f, t2=%s, ",
                   peak2, freq2, dds_freq2, dds_write_freq2, mag2, ratio2, wave_type_name(type2));
            printf("fb2p=%d, fbf2=%.2fHz, fbm2=%.1f, fb2@p=%.1f, e2=%.1fdeg, trim2=%.3fHz, pw2=%.0f, phi=%ddeg, pm=%d, n=%d, lock2=%d\r\n",
                   fb2_peak, fb2_peak_freq, fb2_peak_mag, fb2_mag,
                   phase2.last_err_deg, phase2.freq_trim_hz, phase2.phase_word, g_phase_deg,
                   harmonic_phase_mode, harmonic_n, phase2_locked);
        }
#endif
        if (debug_due)
        {
            debug_tick = HAL_GetTick();
        }

        delay_ms(LOOP_IDLE_DELAY_MS);
    }
}
