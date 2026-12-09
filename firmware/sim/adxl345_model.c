#include <math.h>
#include "adxl345_model.h"

#define TWO_PI 6.283185307179586
#define FULL_RES_MG_PER_LSB 3.9

static uint64_t xorshift64(uint64_t *s)
{
    uint64_t x = *s;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *s = x;
    return x;
}

static double uniform01(uint64_t *s)
{
    return (double)(xorshift64(s) >> 11) * (1.0 / 9007199254740992.0);
}

static double gauss(uint64_t *s)
{
    double u1 = uniform01(s), u2 = uniform01(s);
    if (u1 < 1e-300)
        u1 = 1e-300;
    return sqrt(-2.0 * log(u1)) * cos(TWO_PI * u2);
}

void model_init(adxl_model_t *m, uint64_t seed)
{
    m->bw_rate = 0x0A;          /* reset value: 100 Hz */
    m->power_ctl = 0x00;
    m->data_format = 0x00;
    m->measuring = 0;
    m->t_measure_us = 0;
    m->last_k = -1;
    m->data_ready = 0;
    m->overrun = 0;
    m->data[0] = m->data[1] = m->data[2] = 0;
    m->rng = seed ? seed : 0x9E3779B97F4A7C15ULL;
    m->samples_generated = 0;
}

double model_odr_hz(const adxl_model_t *m)
{
    int code = m->bw_rate & 0x0F;
    if (code < 6)
        code = 6;
    return 3200.0 / (double)(1u << (15 - code));
}

static int16_t quantise(const adxl_model_t *m, double a_mg)
{
    const int range = m->data_format & 0x03;
    const int full_res = (m->data_format & 0x08) != 0;
    const double lsb = full_res ? FULL_RES_MG_PER_LSB : FULL_RES_MG_PER_LSB * (double)(1 << range);
    const int bits = full_res ? 10 + range : 10;
    const long max = (1L << (bits - 1)) - 1, min = -(1L << (bits - 1));
    long v = lround(a_mg / lsb);
    if (v > max) v = max;
    if (v < min) v = min;
    return (int16_t)v;
}

static void generate(adxl_model_t *m, int64_t k)
{
    const double period_us = 1e6 / model_odr_hz(m);
    const double t_s = ((double)m->t_measure_us + (double)(k + 1) * period_us) * 1e-6;
    for (int a = 0; a < 3; a++) {
        double v = m->g_mg[a] + m->amp_mg[a] * sin(TWO_PI * m->freq_hz * t_s + m->phase[a])
                 + m->noise_mg * gauss(&m->rng);
        m->data[a] = quantise(m, v);
    }
    m->samples_generated++;
}

void model_update(adxl_model_t *m, uint64_t t_us)
{
    if (!m->measuring || t_us < m->t_measure_us)
        return;
    const double period_us = 1e6 / model_odr_hz(m);
    const int64_t k = (int64_t)floor((double)(t_us - m->t_measure_us) / period_us) - 1;
    for (int64_t j = m->last_k + 1; j <= k; j++) {
        if (m->data_ready)
            m->overrun = 1;          /* new data replaced unread data */
        generate(m, j);
        m->data_ready = 1;
    }
    if (k > m->last_k)
        m->last_k = k;
}

uint8_t model_read_reg(adxl_model_t *m, uint8_t reg)
{
    switch (reg) {
    case 0x00: return m->devid;
    case 0x2C: return m->bw_rate;
    case 0x2D: return m->power_ctl;
    case 0x30: return (uint8_t)((m->data_ready ? 0x80 : 0x00) | (m->overrun ? 0x01 : 0x00));
    case 0x31: return m->data_format;
    default:
        if (reg >= 0x32 && reg <= 0x37) {
            const int a = (reg - 0x32) / 2;
            const uint16_t v = (uint16_t)m->data[a];
            m->data_ready = 0;       /* reading the data registers clears these */
            m->overrun = 0;
            return (reg & 1) ? (uint8_t)(v >> 8) : (uint8_t)(v & 0xFF);
        }
        return 0;
    }
    return 0;
}

void model_write_reg(adxl_model_t *m, uint8_t reg, uint8_t val, uint64_t t_us)
{
    switch (reg) {
    case 0x2C: m->bw_rate = val & 0x1F; break;
    case 0x31: m->data_format = val & 0xEF; break;
    case 0x2D: {
        const int measure = (val & 0x08) != 0;
        m->power_ctl = val;
        if (measure && !m->measuring) {
            m->measuring = 1;
            m->t_measure_us = t_us;
            m->last_k = -1;
            m->data_ready = 0;
            m->overrun = 0;
        } else if (!measure) {
            m->measuring = 0;
        }
        break;
    }
    default: break;
    }
}
