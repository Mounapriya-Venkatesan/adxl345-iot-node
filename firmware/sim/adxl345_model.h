/*
 * adxl345_model.h - register-level behavioural model of the ADXL345 used by
 * the host HAL. Models: DEVID, BW_RATE, POWER_CTL, DATA_FORMAT (FULL_RES,
 * range), INT_SOURCE (DATA_READY, OVERRUN), data registers updated at the
 * output data rate, quantisation and clipping per range.
 */
#ifndef ADXL345_MODEL_H
#define ADXL345_MODEL_H

#include <stdint.h>

typedef struct {
    /* scenario: acceleration seen by the sensor, in mg */
    double   g_mg[3];        /* static part (gravity / tilt) */
    double   amp_mg[3];      /* sinusoidal vibration amplitude */
    double   phase[3];       /* rad */
    double   freq_hz;
    double   noise_mg;       /* white noise, RMS */
    uint8_t  devid;          /* 0xE5 for a real part; 0x00 models a dead bus */

    /* registers */
    uint8_t  bw_rate;
    uint8_t  power_ctl;
    uint8_t  data_format;

    /* internal state */
    int      measuring;
    uint64_t t_measure_us;
    int64_t  last_k;         /* index of newest generated sample */
    int      data_ready;
    int      overrun;
    int16_t  data[3];
    uint64_t rng;

    uint64_t samples_generated;
} adxl_model_t;

void    model_init(adxl_model_t *m, uint64_t seed);
void    model_update(adxl_model_t *m, uint64_t t_us);   /* advance to time t */
uint8_t model_read_reg(adxl_model_t *m, uint8_t reg);   /* no time advance */
void    model_write_reg(adxl_model_t *m, uint8_t reg, uint8_t val, uint64_t t_us);
double  model_odr_hz(const adxl_model_t *m);

#endif
