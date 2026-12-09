/*
 * adxl345.c - ADXL345 SPI driver.
 *
 * Two driver behaviours are kept so the v1.0 defects can be reproduced:
 *   FW_VERSION_MINOR == 0 : v1.0 (six single-byte data reads, 10-bit scale factor)
 *   FW_VERSION_MINOR >= 1 : v1.1 (one multiple-byte read, full-resolution scale factor)
 * See docs/root_cause_analysis.md.
 */
#include "adxl345.h"
#include "hal.h"

#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 1
#endif

uint8_t adxl345_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(ADXL345_SPI_READ | (reg & 0x3F)), 0x00 };
    uint8_t rx[2] = { 0, 0 };
    hal_spi_transfer(tx, rx, 2);
    return rx[1];
}

void adxl345_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val };
    uint8_t rx[2];
    hal_spi_transfer(tx, rx, 2);
}

void adxl345_configure(const adxl345_cfg_t *cfg)
{
    /* Configure in standby, then enter measurement mode. */
    adxl345_write_reg(ADXL345_REG_POWER_CTL, 0x00);
    adxl345_write_reg(ADXL345_REG_DATA_FORMAT,
                      (uint8_t)(ADXL345_FMT_FULL_RES | (cfg->range_code & 0x03)));
    adxl345_write_reg(ADXL345_REG_BW_RATE, (uint8_t)(cfg->odr_code & 0x0F));
    adxl345_write_reg(ADXL345_REG_POWER_CTL, ADXL345_POWER_MEASURE);
}

int adxl345_init(const adxl345_cfg_t *cfg)
{
    if (adxl345_read_reg(ADXL345_REG_DEVID) != ADXL345_DEVID_VALUE)
        return -1;
    adxl345_configure(cfg);
    return 0;
}

uint8_t adxl345_int_source(void)
{
    return adxl345_read_reg(ADXL345_REG_INT_SOURCE);
}

void adxl345_read_xyz(int16_t out[3])
{
    uint8_t b[6];
#if FW_VERSION_MINOR == 0
    /* v1.0: six separate single-byte reads. The sensor can update its data
     * registers between two of these reads, so the low and high byte of one
     * axis can come from different samples ("torn" read). */
    for (int i = 0; i < 6; i++)
        b[i] = adxl345_read_reg((uint8_t)(ADXL345_REG_DATAX0 + i));
#else
    /* v1.1: one multiple-byte read of all six data registers. The data sheet
     * recommends this: the device holds the registers for the whole transfer. */
    uint8_t tx[7] = { (uint8_t)(ADXL345_SPI_READ | ADXL345_SPI_MB | ADXL345_REG_DATAX0),
                      0, 0, 0, 0, 0, 0 };
    uint8_t rx[7];
    hal_spi_transfer(tx, rx, 7);
    for (int i = 0; i < 6; i++)
        b[i] = rx[i + 1];
#endif
    for (int a = 0; a < 3; a++)
        out[a] = (int16_t)((uint16_t)b[2 * a] | ((uint16_t)b[2 * a + 1] << 8));
}

float adxl345_mg_per_lsb(uint8_t range_code)
{
#if FW_VERSION_MINOR == 0
    /* v1.0: 10-bit-mode scale factor (3.9 mg/LSB doubled per range step).
     * Wrong here, because the driver sets FULL_RES. */
    return 3.9f * (float)(1u << (range_code & 0x03));
#else
    /* v1.1: with FULL_RES set the scale factor is 3.9 mg/LSB at every range. */
    (void)range_code;
    return 3.9f;
#endif
}

int adxl345_is_saturated(const int16_t raw[3], uint8_t range_code)
{
    /* Full resolution: 10 bits at +-2g up to 13 bits at +-16g. */
    const int32_t max = (1L << (9 + (range_code & 0x03))) - 1;
    const int32_t min = -(1L << (9 + (range_code & 0x03)));
    for (int a = 0; a < 3; a++)
        if (raw[a] >= max || raw[a] <= min)
            return 1;
    return 0;
}
