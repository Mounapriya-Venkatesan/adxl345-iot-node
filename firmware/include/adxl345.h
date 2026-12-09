/*
 * adxl345.h - driver for the Analog Devices ADXL345 3-axis accelerometer (SPI).
 * Register addresses and bit fields follow the ADXL345 data sheet.
 */
#ifndef ADXL345_H
#define ADXL345_H

#include <stdint.h>

#define ADXL345_REG_DEVID        0x00
#define ADXL345_REG_BW_RATE      0x2C
#define ADXL345_REG_POWER_CTL    0x2D
#define ADXL345_REG_INT_SOURCE   0x30
#define ADXL345_REG_DATA_FORMAT  0x31
#define ADXL345_REG_DATAX0       0x32   /* X0,X1,Y0,Y1,Z0,Z1 = 0x32..0x37 */

#define ADXL345_DEVID_VALUE      0xE5

#define ADXL345_SPI_READ         0x80   /* address byte bit 7: read */
#define ADXL345_SPI_MB           0x40   /* address byte bit 6: multiple-byte */

#define ADXL345_INT_DATA_READY   0x80
#define ADXL345_INT_OVERRUN      0x01
#define ADXL345_POWER_MEASURE    0x08
#define ADXL345_FMT_FULL_RES     0x08

/* range_code: 0=+-2g 1=+-4g 2=+-8g 3=+-16g. odr_code: BW_RATE rate code, 0x0F=3200 Hz. */
typedef struct {
    uint8_t range_code;
    uint8_t odr_code;
} adxl345_cfg_t;

uint8_t adxl345_read_reg(uint8_t reg);
void    adxl345_write_reg(uint8_t reg, uint8_t val);
int     adxl345_init(const adxl345_cfg_t *cfg);      /* 0 ok, -1 wrong DEVID */
void    adxl345_configure(const adxl345_cfg_t *cfg);
uint8_t adxl345_int_source(void);
void    adxl345_read_xyz(int16_t out[3]);
float   adxl345_mg_per_lsb(uint8_t range_code);
int     adxl345_is_saturated(const int16_t raw[3], uint8_t range_code);

#endif /* ADXL345_H */
