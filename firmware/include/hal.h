/*
 * hal.h - hardware abstraction layer.
 *
 * The firmware in src/ only talks to hardware through these calls.
 * sim/hal_sim.c implements them on a host PC with a register-level ADXL345
 * model, so the same firmware code can be integrated and tested without a
 * board. A microcontroller port implements the same functions with its SPI
 * (mode 3, chip select held low for the whole transfer), UART and timer.
 */
#ifndef HAL_H
#define HAL_H

#include <stddef.h>
#include <stdint.h>

void     hal_init(int argc, char **argv);

/* One SPI transaction: CS low, clock out tx[0..len-1] while clocking in rx. */
void     hal_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len);

/* UART. getc blocks; returns -1 when the link is closed. TX is DMA-driven. */
int      hal_uart_getc(void);
void     hal_uart_write(const uint8_t *buf, size_t len);

uint32_t hal_millis(void);

/* Debug trace hook for raw samples (no-op on target). */
void     hal_trace_sample(int16_t x, int16_t y, int16_t z);

void     hal_shutdown(void);

#endif /* HAL_H */
