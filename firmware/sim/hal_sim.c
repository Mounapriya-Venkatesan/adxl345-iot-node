/*
 * hal_sim.c - host implementation of hal.h.
 *
 *   SPI  -> register-level ADXL345 model, on a virtual microsecond clock
 *           (2 MHz SCLK: 4 us per byte, plus 2 us chip-select overhead).
 *   UART -> stdin / stdout (the gateway or test harness sits on the other end).
 *   Interrupt load: before each SPI transaction, with probability preempt_p,
 *           the firmware is delayed by up to preempt_max_us (models ISR time
 *           from a radio stack or RTOS). Seeded, so runs are repeatable.
 *
 * Arguments (key=value): seed gx gy gz ax ay az f noise preempt_p
 *           preempt_max_us devid trace=<csv path>
 * On exit, one JSON line of instrumentation is written to stderr.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "adxl345_model.h"
#include "hal.h"

#define SPI_BYTE_US 4
#define SPI_CS_US   2

static adxl_model_t g_model;
static uint64_t g_now_us;
static uint64_t g_jitter_rng = 0x2545F4914F6CDD1DULL;
static double   g_preempt_p = 0.0;
static double   g_preempt_max_us = 0.0;
static FILE    *g_trace;

static struct {
    uint64_t spi_transactions;
    uint64_t samples_read;
    uint64_t torn_reads;
    uint64_t overrun_events;
    uint64_t preemptions;
} g_stats;

static int64_t g_lo_sample[3] = { -1, -1, -1 };

static double jitter_uniform(void)
{
    uint64_t x = g_jitter_rng;
    x ^= x << 13; x ^= x >> 7; x ^= x << 17;
    g_jitter_rng = x;
    return (double)(x >> 11) * (1.0 / 9007199254740992.0);
}

void hal_init(int argc, char **argv)
{
    uint64_t seed = 1;
    model_init(&g_model, 0);
    g_model.g_mg[2] = 1000.0;
    g_model.phase[0] = 0.0;
    g_model.phase[1] = 1.0;
    g_model.phase[2] = 2.0;
    g_model.freq_hz = 97.0;
    g_model.noise_mg = 4.0;
    g_model.devid = 0xE5;

    for (int i = 1; i < argc; i++) {
        char key[32];
        const char *eq = strchr(argv[i], '=');
        if (!eq || (size_t)(eq - argv[i]) >= sizeof key)
            continue;
        memcpy(key, argv[i], (size_t)(eq - argv[i]));
        key[eq - argv[i]] = '\0';
        const char *v = eq + 1;
        if      (!strcmp(key, "seed"))           seed = strtoull(v, NULL, 0);
        else if (!strcmp(key, "gx"))             g_model.g_mg[0] = atof(v);
        else if (!strcmp(key, "gy"))             g_model.g_mg[1] = atof(v);
        else if (!strcmp(key, "gz"))             g_model.g_mg[2] = atof(v);
        else if (!strcmp(key, "ax"))             g_model.amp_mg[0] = atof(v);
        else if (!strcmp(key, "ay"))             g_model.amp_mg[1] = atof(v);
        else if (!strcmp(key, "az"))             g_model.amp_mg[2] = atof(v);
        else if (!strcmp(key, "f"))              g_model.freq_hz = atof(v);
        else if (!strcmp(key, "noise"))          g_model.noise_mg = atof(v);
        else if (!strcmp(key, "preempt_p"))      g_preempt_p = atof(v);
        else if (!strcmp(key, "preempt_max_us")) g_preempt_max_us = atof(v);
        else if (!strcmp(key, "devid"))          g_model.devid = (uint8_t)strtoul(v, NULL, 0);
        else if (!strcmp(key, "trace"))          g_trace = fopen(v, "w");
    }
    g_model.rng = seed * 0x9E3779B97F4A7C15ULL + 1;
    g_jitter_rng ^= seed * 0xD1B54A32D192ED03ULL;
    if (!g_jitter_rng)
        g_jitter_rng = 1;
    if (g_trace)
        fprintf(g_trace, "t_us,x_lsb,y_lsb,z_lsb\n");
}

void hal_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (len == 0)
        return;
    if (g_preempt_p > 0.0 && jitter_uniform() < g_preempt_p) {
        g_now_us += (uint64_t)(jitter_uniform() * g_preempt_max_us);
        g_stats.preemptions++;
    }
    const uint64_t t0 = g_now_us;
    const uint8_t addr = tx[0];
    const int is_read = (addr & 0x80) != 0;
    const int multi = (addr & 0x40) != 0;
    const uint8_t reg = addr & 0x3F;

    /* State as of the first data byte. During a multiple-byte transfer the
     * device holds its data registers, so there is no update mid-transfer. */
    model_update(&g_model, t0 + SPI_BYTE_US);
    const int ovr_before = g_model.overrun;

    rx[0] = 0;
    for (size_t i = 1; i < len; i++) {
        const uint8_t r = multi ? (uint8_t)(reg + i - 1) : reg;
        if (is_read) {
            if (r >= 0x32 && r <= 0x37) {
                const int a = (r - 0x32) / 2;
                if ((r & 1) == 0) {
                    g_lo_sample[a] = g_model.last_k;
                } else {
                    if (g_lo_sample[a] != g_model.last_k)
                        g_stats.torn_reads++;
                    if (r == 0x37)
                        g_stats.samples_read++;
                }
            }
            rx[i] = model_read_reg(&g_model, r);
        } else {
            model_write_reg(&g_model, r, tx[i], t0);
            rx[i] = 0;
        }
    }
    if (is_read && reg == 0x30 && ovr_before)
        g_stats.overrun_events++;
    g_now_us = t0 + (uint64_t)len * SPI_BYTE_US + SPI_CS_US;
    g_stats.spi_transactions++;
}

int hal_uart_getc(void)
{
    unsigned char c;
    for (;;) {
        ssize_t r = read(STDIN_FILENO, &c, 1);
        if (r == 1)
            return c;
        if (r < 0 && errno == EINTR)
            continue;
        return -1;
    }
}

void hal_uart_write(const uint8_t *buf, size_t len)
{
    while (len) {
        ssize_t w = write(STDOUT_FILENO, buf, len);
        if (w < 0) {
            if (errno == EINTR)
                continue;
            return;
        }
        buf += w;
        len -= (size_t)w;
    }
}

uint32_t hal_millis(void)
{
    return (uint32_t)(g_now_us / 1000u);
}

void hal_trace_sample(int16_t x, int16_t y, int16_t z)
{
    if (g_trace)
        fprintf(g_trace, "%llu,%d,%d,%d\n", (unsigned long long)g_now_us, x, y, z);
}

void hal_shutdown(void)
{
    if (g_trace)
        fclose(g_trace);
    fprintf(stderr,
            "{\"virtual_time_us\": %llu, \"spi_transactions\": %llu, \"samples_read\": %llu, "
            "\"samples_generated\": %llu, \"torn_reads\": %llu, \"overrun_events\": %llu, "
            "\"preemptions\": %llu}\n",
            (unsigned long long)g_now_us, (unsigned long long)g_stats.spi_transactions,
            (unsigned long long)g_stats.samples_read,
            (unsigned long long)g_model.samples_generated,
            (unsigned long long)g_stats.torn_reads, (unsigned long long)g_stats.overrun_events,
            (unsigned long long)g_stats.preemptions);
}
