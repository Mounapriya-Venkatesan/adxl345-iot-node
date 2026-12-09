/*
 * main.c - vibration monitoring node firmware.
 *
 * Waits for commands from the gateway over UART. On START it samples the
 * ADXL345 (data-ready polling), computes mean / RMS / peak per axis over a
 * 256-sample window, and sends one telemetry frame per window.
 *
 * Telemetry protocol version: v1 in firmware 1.0, v2 in firmware 1.1
 * (v2 adds a flags byte: saturation and overrun). docs/protocol.md has the layout.
 */
#include <math.h>
#include <stdint.h>
#include "adxl345.h"
#include "vib_features.h"
#include "hal.h"
#include "proto.h"

#define FW_VERSION_MAJOR 1
#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 1
#endif

#if FW_VERSION_MINOR == 0
#define TELEM_PROTO_VERSION 1
#else
#define TELEM_PROTO_VERSION 2
#endif

#define WINDOW_N 256

static adxl345_cfg_t g_cfg = { 0 /* +-2g */, 0x0D /* 800 Hz */ };
static uint16_t g_seq;
static uint16_t g_rx_errors;
static uint8_t  g_devid;
static int      g_sensor_ok;
static int      g_running = 1;
static float    g_buf[3][WINDOW_N];

static void send_payload(const uint8_t *p, size_t len)
{
    uint8_t wire[PROTO_MAX_WIRE];
    size_t n = proto_frame(p, len, wire);
    hal_uart_write(wire, n);
}

static uint16_t clamp_u16(float v)
{
    long r = lroundf(v);
    return (uint16_t)(r < 0 ? 0 : (r > 65535 ? 65535 : r));
}

static int16_t clamp_i16(float v)
{
    long r = lroundf(v);
    return (int16_t)(r < -32768 ? -32768 : (r > 32767 ? 32767 : r));
}

static void send_telemetry(uint32_t t_ms, uint8_t flags, const axis_features_t f[3])
{
    uint8_t p[PROTO_MAX_PAYLOAD];
    size_t i = 0;
    p[i++] = MSG_TELEMETRY;
    p[i++] = TELEM_PROTO_VERSION;
    put_u16(p + i, g_seq);            i += 2;
    put_u32(p + i, t_ms);             i += 4;
    p[i++] = g_cfg.range_code;
    p[i++] = g_cfg.odr_code;
    put_u16(p + i, WINDOW_N);         i += 2;
#if TELEM_PROTO_VERSION >= 2
    p[i++] = flags;
#else
    (void)flags;
#endif
    for (int a = 0; a < 3; a++) {
        put_u16(p + i, (uint16_t)clamp_i16(f[a].mean)); i += 2;
        put_u16(p + i, clamp_u16(f[a].rms));            i += 2;
        put_u16(p + i, clamp_u16(f[a].peak));           i += 2;
    }
    send_payload(p, i);
}

static void stream_windows(uint16_t count)
{
    const float mg_per_lsb = adxl345_mg_per_lsb(g_cfg.range_code);
    for (uint16_t w = 0; w < count; w++) {
        const uint32_t t_ms = hal_millis();
        uint8_t flags = 0;
        for (int i = 0; i < WINDOW_N; i++) {
            uint8_t src;
            do {
                src = adxl345_int_source();
            } while (!(src & ADXL345_INT_DATA_READY));
            if (src & ADXL345_INT_OVERRUN)
                flags |= TELEM_FLAG_OVERRUN;

            int16_t raw[3];
            adxl345_read_xyz(raw);
            if (adxl345_is_saturated(raw, g_cfg.range_code))
                flags |= TELEM_FLAG_SATURATED;
            hal_trace_sample(raw[0], raw[1], raw[2]);
            for (int a = 0; a < 3; a++)
                g_buf[a][i] = (float)raw[a] * mg_per_lsb;
        }
        axis_features_t f[3];
        for (int a = 0; a < 3; a++)
            features_compute(g_buf[a], WINDOW_N, &f[a]);
        send_telemetry(t_ms, flags, f);
        g_seq++;
    }
}

static void handle_command(const uint8_t *p, int len)
{
    uint8_t r[16];
    if (len < 2)
        return;

    switch (p[0]) {
    case MSG_CMD_PING:
        r[0] = MSG_RSP_PONG;
        r[1] = TELEM_PROTO_VERSION;
        send_payload(r, 2);
        break;

    case MSG_CMD_GET_INFO:
        r[0] = MSG_RSP_INFO;
        r[1] = TELEM_PROTO_VERSION;
        r[2] = FW_VERSION_MAJOR;
        r[3] = FW_VERSION_MINOR;
        r[4] = TELEM_PROTO_VERSION;
        r[5] = g_devid;
        put_u16(r + 6, g_rx_errors);
        send_payload(r, 8);
        break;

    case MSG_CMD_SET_CONFIG: {
        uint8_t status = ACK_OK;
        if (!g_sensor_ok)
            status = ACK_SENSOR_FAULT;
        else if (len < 4 || p[2] > 3 || p[3] < 0x06 || p[3] > 0x0F)
            status = ACK_INVALID_ARG;
        if (status == ACK_OK) {
            g_cfg.range_code = p[2];
            g_cfg.odr_code = p[3];
            adxl345_configure(&g_cfg);
        }
        r[0] = MSG_RSP_ACK;
        r[1] = TELEM_PROTO_VERSION;
        r[2] = MSG_CMD_SET_CONFIG;
        r[3] = status;
        r[4] = g_cfg.range_code;
        r[5] = g_cfg.odr_code;
        send_payload(r, 6);
        break;
    }

    case MSG_CMD_START: {
        uint16_t count = (len >= 4) ? get_u16(p + 2) : 0;
        uint16_t first = g_seq;
        if (!g_sensor_ok)
            count = 0;
        stream_windows(count);
        r[0] = MSG_RSP_DONE;
        r[1] = TELEM_PROTO_VERSION;
        put_u16(r + 2, first);
        put_u16(r + 4, count);
        send_payload(r, 6);
        break;
    }

    case MSG_CMD_QUIT:
        g_running = 0;
        break;

    default:
        if (g_rx_errors < 0xFFFF)
            g_rx_errors++;
        break;
    }
}

int main(int argc, char **argv)
{
    hal_init(argc, argv);
    g_devid = adxl345_read_reg(ADXL345_REG_DEVID);
    g_sensor_ok = (adxl345_init(&g_cfg) == 0);

    proto_rx_t rx;
    proto_rx_init(&rx);
    uint8_t payload[PROTO_MAX_PAYLOAD];

    while (g_running) {
        int c = hal_uart_getc();
        if (c < 0)
            break;
        int n = proto_rx_byte(&rx, (uint8_t)c, payload, sizeof payload);
        if (n < 0) {
            if (g_rx_errors < 0xFFFF)
                g_rx_errors++;
        } else if (n > 0) {
            handle_command(payload, n);
        }
    }
    hal_shutdown();
    return 0;
}
