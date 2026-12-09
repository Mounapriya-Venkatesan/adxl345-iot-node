/*
 * proto.c - CRC-16, COBS framing and the receive state machine.
 */
#include <string.h>
#include "proto.h"

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;                 /* init 0xFFFF, poly 0x1021, no reflection */
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t r = 0, w = 1, code_idx = 0;
    uint8_t code = 1;
    while (r < len) {
        if (in[r] == 0) {
            out[code_idx] = code;
            code = 1;
            code_idx = w++;
            r++;
        } else {
            out[w++] = in[r++];
            if (++code == 0xFF) {
                out[code_idx] = code;
                code = 1;
                code_idx = w++;
            }
        }
    }
    out[code_idx] = code;
    return w;
}

int cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    size_t r = 0, w = 0;
    while (r < len) {
        uint8_t code = in[r++];
        if (code == 0)
            return -1;
        for (uint8_t i = 1; i < code; i++) {
            if (r >= len || w >= cap || in[r] == 0)
                return -1;
            out[w++] = in[r++];
        }
        if (code != 0xFF && r < len) {
            if (w >= cap)
                return -1;
            out[w++] = 0;
        }
    }
    return (int)w;
}

size_t proto_frame(const uint8_t *payload, size_t len, uint8_t *wire)
{
    uint8_t tmp[PROTO_MAX_PAYLOAD + 2];
    if (len > PROTO_MAX_PAYLOAD)
        return 0;
    memcpy(tmp, payload, len);
    put_u16(tmp + len, crc16_ccitt_false(payload, len));
    size_t n = cobs_encode(tmp, len + 2, wire);
    wire[n++] = 0x00;
    return n;
}

void proto_rx_init(proto_rx_t *rx)
{
    rx->n = 0;
    rx->overflow = 0;
}

int proto_rx_byte(proto_rx_t *rx, uint8_t byte, uint8_t *payload, size_t cap)
{
    if (byte != 0) {
        if (rx->n < sizeof rx->buf)
            rx->buf[rx->n++] = byte;
        else
            rx->overflow = 1;
        return 0;
    }

    int ret;
    if (rx->overflow) {
        ret = -1;
    } else if (rx->n == 0) {
        ret = 0;                           /* empty frame between delimiters */
    } else {
        uint8_t tmp[sizeof rx->buf];
        int d = cobs_decode(rx->buf, rx->n, tmp, sizeof tmp);
        if (d < 3 || (size_t)(d - 2) > cap ||
            crc16_ccitt_false(tmp, (size_t)(d - 2)) != get_u16(tmp + d - 2)) {
            ret = -1;
        } else {
            memcpy(payload, tmp, (size_t)(d - 2));
            ret = d - 2;
        }
    }
    rx->n = 0;
    rx->overflow = 0;
    return ret;
}
