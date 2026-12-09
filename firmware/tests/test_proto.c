/*
 * test_proto.c - C unit tests for CRC-16, COBS and the frame receiver.
 */
#include <stdio.h>
#include <string.h>
#include "proto.h"

static int failures;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

static void test_crc_check_value(void)
{
    /* CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1. */
    CHECK(crc16_ccitt_false((const uint8_t *)"123456789", 9) == 0x29B1);
}

static void test_cobs_roundtrip(void)
{
    uint8_t in[200], enc[210], dec[210];
    unsigned seed = 7;
    for (int trial = 0; trial < 500; trial++) {
        size_t len = (size_t)(trial % 200);
        for (size_t i = 0; i < len; i++) {
            seed = seed * 1103515245u + 12345u;
            in[i] = (seed >> 16) % 4 == 0 ? 0 : (uint8_t)(seed >> 8);
        }
        size_t n = cobs_encode(in, len, enc);
        for (size_t i = 0; i < n; i++)
            CHECK(enc[i] != 0);
        int d = cobs_decode(enc, n, dec, sizeof dec);
        CHECK(d == (int)len);
        CHECK(memcmp(in, dec, len) == 0);
    }
}

static void test_frame_rx(void)
{
    uint8_t payload[] = { 0x10, 0x02, 0x00, 0x00, 0x05, 0x00, 0xFF };
    uint8_t wire[PROTO_MAX_WIRE], out[PROTO_MAX_PAYLOAD];
    size_t n = proto_frame(payload, sizeof payload, wire);
    CHECK(wire[n - 1] == 0x00);

    proto_rx_t rx;
    proto_rx_init(&rx);
    int got = 0;
    for (size_t i = 0; i < n; i++)
        got = proto_rx_byte(&rx, wire[i], out, sizeof out);
    CHECK(got == (int)sizeof payload);
    CHECK(memcmp(out, payload, sizeof payload) == 0);

    /* Corrupt one byte: frame must be rejected, next frame must still decode. */
    wire[3] ^= 0x04;
    for (size_t i = 0; i < n; i++)
        got = proto_rx_byte(&rx, wire[i], out, sizeof out);
    CHECK(got == -1);
    wire[3] ^= 0x04;
    for (size_t i = 0; i < n; i++)
        got = proto_rx_byte(&rx, wire[i], out, sizeof out);
    CHECK(got == (int)sizeof payload);
}

int main(void)
{
    test_crc_check_value();
    test_cobs_roundtrip();
    test_frame_rx();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("test_proto: all checks passed\n");
    return 0;
}
