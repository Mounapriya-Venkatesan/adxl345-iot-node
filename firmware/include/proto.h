/*
 * proto.h - node <-> gateway serial protocol.
 *
 * Wire frame: COBS( payload || CRC-16/CCITT-FALSE little-endian ) || 0x00
 * The 0x00 delimiter lets a receiver resynchronise after any corrupted byte.
 * All multi-byte fields are little-endian. See docs/protocol.md.
 */
#ifndef PROTO_H
#define PROTO_H

#include <stddef.h>
#include <stdint.h>

#define PROTO_MAX_PAYLOAD 64
#define PROTO_MAX_WIRE    (PROTO_MAX_PAYLOAD + 2 + 2)

enum {
    MSG_CMD_PING       = 0x01,
    MSG_CMD_GET_INFO   = 0x02,
    MSG_CMD_SET_CONFIG = 0x03,
    MSG_CMD_START      = 0x04,
    MSG_CMD_QUIT       = 0x05,
    MSG_TELEMETRY      = 0x10,
    MSG_RSP_PONG       = 0x81,
    MSG_RSP_INFO       = 0x82,
    MSG_RSP_ACK        = 0x83,
    MSG_RSP_DONE       = 0x84
};

#define CMD_PROTO_VERSION     1
#define TELEM_FLAG_SATURATED  0x01
#define TELEM_FLAG_OVERRUN    0x02

#define ACK_OK                0
#define ACK_INVALID_ARG       1
#define ACK_SENSOR_FAULT      2

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len);
size_t   cobs_encode(const uint8_t *in, size_t len, uint8_t *out);
int      cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap);
size_t   proto_frame(const uint8_t *payload, size_t len, uint8_t *wire);

typedef struct {
    uint8_t buf[PROTO_MAX_WIRE + 8];
    size_t  n;
    int     overflow;
} proto_rx_t;

void proto_rx_init(proto_rx_t *rx);
/* Feed one received byte. Returns payload length (>0) when a valid frame
 * completes, 0 while accumulating, -1 on a bad frame (COBS, CRC, overflow). */
int  proto_rx_byte(proto_rx_t *rx, uint8_t byte, uint8_t *payload, size_t cap);

static inline void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static inline void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
static inline uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

#endif /* PROTO_H */
