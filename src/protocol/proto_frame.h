/**
 * @file    proto_frame.h
 * @brief   Frame encode/decode with CRC-16, and COBS for the USB byte
 *          stream (docs/protocol.md 2 and 3).
 *
 * Request  (host -> node): | len u16 | id | seq |        payload | crc16 |
 * Response (node -> host): | len u16 | id | seq | status | payload | crc16 |
 */

#ifndef PROTO_FRAME_H
#define PROTO_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_REQ_HDR_LEN       (4U)   /* len, id, seq               */
#define PROTO_RSP_HDR_LEN       (5U)   /* len, id, seq, status       */
#define PROTO_CRC_LEN           (2U)
#define PROTO_REQ_OVERHEAD      (PROTO_REQ_HDR_LEN + PROTO_CRC_LEN)
#define PROTO_RSP_OVERHEAD      (PROTO_RSP_HDR_LEN + PROTO_CRC_LEN)

/** Largest frame on any transport (USB: a whole log block per event). */
#define PROTO_MAX_FRAME_LEN     (4200U)

typedef enum
{
    PROTO_FRAME_OK        =  0,
    PROTO_FRAME_ERR_PARAM = -1,  /**< NULL pointer or buffer too small */
    PROTO_FRAME_ERR_LEN   = -2,  /**< len field inconsistent           */
    PROTO_FRAME_ERR_CRC   = -3,  /**< CRC mismatch                     */
    PROTO_FRAME_ERR_COBS  = -4   /**< Malformed COBS data              */
} proto_frame_status_t;

/** A parsed frame. payload points into the parsed buffer. */
typedef struct
{
    uint8_t        id;
    uint8_t        seq;
    uint8_t        status;       /**< Responses and events only */
    const uint8_t *payload;
    uint16_t       payload_len;
} proto_frame_t;

/** CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). */
uint16_t proto_crc16(const uint8_t *buf, size_t len);

/** Parse a host -> node frame (no status byte). */
proto_frame_status_t proto_frame_parse_request(const uint8_t *buf, size_t len,
                                               proto_frame_t *frame);

/** Parse a node -> host frame (with status byte). Used by tests and tools. */
proto_frame_status_t proto_frame_parse_response(const uint8_t *buf,
                                                size_t len,
                                                proto_frame_t *frame);

/** Build a host -> node frame. Used by tests and tools. */
proto_frame_status_t proto_frame_build_request(uint8_t *buf, size_t cap,
                                               uint8_t id, uint8_t seq,
                                               const uint8_t *payload,
                                               uint16_t payload_len,
                                               size_t *out_len);

/**
 * Finish a node -> host frame whose payload_len bytes are already at
 * buf + PROTO_RSP_HDR_LEN: write len, id, seq, status and the CRC.
 */
proto_frame_status_t proto_frame_finish(uint8_t *buf, size_t cap, uint8_t id,
                                        uint8_t seq, uint8_t status,
                                        uint16_t payload_len,
                                        size_t *out_len);

/**
 * COBS-encode len bytes (no 0x00 delimiter appended). Needs at most
 * len + len / 254 + 1 bytes.
 */
proto_frame_status_t proto_cobs_encode(const uint8_t *in, size_t len,
                                       uint8_t *out, size_t cap,
                                       size_t *out_len);

/** COBS-decode len bytes (delimiter not included). */
proto_frame_status_t proto_cobs_decode(const uint8_t *in, size_t len,
                                       uint8_t *out, size_t cap,
                                       size_t *out_len);

/** Accumulates a COBS byte stream into frames split at 0x00. */
typedef struct
{
    uint8_t *buf;
    size_t   cap;
    size_t   len;
    bool     overflow;
} proto_cobs_rx_t;

void proto_cobs_rx_init(proto_cobs_rx_t *rx, uint8_t *buf, size_t cap);

/**
 * Feed one received byte. Returns true when a delimiter ends a non-empty,
 * not overflowed frame: rx->buf then holds *frame_len encoded bytes, valid
 * until the next call. An overflowed frame is dropped at its delimiter.
 */
bool proto_cobs_rx_feed(proto_cobs_rx_t *rx, uint8_t byte, size_t *frame_len);

#ifdef __cplusplus
}
#endif

#endif /* PROTO_FRAME_H */
