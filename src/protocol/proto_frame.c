/**
 * @file    proto_frame.c
 * @brief   Frame encode/decode with CRC-16, and COBS.
 */

#include <string.h>

#include <zephyr/sys/crc.h>

#include "proto_frame.h"
#include "sismo_le.h"

#define PROTO_CRC16_SEED   (0xFFFFU)
#define COBS_MAX_CODE      (0xFFU)

/* ---- Private helpers --------------------------------------------------- */

static proto_frame_status_t prv_parse(const uint8_t *buf, size_t len,
                                      size_t hdr_len, proto_frame_t *frame)
{
    uint16_t flen;
    uint16_t crc;

    if ((buf == NULL) || (frame == NULL))
    {
        return PROTO_FRAME_ERR_PARAM;
    }
    if (len < (hdr_len + PROTO_CRC_LEN))
    {
        return PROTO_FRAME_ERR_LEN;
    }

    flen = le_get_u16(&buf[0]);
    if (((size_t)flen != len) || (len > (size_t)PROTO_MAX_FRAME_LEN))
    {
        return PROTO_FRAME_ERR_LEN;
    }

    crc = le_get_u16(&buf[len - PROTO_CRC_LEN]);
    if (crc != proto_crc16(buf, len - PROTO_CRC_LEN))
    {
        return PROTO_FRAME_ERR_CRC;
    }

    frame->id          = buf[2];
    frame->seq         = buf[3];
    frame->status      = (hdr_len == PROTO_RSP_HDR_LEN) ? buf[4] : 0U;
    frame->payload     = &buf[hdr_len];
    frame->payload_len = (uint16_t)(len - hdr_len - PROTO_CRC_LEN);
    return PROTO_FRAME_OK;
}

/* ---- Public API -------------------------------------------------------- */

uint16_t proto_crc16(const uint8_t *buf, size_t len)
{
    return crc16_itu_t(PROTO_CRC16_SEED, buf, len);
}

proto_frame_status_t proto_frame_parse_request(const uint8_t *buf, size_t len,
                                               proto_frame_t *frame)
{
    return prv_parse(buf, len, PROTO_REQ_HDR_LEN, frame);
}

proto_frame_status_t proto_frame_parse_response(const uint8_t *buf,
                                                size_t len,
                                                proto_frame_t *frame)
{
    return prv_parse(buf, len, PROTO_RSP_HDR_LEN, frame);
}

proto_frame_status_t proto_frame_build_request(uint8_t *buf, size_t cap,
                                               uint8_t id, uint8_t seq,
                                               const uint8_t *payload,
                                               uint16_t payload_len,
                                               size_t *out_len)
{
    size_t len = (size_t)payload_len + PROTO_REQ_OVERHEAD;

    if ((buf == NULL) || (out_len == NULL) || (len > cap) ||
        (len > (size_t)PROTO_MAX_FRAME_LEN) ||
        ((payload == NULL) && (payload_len > 0U)))
    {
        return PROTO_FRAME_ERR_PARAM;
    }

    le_put_u16(&buf[0], (uint16_t)len);
    buf[2] = id;
    buf[3] = seq;
    if (payload_len > 0U)
    {
        (void)memmove(&buf[PROTO_REQ_HDR_LEN], payload, (size_t)payload_len);
    }
    le_put_u16(&buf[len - PROTO_CRC_LEN],
               proto_crc16(buf, len - PROTO_CRC_LEN));
    *out_len = len;
    return PROTO_FRAME_OK;
}

proto_frame_status_t proto_frame_finish(uint8_t *buf, size_t cap, uint8_t id,
                                        uint8_t seq, uint8_t status,
                                        uint16_t payload_len,
                                        size_t *out_len)
{
    size_t len = (size_t)payload_len + PROTO_RSP_OVERHEAD;

    if ((buf == NULL) || (out_len == NULL) || (len > cap) ||
        (len > (size_t)PROTO_MAX_FRAME_LEN))
    {
        return PROTO_FRAME_ERR_PARAM;
    }

    le_put_u16(&buf[0], (uint16_t)len);
    buf[2] = id;
    buf[3] = seq;
    buf[4] = status;
    le_put_u16(&buf[len - PROTO_CRC_LEN],
               proto_crc16(buf, len - PROTO_CRC_LEN));
    *out_len = len;
    return PROTO_FRAME_OK;
}

proto_frame_status_t proto_cobs_encode(const uint8_t *in, size_t len,
                                       uint8_t *out, size_t cap,
                                       size_t *out_len)
{
    size_t  i;
    size_t  o = 1U;       /* next output byte */
    size_t  code_pos = 0U; /* where the current block's code goes */
    uint8_t code = 1U;

    if (((in == NULL) && (len > 0U)) || (out == NULL) || (out_len == NULL) ||
        (cap == 0U))
    {
        return PROTO_FRAME_ERR_PARAM;
    }

    for (i = 0U; i < len; i++)
    {
        if (in[i] != 0U)
        {
            if (o >= cap)
            {
                return PROTO_FRAME_ERR_PARAM;
            }
            out[o] = in[i];
            o++;
            code++;
        }
        if ((in[i] == 0U) || (code == COBS_MAX_CODE))
        {
            out[code_pos] = code;
            code     = 1U;
            code_pos = o;
            /* Start a new block, unless a full block ended the input. */
            if ((in[i] == 0U) || ((i + 1U) < len))
            {
                if (o >= cap)
                {
                    return PROTO_FRAME_ERR_PARAM;
                }
                o++;
            }
        }
    }
    if (code_pos < o)
    {
        out[code_pos] = code;
    }

    *out_len = o;
    return PROTO_FRAME_OK;
}

proto_frame_status_t proto_cobs_decode(const uint8_t *in, size_t len,
                                       uint8_t *out, size_t cap,
                                       size_t *out_len)
{
    size_t  i = 0U;
    size_t  o = 0U;
    size_t  n;
    uint8_t code;

    if (((in == NULL) && (len > 0U)) || ((out == NULL) && (cap > 0U)) ||
        (out_len == NULL))
    {
        return PROTO_FRAME_ERR_PARAM;
    }

    while (i < len)
    {
        code = in[i];
        i++;
        if (code == 0U)
        {
            return PROTO_FRAME_ERR_COBS;  /* delimiter inside a frame */
        }
        n = (size_t)code - 1U;
        if (((i + n) > len) || ((o + n) > cap))
        {
            return PROTO_FRAME_ERR_COBS;
        }
        (void)memcpy(&out[o], &in[i], n);
        o += n;
        i += n;
        if ((code != COBS_MAX_CODE) && (i < len))
        {
            if (o >= cap)
            {
                return PROTO_FRAME_ERR_COBS;
            }
            out[o] = 0U;
            o++;
        }
    }

    *out_len = o;
    return PROTO_FRAME_OK;
}

void proto_cobs_rx_init(proto_cobs_rx_t *rx, uint8_t *buf, size_t cap)
{
    rx->buf      = buf;
    rx->cap      = cap;
    rx->len      = 0U;
    rx->overflow = false;
}

bool proto_cobs_rx_feed(proto_cobs_rx_t *rx, uint8_t byte, size_t *frame_len)
{
    bool ready = false;

    if (byte == 0U)
    {
        if (!rx->overflow && (rx->len > 0U))
        {
            *frame_len = rx->len;
            ready = true;
        }
        rx->len      = 0U;
        rx->overflow = false;
    }
    else if (rx->len < rx->cap)
    {
        rx->buf[rx->len] = byte;
        rx->len++;
    }
    else
    {
        rx->overflow = true;
    }

    return ready;
}
