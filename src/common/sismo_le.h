/**
 * @file    sismo_le.h
 * @brief   Little-endian field access for the log and protocol formats.
 *
 * Formats are defined byte by byte (docs/log_format.md, docs/protocol.md),
 * never by casting packed structs, so the code does not depend on the
 * compiler's layout or on the host byte order.
 */

#ifndef SISMO_LE_H
#define SISMO_LE_H

#include <stdint.h>

static inline void le_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void le_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static inline void le_put_u64(uint8_t *p, uint64_t v)
{
    le_put_u32(&p[0], (uint32_t)(v & 0xFFFFFFFFULL));
    le_put_u32(&p[4], (uint32_t)(v >> 32U));
}

static inline void le_put_i16(uint8_t *p, int16_t v)
{
    le_put_u16(p, (uint16_t)v);
}

static inline void le_put_i32(uint8_t *p, int32_t v)
{
    le_put_u32(p, (uint32_t)v);
}

static inline void le_put_i64(uint8_t *p, int64_t v)
{
    le_put_u64(p, (uint64_t)v);
}

static inline uint16_t le_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8U));
}

static inline uint32_t le_get_u32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8U)
         | ((uint32_t)p[2] << 16U)
         | ((uint32_t)p[3] << 24U);
}

static inline uint64_t le_get_u64(const uint8_t *p)
{
    return (uint64_t)le_get_u32(&p[0])
         | ((uint64_t)le_get_u32(&p[4]) << 32U);
}

static inline int16_t le_get_i16(const uint8_t *p)
{
    return (int16_t)le_get_u16(p);
}

static inline int32_t le_get_i32(const uint8_t *p)
{
    return (int32_t)le_get_u32(p);
}

static inline int64_t le_get_i64(const uint8_t *p)
{
    return (int64_t)le_get_u64(p);
}

#endif /* SISMO_LE_H */
