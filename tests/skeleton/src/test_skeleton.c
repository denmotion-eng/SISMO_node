/**
 * @file    test_skeleton.c
 * @brief   Skeleton test suite: checks the host test toolchain and the
 *          fixed-width type assumptions the log format will rely on.
 */

#include <stdint.h>

#include <zephyr/ztest.h>

ZTEST_SUITE(skeleton, NULL, NULL, NULL, NULL, NULL);

ZTEST(skeleton, test_fixed_width_types)
{
    zassert_equal(sizeof(int16_t), 2U, "int16_t must be 2 bytes");
    zassert_equal(sizeof(uint32_t), 4U, "uint32_t must be 4 bytes");
    zassert_equal(sizeof(uint64_t), 8U, "uint64_t must be 8 bytes");
}

ZTEST(skeleton, test_little_endian_host)
{
    const uint16_t value = 0x0201U;
    const uint8_t *bytes = (const uint8_t *) &value;

    /* The log stores samples little-endian; host and target must agree. */
    zassert_equal(bytes[0], 0x01U, "host is not little-endian");
}
