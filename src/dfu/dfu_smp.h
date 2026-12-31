/**
 * @file    dfu_smp.h
 * @brief   SMP tunnelled in the SISMO protocol (step 10b, docs/dfu.md 4):
 *          the MCUmgr transport behind DFU_SMP.
 *
 * One request at a time, from the protocol thread: the SMP packet goes to
 * MCUmgr's work queue and the caller waits for its reply.
 */

#ifndef DFU_SMP_H
#define DFU_SMP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Register the transport with MCUmgr. Call once at start-up. */
int32_t dfu_smp_init(void);

/**
 * Hand one SMP packet to MCUmgr and wait for its reply (proto_ops_t
 * dfu_smp). Returns 0 with the reply in rsp, -ENOMEM if no SMP buffer is
 * free, -E2BIG if the request or the reply does not fit, -ETIMEDOUT if
 * MCUmgr did not answer in time, or another negative errno.
 */
int32_t dfu_smp_request(void *ctx, const uint8_t *req, size_t len,
                        uint8_t *rsp, size_t cap, size_t *rsp_len);

#ifdef __cplusplus
}
#endif

#endif /* DFU_SMP_H */
