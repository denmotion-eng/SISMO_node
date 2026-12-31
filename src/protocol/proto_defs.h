/**
 * @file    proto_defs.h
 * @brief   Command IDs and status codes (docs/protocol.md 4 and 5).
 */

#ifndef PROTO_DEFS_H
#define PROTO_DEFS_H

/* 2 (step 9b): SYNC_BEACON in 20 bytes only, REC_START and REC_START_ALL
 * with start_flags (docs/protocol.md 5.2 and 5.5).
 * 3 (step 10a): PAIR_OPEN, BOND_LIST, UNPAIR and USB_ONLY (docs/protocol.md
 * 5.8, docs/security.md 4).
 * 4 (step 10b): ENTER_DFU defined (DFU mode), DFU_SMP, REC_STATUS state 4
 * (docs/protocol.md 5.6, docs/dfu.md 5). */
#define PROTO_VERSION              (4U)

/* DFU_SMP (step 10b): largest SMP packet in one request, and DFU mode left
 * after this long without a DFU_SMP (docs/dfu.md 5). */
#define PROTO_DFU_SMP_MAX          (2048U)
#define PROTO_DFU_IDLE_MS          (600000U)

/* PAIR_OPEN window, seconds (step 10a). */
#define PROTO_PAIR_WINDOW_MAX_S    (600U)
/* BOND_LIST: bonds a node keeps (SEC-2), and an address entry's length. */
#define PROTO_BONDS_MAX            (3U)
#define PROTO_BT_ADDR_LEN          (7U)     /* u8[6] address, u8 type */
/* UNPAIR address type that means every bond. */
#define PROTO_UNPAIR_ALL           (0xFFU)
/* BOND_LIST link_security. */
#define PROTO_LINK_NONE            (0U)
#define PROTO_LINK_ENCRYPTED       (1U)
#define PROTO_LINK_BONDED          (2U)

/* SYNC_BEACON payload (20 bytes, step 9b). */
#define PROTO_BEACON_LEN           (20U)
#define PROTO_BEACON_SOURCE_GPS    (0x01U)
#define PROTO_BEACON_HOLDING       (0x02U)
#define PROTO_BEACON_QUEUE_TIME    (0x80U)

/* REC_START and REC_START_ALL start_flags (step 9b). */
#define PROTO_START_ALLOW_UNSYNCED (0x01U)
#define PROTO_START_FLAGS_KNOWN    (PROTO_START_ALLOW_UNSYNCED)

/* GET_TIME sync_state (step 9c). */
#define PROTO_SYNC_NONE            (0U)
#define PROTO_SYNC_ACQUIRING       (1U)
#define PROTO_SYNC_LOCKED          (2U)

/* ---- Command IDs ------------------------------------------------------- */

#define PROTO_CMD_GET_VERSION       (0x10U)
#define PROTO_CMD_GET_BATTERY       (0x11U)
#define PROTO_CMD_GET_ENVIRONMENT   (0x12U)
#define PROTO_CMD_SELF_TEST         (0x13U)

#define PROTO_CMD_REC_START         (0x20U)
#define PROTO_CMD_REC_START_ALL     (0x21U)
#define PROTO_CMD_REC_STOP          (0x22U)
#define PROTO_CMD_REC_STATUS        (0x23U)

#define PROTO_CMD_SESS_LIST         (0x30U)
#define PROTO_CMD_SESS_READ         (0x31U)
#define PROTO_CMD_SESS_READ_ABORT   (0x32U)
#define PROTO_CMD_SESS_ERASE        (0x33U)
#define PROTO_CMD_ERASE_ALL_PREPARE (0x34U)
#define PROTO_CMD_ERASE_ALL_CONFIRM (0x35U)

#define PROTO_CMD_GET_RATE          (0x40U)
#define PROTO_CMD_SET_RATE          (0x41U)
#define PROTO_CMD_GET_RANGE         (0x42U)
#define PROTO_CMD_SET_RANGE         (0x43U)
#define PROTO_CMD_GET_PREVIEW       (0x44U)
#define PROTO_CMD_SET_PREVIEW       (0x45U)
#define PROTO_CMD_GET_IDENTITY      (0x46U)
#define PROTO_CMD_SET_IDENTITY      (0x47U)

#define PROTO_CMD_SYNC_BEACON       (0x50U)
#define PROTO_CMD_GET_TIME          (0x51U)

#define PROTO_CMD_REBOOT            (0x60U)
#define PROTO_CMD_ENTER_DFU         (0x61U)
#define PROTO_CMD_DFU_SMP           (0x62U)

#define PROTO_CMD_PAIR_OPEN         (0x70U)
#define PROTO_CMD_BOND_LIST         (0x71U)
#define PROTO_CMD_UNPAIR            (0x72U)

#define PROTO_EVT_PREVIEW_FFT       (0xE0U)
#define PROTO_EVT_PREVIEW_RAW       (0xE1U)
#define PROTO_EVT_BULK_DATA         (0xE2U)
#define PROTO_EVT_BULK_END          (0xE3U)

/* ---- Status codes ------------------------------------------------------ */

#define PROTO_ST_OK                 (0x00U)
#define PROTO_ST_UNKNOWN_CMD        (0x01U)
#define PROTO_ST_BAD_LENGTH         (0x02U)
#define PROTO_ST_BAD_PARAM          (0x03U)
#define PROTO_ST_RECORDING          (0x04U)
#define PROTO_ST_NOT_RECORDING      (0x05U)
#define PROTO_ST_NOT_FOUND          (0x06U)
#define PROTO_ST_EXISTS             (0x07U)
#define PROTO_ST_FLASH_FULL         (0x08U)
#define PROTO_ST_FLASH_ERROR        (0x09U)
#define PROTO_ST_SENSOR_ERROR       (0x0AU)
#define PROTO_ST_UNSUPPORTED        (0x0BU)
#define PROTO_ST_BAD_CONFIRM        (0x0CU)
#define PROTO_ST_BUSY               (0x0DU)
#define PROTO_ST_NOT_SYNCED         (0x0EU)
#define PROTO_ST_INTERNAL           (0x0FU)
#define PROTO_ST_USB_ONLY           (0x10U)

/* ---- Constants --------------------------------------------------------- */

/** ERASE_ALL_CONFIRM code (its hex digits spell "ERAS" in ASCII). */
#define PROTO_ERASE_ALL_CODE        (0x45524153UL)

/** BULK_END reasons. */
#define PROTO_BULK_DONE             (0U)
#define PROTO_BULK_ABORTED          (1U)
#define PROTO_BULK_FLASH_ERROR      (2U)

/* A download whose transport takes no chunk for this long is cancelled
 * (host stopped reading, e.g. the PC tool was killed). No BULK_END is sent:
 * nobody is reading it. */
#define PROTO_BULK_STALL_MS         (5000U)

#endif /* PROTO_DEFS_H */
