/**
 * @file    bench_shell.c
 * @brief   Bench commands on the serial console (step 6 testing).
 *
 * Not the node's command protocol (USB in step 7, BLE in step 8): only a
 * way to drive and check recording on the DK from a terminal.
 *
 *   rec start [seconds] [name] | rec stop | rec status
 *   sess list | sess verify <id> | sess erase <id> | sess erase_all yes
 *   logflash stats [reset] | logflash bench [n4k] [n64k]
 *   samp status
 *   usbtx <n>   (step 7: n raw bytes to the protocol USB port)
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "log_flash_zephyr.h"
#include "log_format.h"
#include "log_store.h"
#include "recorder.h"
#include "sampling.h"
#include "ts_capture.h"
#include "usb_transport.h"

#define BENCH_MAX_FIT     (2048U)   /* blocks kept for the residual check */
#define BENCH_BIG_BLOCKS  (16U)

static uint8_t  s_buf[LOG_BLOCK_SIZE] __aligned(4);
static uint32_t s_fit_idx[BENCH_MAX_FIT];
static int64_t  s_fit_t0[BENCH_MAX_FIT];

/* ---- rec --------------------------------------------------------------- */

static int cmd_rec_start(const struct shell *sh, size_t argc, char **argv)
{
    uint32_t dur = (argc > 1) ? (uint32_t)strtoul(argv[1], NULL, 10) : 0U;
    uint32_t id  = 0U;
    int32_t  rc  = recorder_start(dur, (argc > 2) ? argv[2] : NULL, &id);

    if (rc == LOG_OK)
    {
        shell_print(sh, "recording session %u", id);
    }
    else
    {
        shell_error(sh, "start failed (%d)", rc);
    }
    return 0;
}

static int cmd_rec_stop(const struct shell *sh, size_t argc, char **argv)
{
    int32_t rc = recorder_stop();

    (void)argc;
    (void)argv;
    if (rc != LOG_OK)
    {
        shell_error(sh, "stop failed (%d)", rc);
    }
    return 0;
}

static int cmd_rec_status(const struct shell *sh, size_t argc, char **argv)
{
    recorder_status_t s;

    (void)argc;
    (void)argv;
    recorder_status(&s);
    shell_print(sh, "%s session %u: %u blocks, %u samples, %u gaps, "
                "dropped %u, end flags 0x%02X",
                s.recording ? "RECORDING" : "idle", s.session_id, s.blocks,
                s.samples, s.gaps, s.dropped, s.end_flags);
    shell_print(sh, "queue max %u / %u chunks, longest chunk store %u us",
                s.queue_max, s.queue_depth, s.append_max_us);
    shell_print(sh, "free %u blocks, %u erased ahead, erase-ahead %s, "
                "last error %d", s.free_blocks, s.erased_ahead,
                s.prepare_done ? "done" : "running", s.last_error);
    return 0;
}

/* ---- log --------------------------------------------------------------- */

static int cmd_log_list(const struct shell *sh, size_t argc, char **argv)
{
    log_store_t         *st = recorder_lock();
    const log_session_t *s;
    uint8_t              n  = log_store_session_count(st);
    uint8_t              i;
    char                 name[LOG_SESSION_NAME_LEN + 1U];

    (void)argc;
    (void)argv;
    shell_print(sh, "%u sessions, %u free blocks, next ID %u", n,
                log_store_free_blocks(st), log_index_next_id(&st->index));
    for (i = 0U; i < n; i++)
    {
        s = log_store_session_at(st, i);
        (void)memcpy(name, s->name, LOG_SESSION_NAME_LEN);
        name[LOG_SESSION_NAME_LEN] = '\0';
        shell_print(sh, "  id %u: blocks %u..%u (%u), %u samples, %u Hz, "
                    "range %u, end 0x%02X%s '%s'", s->session_id,
                    s->first_block, s->first_block + s->block_count - 1U,
                    s->block_count, s->sample_count, s->rate_hz, s->range,
                    s->end_flags, s->closed ? "" : " OPEN", name);
    }
    recorder_unlock();
    return 0;
}

/*
 * Read every block of a session and check it: CRC, session, seq, sample
 * index continuity, SESSION_END on the last block. Then fit t0 against
 * the sample index: the slope gives the real rate, the residuals the
 * timestamp jitter.
 */
static int cmd_log_verify(const struct shell *sh, size_t argc, char **argv)
{
    log_store_t         *st;
    const log_session_t *s;
    log_block_hdr_t      h;
    uint32_t             id;
    uint32_t             b;
    uint32_t             first;
    uint32_t             count;
    uint32_t             ok = 0U, bad_crc = 0U, bad_seq = 0U;
    uint32_t             gap_flags = 0U, lost = 0U, samples = 0U;
    uint32_t             next_idx = 0U, kept = 0U;
    bool                 end_flag = false;
    double               sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    double               x, y, n, slope = 0.0, icpt = 0.0, r, rmax = 0.0;
    uint32_t             i, q, qa, qb;

    if (argc < 2)
    {
        shell_error(sh, "usage: sess verify <id>");
        return 0;
    }
    id = (uint32_t)strtoul(argv[1], NULL, 10);

    st = recorder_lock();
    if (st->recording)
    {
        recorder_unlock();
        shell_error(sh, "stop the recording first");
        return 0;
    }
    s = log_store_session_find(st, id);
    if (s == NULL)
    {
        recorder_unlock();
        shell_error(sh, "no session %u", id);
        return 0;
    }
    first = s->first_block;
    count = s->block_count;

    for (b = first; b < (first + count); b++)
    {
        if ((log_store_read_block(st, b, s_buf) != LOG_OK) ||
            (log_block_check(s_buf, &h) != LOG_OK))
        {
            bad_crc++;
            continue;
        }
        if ((h.session_id != id) || (h.seq != (b - first)))
        {
            bad_seq++;
            continue;
        }
        if ((ok > 0U) && (h.sample_index != next_idx))
        {
            lost += h.sample_index - next_idx;
        }
        if ((h.flags & LOG_FLAG_GAP) != 0U)
        {
            gap_flags++;
        }
        end_flag  = ((h.flags & LOG_FLAG_SESSION_END) != 0U);
        next_idx  = h.sample_index + (uint32_t)h.sample_count;
        samples  += (uint32_t)h.sample_count;
        if (kept < BENCH_MAX_FIT)
        {
            s_fit_idx[kept] = h.sample_index;
            s_fit_t0[kept]  = h.t0_us;
            kept++;
        }
        ok++;
    }
    recorder_unlock();

    shell_print(sh, "session %u: %u blocks read, %u ok, %u bad CRC, %u bad "
                "seq, %u samples, %u GAP flags, %u samples missing, last "
                "block SESSION_END %s", id, count, ok, bad_crc, bad_seq,
                samples, gap_flags, lost, end_flag ? "yes" : "NO");

    if (kept >= 2U)
    {
        /* Least squares t0 = icpt + slope * index, relative to block 0. */
        for (i = 0U; i < kept; i++)
        {
            x = (double)(s_fit_idx[i] - s_fit_idx[0]);
            y = (double)(s_fit_t0[i] - s_fit_t0[0]);
            sx += x; sy += y; sxx += x * x; sxy += x * y;
        }
        n     = (double)kept;
        slope = ((n * sxy) - (sx * sy)) / ((n * sxx) - (sx * sx));
        icpt  = (sy - (slope * sx)) / n;
        for (i = 0U; i < kept; i++)
        {
            x = (double)(s_fit_idx[i] - s_fit_idx[0]);
            y = (double)(s_fit_t0[i] - s_fit_t0[0]);
            r = y - (icpt + (slope * x));
            if (r < 0.0)
            {
                r = -r;
            }
            if (r > rmax)
            {
                rmax = r;
            }
        }
        shell_print(sh, "fit over %u blocks: rate %.3f Hz, max |t0 "
                    "residual| %.1f us, span %.3f s", kept,
                    1.0e6 / slope, rmax,
                    (double)(s_fit_t0[kept - 1U] - s_fit_t0[0]) / 1.0e6);
    }

    if (kept >= 8U)
    {
        /* Local jitter, blind to slow rate drift: each block t0 against
         * the line through its two neighbours. */
        rmax = 0.0;
        for (i = 1U; (i + 1U) < kept; i++)
        {
            x = (double)(s_fit_idx[i] - s_fit_idx[i - 1U]) /
                (double)(s_fit_idx[i + 1U] - s_fit_idx[i - 1U]);
            r = (double)(s_fit_t0[i] - s_fit_t0[i - 1U]) -
                (x * (double)(s_fit_t0[i + 1U] - s_fit_t0[i - 1U]));
            r = (r < 0.0) ? -r : r;
            rmax = (r > rmax) ? r : rmax;
        }
        shell_print(sh, "local jitter (t0 vs neighbours): max %.1f us", rmax);

        /* Rate per quarter of the session: shows real rate drift. */
        for (q = 0U; q < 4U; q++)
        {
            qa = (q * (kept - 1U)) / 4U;
            qb = ((q + 1U) * (kept - 1U)) / 4U;
            shell_print(sh, "  quarter %u: rate %.3f Hz", q + 1U,
                        ((double)(s_fit_idx[qb] - s_fit_idx[qa]) * 1.0e6) /
                        (double)(s_fit_t0[qb] - s_fit_t0[qa]));
        }
    }
    return 0;
}

static int cmd_log_erase(const struct shell *sh, size_t argc, char **argv)
{
    log_store_t *st;
    log_status_t rc;

    if (argc < 2)
    {
        shell_error(sh, "usage: sess erase <id>");
        return 0;
    }
    st = recorder_lock();
    rc = log_store_erase_session(st, (uint32_t)strtoul(argv[1], NULL, 10));
    recorder_unlock();
    recorder_prepare_again();
    shell_print(sh, "erase session: %d", (int)rc);
    return 0;
}

static int cmd_log_erase_all(const struct shell *sh, size_t argc,
                             char **argv)
{
    log_store_t *st;
    log_status_t rc;

    if ((argc < 2) || (strcmp(argv[1], "yes") != 0))
    {
        shell_error(sh, "usage: sess erase_all yes");
        return 0;
    }
    st = recorder_lock();
    rc = log_store_erase_all(st);
    recorder_unlock();
    recorder_prepare_again();
    shell_print(sh, "erase all: %d", (int)rc);
    return 0;
}

/* ---- flash ------------------------------------------------------------- */

static void prv_print_timing(const struct shell *sh, const char *what,
                             const log_flash_timing_t *t)
{
    uint32_t avg = (t->count == 0U) ? 0U :
                   (uint32_t)(t->total_us / (uint64_t)t->count);
    uint32_t kbs = (t->total_us == 0U) ? 0U :
                   (uint32_t)((t->bytes * 1000U) / t->total_us);

    shell_print(sh, "  %-9s n %6u  min %7u us  avg %7u us  max %7u us"
                "  %6u KB/s", what, t->count, t->min_us, avg, t->max_us,
                kbs);
}

static int cmd_flash_stats(const struct shell *sh, size_t argc, char **argv)
{
    log_flash_stats_t s;

    if ((argc > 1) && (strcmp(argv[1], "reset") == 0))
    {
        log_flash_zephyr_stats_reset();
        shell_print(sh, "flash stats cleared");
        return 0;
    }
    log_flash_zephyr_stats(&s);
    shell_print(sh, "flash %s, partition at 0x%06X, errors %u",
                log_flash_zephyr_device(), log_flash_zephyr_offset(),
                s.errors);
    prv_print_timing(sh, "erase 4K", &s.erase_4k);
    prv_print_timing(sh, "erase 64K", &s.erase_64k);
    prv_print_timing(sh, "program", &s.program);
    prv_print_timing(sh, "read", &s.read);
    return 0;
}

/*
 * Erase-time bench on free space only (never on a session): program each
 * sector or block with zeros, then erase it, so every erase has work to
 * do. Times go to the flash stats (cleared first).
 */
static int cmd_flash_bench(const struct shell *sh, size_t argc, char **argv)
{
    log_store_t       *st;
    const log_flash_t *f;
    uint32_t           n4  = (argc > 1) ? (uint32_t)strtoul(argv[1], NULL, 10)
                                        : 8U;
    uint32_t           n64 = (argc > 2) ? (uint32_t)strtoul(argv[2], NULL, 10)
                                        : 4U;
    uint32_t           b;
    uint32_t           k;
    uint32_t           j;
    uint32_t           ofs;
    int32_t            rc = 0;

    st = recorder_lock();
    if (st->recording)
    {
        recorder_unlock();
        shell_error(sh, "stop the recording first");
        return 0;
    }
    f = st->flash;
    log_flash_zephyr_stats_reset();
    (void)memset(s_buf, 0x00, sizeof(s_buf));

    /* 4 KB sectors from the write pointer. */
    b = st->wp;
    for (k = 0U; (k < n4) && (b < st->log_blocks) && (rc == 0); k++, b++)
    {
        ofs = (LOG_FIRST_LOG_BLOCK + b) * LOG_BLOCK_SIZE;
        rc  = f->program(f->ctx, ofs, s_buf, LOG_BLOCK_SIZE);
        if (rc == 0)
        {
            rc = f->erase(f->ctx, ofs, LOG_BLOCK_SIZE);
        }
    }

    /* 64 KB blocks from the next 64 KB boundary. */
    while (((LOG_FIRST_LOG_BLOCK + b) % BENCH_BIG_BLOCKS) != 0U)
    {
        b++;
    }
    for (k = 0U; (k < n64) && ((b + BENCH_BIG_BLOCKS) <= st->log_blocks) &&
         (rc == 0); k++, b += BENCH_BIG_BLOCKS)
    {
        ofs = (LOG_FIRST_LOG_BLOCK + b) * LOG_BLOCK_SIZE;
        for (j = 0U; (j < BENCH_BIG_BLOCKS) && (rc == 0); j++)
        {
            rc = f->program(f->ctx, ofs + (j * LOG_BLOCK_SIZE), s_buf,
                            LOG_BLOCK_SIZE);
        }
        if (rc == 0)
        {
            rc = f->erase(f->ctx, ofs, BENCH_BIG_BLOCKS * LOG_BLOCK_SIZE);
        }
    }
    recorder_unlock();
    recorder_prepare_again();

    if (rc != 0)
    {
        shell_error(sh, "bench failed (%d)", rc);
    }
    return cmd_flash_stats(sh, 1, argv);
}

/* ---- samp -------------------------------------------------------------- */

static int cmd_samp_status(const struct shell *sh, size_t argc, char **argv)
{
    sampling_stats_t s;
    uint64_t         mhz;

    (void)argc;
    (void)argv;
    sampling_stats_get(&s);
    mhz = (s.rate_span_us == 0U) ? 0U :
          ((s.rate_samples * (uint64_t)TS_CAPTURE_HZ * 1000U) /
           s.rate_span_us);
    shell_print(sh, "edges %u, samples %llu, rate %u.%03u Hz, overruns %u, "
                "lost %u, missed edges %u, max FIFO %u",
                s.edges, (unsigned long long)s.samples,
                (unsigned int)(mhz / 1000U), (unsigned int)(mhz % 1000U),
                s.overruns, s.lost, s.missed_edges, s.max_entries);
    shell_print(sh, "loss events %u, stale edges %u, time steps %u, "
                "edge minus predicted %d .. %d us", s.lost_events,
                s.stale_edges, s.time_steps, (int)s.diff_min_us,
                (int)s.diff_max_us);
    return 0;
}

/* ---- usbtx (step 7 class test) ------------------------------------------ */

/* Writes exactly n bytes of a non-zero pattern (no frame, no 0x00) to the
 * protocol USB port, so the PC can check that transfers of any length,
 * 64-byte multiples included (zero-length packet), arrive without delay.
 * Only while the protocol is idle: it shares the TX ring with it. */
static int cmd_usb_tx(const struct shell *sh, size_t argc, char **argv)
{
    static uint8_t chunk[256];
    unsigned long  n;
    size_t         left;
    size_t         len;
    size_t         i;
    int32_t        rc = 0;

    (void)argc;
    n = strtoul(argv[1], NULL, 10);
    if ((n == 0UL) || (n > 65536UL))
    {
        shell_error(sh, "n: 1 .. 65536");
        return -EINVAL;
    }
    for (i = 0U; i < sizeof(chunk); i++)
    {
        chunk[i] = (uint8_t)(1U + (i % 255U));
    }
    for (left = (size_t)n; (left > 0U) && (rc == 0); left -= len)
    {
        len = MIN(left, sizeof(chunk));
        rc  = usb_transport_write(chunk, len, K_MSEC(1000));
    }
    shell_print(sh, "usbtx %lu bytes: %s", n, (rc == 0) ? "queued" : "timeout");
    return (rc == 0) ? 0 : -EIO;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_rec,
    SHELL_CMD_ARG(start, NULL, "start [seconds] [name]", cmd_rec_start, 1, 2),
    SHELL_CMD(stop, NULL, "stop the recording", cmd_rec_stop),
    SHELL_CMD(status, NULL, "recorder state", cmd_rec_status),
    SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_log,
    SHELL_CMD(list, NULL, "list sessions", cmd_log_list),
    SHELL_CMD_ARG(verify, NULL, "verify <id>", cmd_log_verify, 2, 0),
    SHELL_CMD_ARG(erase, NULL, "erase <id>", cmd_log_erase, 2, 0),
    SHELL_CMD_ARG(erase_all, NULL, "erase_all yes", cmd_log_erase_all, 2, 0),
    SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_flash,
    SHELL_CMD_ARG(stats, NULL, "stats [reset]", cmd_flash_stats, 1, 1),
    SHELL_CMD_ARG(bench, NULL, "bench [n4k] [n64k]", cmd_flash_bench, 1, 2),
    SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_samp,
    SHELL_CMD(status, NULL, "sampling counters", cmd_samp_status),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(rec, &sub_rec, "recording", NULL);
SHELL_CMD_REGISTER(sess, &sub_log, "sessions in the flash log", NULL);
SHELL_CMD_REGISTER(logflash, &sub_flash, "log flash timings", NULL);
SHELL_CMD_REGISTER(samp, &sub_samp, "sampling", NULL);
SHELL_CMD_ARG_REGISTER(usbtx, NULL, "usbtx <n>: n raw bytes to the protocol USB port",
                       cmd_usb_tx, 2, 0);
