/* USB MSC BOT + SCSI + virtual FAT16 (streaming v3 (USBHS)).
 * Implemented from the USB Mass Storage Bulk-Only Transport
 * spec, SCSI SPC/SBC command set and the FAT16 on-disk format.
 * Dragged Flash.rom/Flash.bin is stream-programmed to the SPI
 * flash as WRITE(10) data arrives (see streaming programmer
 * section below); eject or CDC 'f' finalizes + CRC verifies. */
#include "msc.h"
#ifdef MSC_HOST_TEST
#include <string.h>
#else
#ifdef MSC_TRANSPORT_HS
#include "usbhs_device.h"
#else
#include "ch32v30x_usbfs_device.h"
#endif
#include "string.h"                /* freestanding shim */
#endif

#define SECTOR_SIZE   512u
#define ROOT_ENTRIES  128u
#define ROOT_SECTORS  (ROOT_ENTRIES * 32u / SECTOR_SIZE) /* 8 */
#define FAT_RAM_SECTORS 34u   /* clusters<=8702 -> FAT<=34 sec */
/* Virtual volume is chip capacity + this margin, so a file
 * exactly chip-size fits despite FAT/root/reserved overhead
 * and the README/STATUS clusters. Programming is still
 * limited to chip capacity (chip_capacity). 4MiB keeps the
 * 64MiB-chip volume at 68MiB / 8KB clusters (8699 clusters,
 * FAT 34 sectors, ~69.6MB free) within FAT_RAM_SECTORS. */
#define VOL_MARGIN_BYTES (4u * 1024u * 1024u)
#define CACHE_SECTORS 2u      /* recent data sectors (subdirs);
                               * v3.5: 4->2 frees 1KB for the
                               * EP1 OUT ring (cache misses just
                               * regenerate/read flash) */
#define README_CLUSTER 2u
#define STATUS_CLUSTER 3u
#define STATUS_SIZE   1024u   /* v3.8: +total-time line; fixed,
                               * content regenerated per sector */
#define CONFIG_SIZE   1024u   /* v3.7 CONFIG.INI, regenerated */

#ifndef MSC_TRANSPORT_HS
__attribute__((aligned(4))) uint8_t msc_out_buf[512];
volatile uint8_t msc_out_ready;
volatile uint16_t msc_out_len;
#endif

/* ---- volume geometry / RAM images ---- */
static uint32_t vol_capacity;      /* virtual volume bytes */
static uint32_t chip_capacity;     /* real flash bytes */
static uint32_t vol_sectors;
static uint8_t  vol_spc;           /* sectors per cluster */
static uint32_t vol_fat_sectors;
static uint32_t vol_root_start;    /* LBA */
static uint32_t vol_data_start;    /* LBA of cluster 2 */
static uint32_t vol_clusters;
static uint8_t  jedec_id[3];
static int      capacity_fallback;
static int      volume_mismatch;   /* v3.11 live ID adopted,
                                    * volume still boot-sized */
static uint8_t  boot_sector[SECTOR_SIZE];
static uint8_t  fat_ram[FAT_RAM_SECTORS * SECTOR_SIZE];
static uint8_t  root_ram[ROOT_SECTORS * SECTOR_SIZE];
static struct { uint32_t lba; uint8_t pinned; uint8_t data[SECTOR_SIZE]; }
    sector_cache[CACHE_SECTORS];
static uint8_t  cache_victim;

/* ---- detected file / state ---- */
static int      ejected;
static int      prevent_removal;
static char     last_name[13];     /* "FLASH.ROM" or "" */
static uint32_t last_size;
static uint32_t last_cluster;
static uint32_t file_data_bytes;   /* counted since detection */
static uint32_t total_data_bytes;  /* all data-region writes */
static uint32_t summary_size, summary_counted;
static uint8_t  sense_key, sense_asc, sense_ascq;

/* ---- BOT state machine ---- */
enum bot_state { BOT_IDLE, BOT_DATA_IN, BOT_DATA_OUT,
                 BOT_CSW, BOT_WAIT_RESET };
enum in_src { SRC_BUF, SRC_SECTORS };
static enum bot_state state;
static uint32_t cbw_tag, cbw_len;
static int      cbw_dir_in;
static uint8_t  csw_status;        /* 0 pass, 1 fail, 2 phase */
static uint32_t xfer_done;         /* bytes moved this CBW */
static uint8_t  resp_buf[64];
static enum in_src in_src;
static uint32_t in_to_send, in_sent;
static int      in_flight, zlp_needed, zlp_sent;
static uint8_t  csw_buf[13];
static int      csw_sent;
static uint32_t cur_lba;           /* read/write sector cursor */
static uint32_t sectors_left;
static uint8_t  sector_buf[SECTOR_SIZE];
static uint32_t sector_off;        /* read offset / write fill */
static int      out_discard;       /* consume + throw away */
static uint32_t out_remaining;     /* host bytes still to take */
static uint8_t  clear_halt_seen;   /* bit0 OUT, bit1 IN */
static volatile int bot_reset_log_pending;
/* v3.6: bumped by the ISR on BOT reset / bus reset /
 * SET_CONFIGURATION. bot_step() captures it before any
 * long operation (erase/program inside write_sector,
 * finalize inside dispatch, flash read inside gen_sector)
 * and re-checks before sending data/CSW: without this, a
 * reset landing during the last WRITE sector's erase
 * (0.28s window) left the main loop to start_csw() and
 * deliver a stale CSW for the aborted transfer, which the
 * host reads as the reply to its next CBW (tag mismatch,
 * another reset cycle). Host sim missed it because flash
 * ops are instant there; regression test injects the
 * reset from the erase stub. */
static volatile uint8_t bot_epoch;

/* ---- small helpers ---- */
static void put_le16(uint8_t *p, uint16_t v){
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}
static void put_le32(uint8_t *p, uint32_t v){
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get_le16(const uint8_t *p){
    return (uint16_t)(p[0] | (p[1] << 8));
}
static uint32_t get_le32(const uint8_t *p){
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put_be16(uint8_t *p, uint16_t v){
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
}
static void put_be32(uint8_t *p, uint32_t v){
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static uint16_t get_be16(const uint8_t *p){
    return (uint16_t)((p[0] << 8) | p[1]);
}
static uint32_t get_be32(const uint8_t *p){
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* ---- CDC log line builder ---- */
static char log_buf[176];
static uint32_t log_pos;
static void log_begin(void){
    const char *p = "[MSC] ";
    log_pos = 0;
    while (*p) log_buf[log_pos++] = *p++;
}
static void log_str(const char *s){
    while (*s && log_pos < sizeof(log_buf) - 4)
        log_buf[log_pos++] = *s++;
}
static void log_u32(uint32_t v){
    char tmp[10]; int n = 0;
    if (!v) { log_str("0"); return; }
    while (v) { tmp[n++] = (char)('0' + v % 10); v /= 10; }
    while (n && log_pos < sizeof(log_buf) - 4)
        log_buf[log_pos++] = tmp[--n];
}
static void log_hex8(uint8_t v){
    static const char hex[] = "0123456789ABCDEF";
    if (log_pos < sizeof(log_buf) - 5) {
        log_buf[log_pos++] = hex[v >> 4];
        log_buf[log_pos++] = hex[v & 0x0Fu];
    }
}
static void log_end(void){
    log_str("\r\n");
    log_buf[log_pos] = 0;
    msc_cdc_log(log_buf);
}
static void log_simple(const char *s){
    log_begin(); log_str(s); log_end();
}
/* v3.8 duration format: "6m 23s" / "32s" / "0s" (rounded
 * to nearest second; sub-second runs show 0s). */
static void log_duration(uint32_t ms){
    uint32_t s = (ms + 500u) / 1000u;
    if (s >= 60u) { log_u32(s / 60u); log_str("m "); }
    log_u32(s % 60u); log_str("s");
}

/* ---- transport helpers ---- */
static int tp_configured(void){
#ifdef MSC_TRANSPORT_HS
    return USBHS_DevConfig != 0;
#elif defined(MSC_HOST_TEST)
    return USBFS_DevConfig != 0;
#else
    return 0;
#endif
}
static int tp_in_busy(void){
#ifdef MSC_TRANSPORT_HS
    return USBHS_Endp_Busy != 0;
#else
    return USBFS_Endp_Busy[MSC_EP_IN] != 0;
#endif
}
static int tp_send(const uint8_t *buf, uint16_t len){
#ifdef MSC_TRANSPORT_HS
    return USBHS_Endp_DataUp((uint8_t *)buf, len) == 0;
#else
    return USBFS_Endp_DataUp(MSC_EP_IN, (uint8_t *)buf, len,
                             MSC_UEP_CPY_LOAD) == 0;
#endif
}
static void ep_out_release(void){
#ifdef MSC_TRANSPORT_HS
    usbhs_out_release();
#elif !defined(MSC_HOST_TEST)
    USBFSD->UEP4_RX_CTRL = (uint8_t)(
        (USBFSD->UEP4_RX_CTRL & USBFS_UEP_R_TOG) |
        USBFS_UEP_R_RES_ACK);
#endif
}
/* v3.5: stage the next EP1 ring packet for the BOT layer.
 * No-op on the legacy/host-test transport, where the test
 * harness drives msc_out_buf/msc_out_ready directly. */
static void tp_out_pump(void){
#ifdef MSC_TRANSPORT_HS
    usbhs_out_pump();
#endif
}
static void ep_out_stall(void){
#ifdef MSC_TRANSPORT_HS
    usbhs_ep_stall(MSC_EP_OUT);
#elif !defined(MSC_HOST_TEST)
    USBFSD->UEP4_RX_CTRL = (uint8_t)(
        (USBFSD->UEP4_RX_CTRL & ~USBFS_UEP_R_RES_MASK) |
        USBFS_UEP_R_RES_STALL);
#endif
}
static void ep_in_stall(void){
#ifdef MSC_TRANSPORT_HS
    usbhs_ep_stall(MSC_EP_IN | 0x80u);
#elif !defined(MSC_HOST_TEST)
    USBFSD->UEP5_TX_CTRL = (uint8_t)(
        (USBFSD->UEP5_TX_CTRL & ~USBFS_UEP_T_RES_MASK) |
        USBFS_UEP_T_RES_STALL);
#endif
}
static void ep_in_nak(void){
#ifdef MSC_TRANSPORT_HS
    usbhs_ep_nak_in();
#elif !defined(MSC_HOST_TEST)
    USBFSD->UEP5_TX_CTRL = (uint8_t)(
        (USBFSD->UEP5_TX_CTRL & ~USBFS_UEP_T_RES_MASK) |
        USBFS_UEP_T_RES_NAK);
    USBFS_Endp_Busy[MSC_EP_IN] = 0;
#endif
#ifdef MSC_HOST_TEST
    USBFS_Endp_Busy[MSC_EP_IN] = 0;
#endif
}

/* ---- generated file contents ---- */
static const char readme_text[] =
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* "CH32V307 SPI FLASH PROGRAMMER (MSC v3.19 HS, STREAMING)\r\n" */
    "CH32V307 SPI FLASH PROGRAMMER (MSC v3.20 HS, STREAMING)\r\n"
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    "\r\n"
    "Drag Flash.rom or Flash.bin onto this drive: it is\r\n"
    "erased/programmed to the SPI flash as it arrives\r\n"
    "(no staging). Eject the drive (or press f on the\r\n"
    "CDC COM port) to finish: firmware verifies CRC32\r\n"
    "by reading the flash back. Blue LED solid = PASS,\r\n"
    "red blink = FAIL. Open the COM port first and\r\n"
    "watch the [MSC] log lines.\r\n"
    "\r\n"
    "WARNING: programming erases the target sectors.\r\n"
    "Cancelling/unplugging mid-copy leaves a partial\r\n"
    "image. STATUS.TXT shows the last result. This is\r\n"
    "a USB High-Speed drive (erase/program bound).\r\n"
    "\r\n"
    "CONFIG.INI: edit verify / spi_speed / offset, save,\r\n"
    "settings apply immediately and survive replug.\r\n"
    "CDC c=show config, C=reset config to defaults.\r\n";

/* Append helpers for STATUS.TXT (fixed 512B, space padded). */
static uint32_t st_pos;
static void st_str(uint8_t *buf, const char *s){
    while (*s && st_pos < STATUS_SIZE - 2) buf[st_pos++] = (uint8_t)*s++;
}
static void st_u32(uint8_t *buf, uint32_t v){
    char tmp[10]; int n = 0;
    if (!v) { st_str(buf, "0"); return; }
    while (v) { tmp[n++] = (char)('0' + v % 10); v /= 10; }
    while (n && st_pos < STATUS_SIZE - 2) buf[st_pos++] = (uint8_t)tmp[--n];
}
static void st_hex8(uint8_t *buf, uint8_t v){
    static const char hex[] = "0123456789ABCDEF";
    if (st_pos < STATUS_SIZE - 3) {
        buf[st_pos++] = (uint8_t)hex[v >> 4];
        buf[st_pos++] = (uint8_t)hex[v & 0x0Fu];
    }
}
static void st_duration(uint8_t *buf, uint32_t ms){
    uint32_t s = (ms + 500u) / 1000u;
    if (s >= 60u) { st_u32(buf, s / 60u); st_str(buf, "m "); }
    st_u32(buf, s % 60u); st_str(buf, "s");
}
#define PROG_MAX_BYTES   (64u * 1024u * 1024u)
#define PROG_BLOCK       4096u
/* 32*512B. Growing this for a 64MB Windows reorder would
 * push BSS into the 2KB stack: Link.ld RAM stays 64K
 * because a 128K script HardFaults unless the board's
 * User Option Bytes are reflashed. Out-of-order coverage
 * is prog_crc_insert coalescing both neighbors. */
#define PROG_WINDOW_SECTORS 32u          /* 16KB reorder window */
#define PROG_INTERVALS   96u   /* v3.12: 64->96, RAM from
                               * the removed rewrite table */
#define PROG_CRC_NODES   96u
enum prog_state { PROG_IDLE, PROG_RECEIVING, PROG_PASS,
                  PROG_FAIL, PROG_ERROR, PROG_VERIFYING };
static enum prog_state prog_state;
static uint32_t prog_size;               /* 0 = not known yet */
static uint32_t prog_received_sectors;   /* unique sectors */
static uint32_t prog_crc_expected, prog_crc_readback;
static uint32_t verify_off, verify_len, verify_crc, verify_next_log;
static int      prog_crc_invalid;
static int      prog_prepare_done; /* v3.3 pre-program ID check */
static const char *prog_error_msg;
static uint8_t  prog_erased_map[PROG_MAX_BYTES / PROG_BLOCK / 8];
static struct { uint32_t start, count; } prog_intervals[PROG_INTERVALS];
static uint32_t prog_interval_count;
static struct { uint32_t start, len, crc; uint8_t valid; }
    prog_crc_nodes[PROG_CRC_NODES];
static struct { uint32_t lba; uint8_t valid; uint8_t data[SECTOR_SIZE]; }
    prog_window[PROG_WINDOW_SECTORS];
static uint8_t  prog_rmw[PROG_BLOCK];
static uint32_t prog_last_log_kb;
/* v3.9 watchdog/diagnostics: last successfully programmed
 * sector time; msc_poll logs if RECEIVING stalls >10s
 * (2026-12-18: stuck at 60MB log, m identical, no clue
 * whether host, BOT, ring or flash was waiting). */
static uint32_t prog_last_sector_ms, prog_watchdog_log_ms;
static uint8_t  prog_ignore_log_done;
/* v3.12 rewrite CRC delta accumulator (replaces the v2.3
 * per-sector delta table, 512 then 128 entries): final data
 * wins in flash (RMW), and the expected CRC must reflect
 * the final content. CRC is GF(2)-linear: replacing the
 * 512B sector at file offset p changes the whole-file CRC
 * by advance^(L-p-512)(old_crc ^ new_crc), L = final CRC
 * length. L is unknown while streaming, but advance is an
 * invertible linear operator, so each rewrite is folded
 * into ONE 32-bit accumulator normalized to offset 0:
 *   acc ^= advance^-(p+512)(old_crc ^ new_crc)
 * and finalize applies advance^L(acc). Repeated rewrites
 * of the same sector telescope (old = previous final), so
 * the count is unlimited and RAM is O(1). The 128-entry
 * table overflowed on a real 64MB copy (2026-12-18: host
 * RMW rewrites >128 sectors, finalize FAIL "CRC cannot
 * verify (rewrite/tree table full)" after a complete
 * 131072/131072 receive). */
static uint32_t prog_rewrite_delta_acc;
static uint32_t prog_rewrite_count;
/* v3.13 diagnostics for the 2026-12-18 64MB CRC mismatches
 * (expected CRC differed between runs of the same file, so
 * either flash content != written data or the rewrite
 * old_crc readback poisoned the accounting; clean-flash
 * host simulation of interleaved RMW rewrites passes, so
 * the accounting math itself is sound).
 * - prog_mb_crc[64]: per-1MB expected CRC accumulator, same
 *   GF(2) fold as the rewrite delta but per MB, so verify
 *   can localize the first bad MB instead of one whole-file
 *   mismatch. Transformed in place to expected CRCs at
 *   finalize.
 * - prog_data_err_count: sectors whose post-program
 *   readback != written data (retried + speed dropped).
 * - prog_unstable_read_count: two reads of the same sector
 *   disagreed (SPI read glitch). */
#define PROG_MB_COUNT 64u
static uint32_t prog_mb_crc[PROG_MB_COUNT];
static uint32_t prog_data_err_count;
static uint32_t prog_unstable_read_count;
static uint32_t verify_mb_crc, verify_bad_mb_count;
static int32_t  verify_first_bad_mb;
static uint8_t  prog_verify_buf[SECTOR_SIZE];
static uint32_t prog_chain_cache_cluster;
static uint32_t prog_base;        /* v3.7 snapshot of cfg offset */
static int      prog_verify_skipped;
/* v3.8 timing: start at first Flash.rom detection
 * (prog_reset), program ends when verify is armed (or at
 * finalize when verify=off), total ends at PASS/FAIL.
 * All diffs are unsigned 32-bit ms subtraction, wrap-safe
 * for runs < 49 days. */
static uint32_t prog_start_ms, prog_verify_start_ms;
static uint32_t prog_program_ms, prog_verify_ms, prog_total_ms;
static int      prog_time_valid, prog_verify_timed;
/* v3.12: when the last expected sector landed. Program
 * time ends there, not at eject/finalize: the idle wait
 * for the user to eject (watchdog spam in the 2026-12-18
 * log, total 19m54s for a ~7min burn) is not burn time. */
static uint32_t prog_complete_ms;
static int      prog_complete_valid, prog_complete_log_done;
static uint32_t prog_complete_size, prog_complete_received;
/* FAT image version + cached chain-match result: the chain
 * walk is O(clusters) and prog_check_complete runs per
 * sector, so re-walk only when size/cluster/FAT changed. */
static uint32_t fat_version;
static uint32_t prog_chain_key_size, prog_chain_key_cluster;
static uint32_t prog_chain_key_fatver;
static int      prog_chain_cache_valid, prog_chain_cache_result;
static void prog_time_finish(void){
    uint32_t now = msc_now_ms();
    uint32_t prog_end = prog_complete_valid ? prog_complete_ms
                        : (prog_verify_timed
                           ? prog_verify_start_ms : now);
    prog_program_ms = prog_end - prog_start_ms;
    prog_verify_ms  = prog_verify_timed
                      ? now - prog_verify_start_ms : 0;
    /* total = program + verify; idle time between the last
     * sector and eject/finalize is excluded (v3.12). */
    prog_total_ms = prog_program_ms + prog_verify_ms;
    prog_time_valid = 1;
}
static void log_total_time(void){
    if (!prog_time_valid) return;
    log_begin(); log_str("total time: ");
    log_duration(prog_total_ms);
    log_str(" (program "); log_duration(prog_program_ms);
    log_str(", verify ");  log_duration(prog_verify_ms);
    log_str(")"); log_end();
}
/* v3.12: all expected sectors received -> program phase is
 * done even though finalize waits for eject/'f'. Stops the
 * watchdog spam and ends program timing at the last sector.
 * Audit fix: received >= provisional size is NOT complete.
 * Windows-like hosts update the directory size in batches
 * (sim64 scenario B: size=1MB after each 1MB batch), so the
 * old check fired "programming complete" at the first
 * batch, silenced the watchdog for the rest of the copy,
 * and froze program time there (host repro: 5min batch
 * gap reported as program 0s). Complete therefore also
 * requires the FAT chain to be EOC-terminated with exactly
 * ceil(size/cluster) clusters: a provisional size either
 * has an unterminated chain (allocation still growing) or
 * a chain covering more than the size (preallocated /
 * size lagging). If the host never terminates the chain,
 * complete simply never fires and behavior falls back to
 * v3.11 (watchdog + idle counted) -- safe, never false.
 * A size change after complete revokes it (and re-arms the
 * log); unique sectors arriving after complete extend
 * program time instead of being excluded. */
static int prog_chain_matches_size(void){
    uint32_t c, n = 0, guard, want;
    if (prog_chain_cache_valid &&
        prog_chain_key_size == prog_size &&
        prog_chain_key_cluster == last_cluster &&
        prog_chain_key_fatver == fat_version)
        return prog_chain_cache_result;
    prog_chain_cache_valid = 1;
    prog_chain_key_size = prog_size;
    prog_chain_key_cluster = last_cluster;
    prog_chain_key_fatver = fat_version;
    prog_chain_cache_result = 0;
    c = last_cluster;
    if (c < 2 || !vol_spc) return 0;
    want = (prog_size + (uint32_t)vol_spc * SECTOR_SIZE - 1) /
           ((uint32_t)vol_spc * SECTOR_SIZE);
    for (guard = 0; guard < vol_clusters + 2; guard++) {
        uint32_t next;
        if (c < 2 || c >= vol_clusters + 2) return 0;
        if ((c * 2u) + 1u >= sizeof(fat_ram)) return 0;
        if (++n > want) return 0;  /* chain covers > size */
        next = get_le16(fat_ram + c * 2u);
        if (next >= 0xFFF8u) {     /* EOC */
            prog_chain_cache_result = (n == want);
            return prog_chain_cache_result;
        }
        if (next < 2) return 0;    /* unterminated chain */
        c = next;
    }
    return 0;
}
static void prog_check_complete(void){
    uint32_t expected;
    if (prog_state != PROG_RECEIVING || !prog_size) return;
    expected = (prog_size + SECTOR_SIZE - 1) / SECTOR_SIZE;
    if (prog_complete_valid && prog_size != prog_complete_size) {
        prog_complete_valid = 0;   /* size grew/shrank after */
        prog_complete_log_done = 0;
    }
    if (prog_received_sectors < expected ||
        prog_interval_count != 1 ||
        prog_intervals[0].start != 0 ||
        prog_intervals[0].count < expected ||
        !prog_chain_matches_size()) {
        prog_complete_valid = 0;
        return;
    }
    if (!prog_complete_valid) {
        prog_complete_valid = 1;
        prog_complete_size = prog_size;
        prog_complete_received = prog_received_sectors;
        prog_complete_ms = msc_now_ms();
        if (!prog_complete_log_done) {
            prog_complete_log_done = 1;
            log_simple("programming complete, eject or "
                       "press f to verify");
        }
    } else if (prog_received_sectors > prog_complete_received) {
        /* more unique data after complete: still programming */
        prog_complete_received = prog_received_sectors;
        prog_complete_ms = msc_now_ms();
    }
}
/* v3.7 CONFIG.INI state. Defaults match pre-v3.7 behavior. */
static struct msc_config cfg = { 1, 0, 1, 0, 0 };
static int cfg_learn_pending; /* v3.16: persist learned_cap at idle */
static uint32_t cfg_cluster;      /* reserved last cluster */
static uint32_t cfg_file_cluster; /* root entry cluster (host
                                   * delete/recreate moves it) */
static char     cfg_error[64];    /* last parse error, ""=none */
static int32_t  prog_chain_cache_idx;

/* ---- v3.7 CONFIG.INI ----
 * Generated file on the reserved last cluster; user edits
 * with a text editor and saves. Written sectors are parsed
 * line by line: bad lines keep the previous value and are
 * reported in STATUS.TXT + CDC log, never brick. Applied
 * immediately (spi_speed re-negotiates at/below the cap;
 * offset/verify snapshot at the next program run) and
 * persisted via cfg_persist() (MCU flash config page).
 * CDC 'c' shows config, 'C' resets to defaults. */
void msc_config_init(const struct msc_config *c){
    if (c) cfg = *c;
    cfg_error[0] = 0;
}
void msc_config_get(struct msc_config *c){ *c = cfg; }
uint8_t msc_config_effective_cap(void){
    uint8_t cap = cfg.spi_speed ? cfg.spi_speed : 48;
    if (cfg.learned_cap && cfg.learned_cap < cap)
        cap = cfg.learned_cap;
    return cap == 48 && !cfg.spi_speed && !cfg.learned_cap
           ? 0 : cap;
}
static const char *cfg_speed_str(void){
    return cfg.spi_speed == 48 ? "48" : cfg.spi_speed == 24 ? "24" :
           cfg.spi_speed == 12 ? "12" : cfg.spi_speed == 6 ? "6" :
           "auto";
}
void msc_config_print(void){
    log_begin();
    log_str("config verify=");
    log_str(cfg.verify ? "on" : "off");
    log_str(" spi_speed="); log_str(cfg_speed_str());
    log_str(" drive="); log_str(cfg.drive_low ? "low" : "high");
    if (cfg.learned_cap) {
        log_str(" learned_cap="); log_u32(cfg.learned_cap);
    }
    log_str(" offset=");    log_u32(cfg.offset);
    if (cfg_error[0]) { log_str(" err="); log_str(cfg_error); }
    log_end();
}
/* v3.17: cfg_persist returns 1 or a negative reason code
 * (-1 unlock, -2 erase timeout, -3 erase WRPRTERR,
 * -4 program timeout, -5 program WRPRTERR, -6 readback
 * mismatch); log it so a hardware persist failure is
 * diagnosable instead of a bare FAILED. */
static void cfg_persist_or_log(const char *what){
    int rc = cfg_persist(&cfg);
    if (rc == 1) return;
    log_begin();
    log_str("config: ");
    log_str(what);
    log_str(" persist FAILED rc=");
    log_u32((uint32_t)-rc);
    log_str(" (1=unlock 2=erase-tmo 3=erase-wrprot "
            "4=prog-tmo 5=prog-wrprot 6=readback), "
            "applies until replug");
    log_end();
}
static void cfg_apply_and_persist(int speed_changed){
    if (speed_changed)
        cfg_apply_spi_speed(msc_config_effective_cap());
    cfg_persist_or_log("settings");
    msc_config_print();
}
void msc_config_reset(void){
    int speed_changed = cfg.spi_speed != 0 || cfg.learned_cap != 0;
    int drive_changed = !cfg.drive_low;
    cfg.verify = 1; cfg.spi_speed = 0; cfg.drive_low = 1;
    cfg.learned_cap = 0; cfg.offset = 0;
    cfg_learn_pending = 0;
    if (drive_changed) cfg_apply_drive(1);
    cfg_error[0] = 0;
    log_simple("config reset to defaults");
    cfg_apply_and_persist(speed_changed);
}
/* Generated CONFIG.INI content (1024B, options first so a
 * first-sector-only save still applies). */
static void gen_config(uint8_t *buf, uint32_t sector_idx){
    char text[CONFIG_SIZE];
    uint32_t n = 0;
    const char *parts[16];
    int i;
    char offbuf[12];
    uint32_t v = cfg.offset; int on = 0;
    if (!v) offbuf[on++] = '0';
    else { char tmp[10]; int tn = 0;
           while (v) { tmp[tn++] = (char)('0' + v % 10); v /= 10; }
           while (tn) offbuf[on++] = tmp[--tn]; }
    offbuf[on] = 0;
    parts[0] = "; CH32V307 SPI FLASH PROGRAMMER CONFIG.INI\r\n"
               "; Edit values, save: applies immediately,\r\n"
               "; survives replug. Bad lines are ignored\r\n"
               "; (see STATUS.TXT). CDC c=show, C=reset.\r\n"
               "[programmer]\r\nverify=";
    parts[1] = cfg.verify ? "on" : "off";
    parts[2] = "   ; on=CRC readback verify, off=skip (faster)\r\n"
               "spi_speed=";
    parts[3] = cfg_speed_str();
    parts[4] = "   ; auto/6/12/24/48 MHz cap; unstable speed\r\n"
               "; still falls back (8/8 JEDEC check)\r\noffset=";
    parts[5] = offbuf;
    parts[6] = "   ; chip program start, bytes or 0x hex,\r\n"
               "; must be 4096-aligned; offset+file <= chip\r\n"
               "drive=";
    parts[7] = cfg.drive_low ? "low" : "high";
    parts[8] = "   ; low=10MHz GPIO slew (less ringing),\r\n"
               "; high=50MHz slew. Learned speed cap from\r\n"
               "; data errors is kept until spi_speed is\r\n"
               "; set explicitly or CDC C resets config.\r\n";
    for (i = 0; i < 9; i++) {
        const char *s = parts[i];
        while (*s && n < CONFIG_SIZE - 1) text[n++] = *s++;
    }
    memset(buf, 0, SECTOR_SIZE);
    if (sector_idx * SECTOR_SIZE < n) {
        uint32_t off = sector_idx * SECTOR_SIZE;
        uint32_t len = n - off;
        if (len > SECTOR_SIZE) len = SECTOR_SIZE;
        memcpy(buf, text + off, len);
    }
}
static int cfg_ieq(const char *a, const char *b, uint32_t len){
    uint32_t i;
    for (i = 0; i < len; i++) {
        char x = a[i], y = b[i];
        if (x >= 'A' && x <= 'Z') x = (char)(x + 32);
        if (y >= 'A' && y <= 'Z') y = (char)(y + 32);
        if (x != y || !y) return 0;
    }
    return b[len] == 0;
}
static void cfg_set_error(const char *key, const char *why){
    uint32_t n = 0;
    const char *s;
    for (s = key; *s && n < 30; s++) cfg_error[n++] = *s;
    if (n < 60) cfg_error[n++] = ':';
    if (n < 60) cfg_error[n++] = ' ';
    for (s = why; *s && n < sizeof(cfg_error) - 1; s++)
        cfg_error[n++] = *s;
    cfg_error[n] = 0;
    log_begin(); log_str("config error: "); log_str(cfg_error);
    log_str(" (kept previous value)"); log_end();
}
/* Parse one line [p,p+len). Returns 1 if a value changed. */
static int cfg_parse_line(const char *p, uint32_t len,
                          int *speed_changed){
    uint32_t i = 0, ks, ke, vs, ve;
    while (i < len && (p[i] == ' ' || p[i] == '\t')) i++;
    if (i >= len || p[i] == ';' || p[i] == '#' || p[i] == '[')
        return 0;
    ks = i;
    while (i < len && p[i] != '=' && p[i] != ' ' && p[i] != '\t')
        i++;
    ke = i;
    while (i < len && (p[i] == ' ' || p[i] == '\t')) i++;
    if (i >= len || p[i] != '=') {
        cfg_set_error("line", "no '=' found");
        return 0;
    }
    i++;
    while (i < len && (p[i] == ' ' || p[i] == '\t')) i++;
    vs = i;
    while (i < len && p[i] != ';' && p[i] != '#' &&
           p[i] != ' ' && p[i] != '\t' && p[i] != '\r')
        i++;
    ve = i;
    if (cfg_ieq(p + ks, "verify", ke - ks)) {
        int on;
        if (cfg_ieq(p + vs, "on", ve - vs) ||
            cfg_ieq(p + vs, "1", ve - vs) ||
            cfg_ieq(p + vs, "true", ve - vs) ||
            cfg_ieq(p + vs, "yes", ve - vs)) on = 1;
        else if (cfg_ieq(p + vs, "off", ve - vs) ||
                 cfg_ieq(p + vs, "0", ve - vs) ||
                 cfg_ieq(p + vs, "false", ve - vs) ||
                 cfg_ieq(p + vs, "no", ve - vs)) on = 0;
        else { cfg_set_error("verify", "want on/off"); return 0; }
        if (cfg.verify == (uint8_t)on) return 0;
        cfg.verify = (uint8_t)on;
        return 1;
    }
    if (cfg_ieq(p + ks, "spi_speed", ke - ks)) {
        uint32_t mhz;
        if (cfg_ieq(p + vs, "auto", ve - vs)) mhz = 0;
        else {
            uint32_t v = 0, j;
            int digits = 0;
            for (j = vs; j < ve && p[j] >= '0' && p[j] <= '9'; j++) {
                v = v * 10 + (uint32_t)(p[j] - '0'); digits++;
            }
            /* allow trailing MHz/mhz */
            if (!digits ||
                (j < ve && !cfg_ieq(p + j, "mhz", ve - j))) {
                cfg_set_error("spi_speed", "want auto/6/12/24/48");
                return 0;
            }
            mhz = v;
        }
        if (mhz != 0 && mhz != 6 && mhz != 12 && mhz != 24 &&
            mhz != 48) {
            cfg_set_error("spi_speed", "want auto/6/12/24/48");
            return 0;
        }
        /* v3.16: explicit spi_speed clears the learned cap
         * (user override; re-learns if errors recur). */
        if (cfg.spi_speed == (uint8_t)mhz && !cfg.learned_cap)
            return 0;
        cfg.spi_speed = (uint8_t)mhz;
        cfg.learned_cap = 0;
        cfg_learn_pending = 0;
        *speed_changed = 1;
        return 1;
    }
    if (cfg_ieq(p + ks, "drive", ke - ks)) {
        int low;
        if (cfg_ieq(p + vs, "low", ve - vs)) low = 1;
        else if (cfg_ieq(p + vs, "high", ve - vs)) low = 0;
        else { cfg_set_error("drive", "want low/high"); return 0; }
        if (cfg.drive_low == (uint8_t)low) return 0;
        cfg.drive_low = (uint8_t)low;
        cfg_apply_drive(cfg.drive_low);
        return 1;
    }
    if (cfg_ieq(p + ks, "offset", ke - ks)) {
        uint32_t v = 0, j = vs;
        int digits = 0, hex = 0;
        if (j + 1 < ve && p[j] == '0' &&
            (p[j + 1] == 'x' || p[j + 1] == 'X')) {
            hex = 1; j += 2;
        }
        for (; j < ve; j++) {
            uint32_t d;
            if (p[j] >= '0' && p[j] <= '9') d = (uint32_t)(p[j] - '0');
            else if (hex && p[j] >= 'a' && p[j] <= 'f')
                d = (uint32_t)(p[j] - 'a' + 10);
            else if (hex && p[j] >= 'A' && p[j] <= 'F')
                d = (uint32_t)(p[j] - 'A' + 10);
            else break;
            if (v > 0x0FFFFFFFu) {
                cfg_set_error("offset", "too large");
                return 0;
            }
            v = v * (hex ? 16u : 10u) + d;
            digits++;
        }
        if (digits && j < ve) {   /* K/M suffix */
            if ((p[j] == 'K' || p[j] == 'k') && j + 1 == ve)
                v *= 1024u;
            else if ((p[j] == 'M' || p[j] == 'm') && j + 1 == ve)
                v *= 1024u * 1024u;
            else digits = 0;
        }
        if (!digits) {
            cfg_set_error("offset", "want bytes or 0x hex");
            return 0;
        }
        if (v & 4095u) {
            cfg_set_error("offset", "must be 4096-aligned");
            return 0;
        }
        if (chip_capacity && v >= chip_capacity) {
            cfg_set_error("offset", "beyond chip capacity");
            return 0;
        }
        if (cfg.offset == v) return 0;
        cfg.offset = v;
        return 1;
    }
    cfg_set_error("unknown key", "ignored");
    return 0;
}
static void cfg_parse_sector(const uint8_t *buf){
    uint32_t i = 0;
    int changed = 0, speed_changed = 0;
    /* cfg_error not cleared per sector: a 2-sector save
     * would erase sector-1 errors; cleared on next
     * successful change or 'C' reset instead. */
    while (i < SECTOR_SIZE) {
        uint32_t start = i;
        while (i < SECTOR_SIZE && buf[i] != '\n' && buf[i] != 0)
            i++;
        if (i > start)
            changed |= cfg_parse_line((const char *)buf + start,
                                      i - start, &speed_changed);
        if (i < SECTOR_SIZE && buf[i] == 0) break;
        i++;   /* skip \n */
    }
    if (changed) {
        log_simple("config updated from CONFIG.INI");
        cfg_apply_and_persist(speed_changed);
    } else if (!cfg_error[0]) {
        msc_config_print();
    }
}

static uint8_t status_full[STATUS_SIZE];
static void gen_status(uint8_t *out, uint32_t sector_idx){
    uint8_t *buf = status_full;
    memset(buf, ' ', STATUS_SIZE);
    st_pos = 0;
    st_str(buf, "CH32V307 SPI FLASH PROGRAMMER - STATUS\r\n");
    st_str(buf, "Mode: MSC v3.17 USBHS STREAMING (drag = erase+program)\r\n");
    st_str(buf, "JEDEC ID: ");
    st_hex8(buf, jedec_id[0]); st_str(buf, " ");
    st_hex8(buf, jedec_id[1]); st_str(buf, " ");
    st_hex8(buf, jedec_id[2]); st_str(buf, "\r\n");
    st_str(buf, "Chip capacity: ");
    st_u32(buf, chip_capacity >> 20);
    st_str(buf, " MB, volume ");
    st_u32(buf, vol_capacity >> 20);
    st_str(buf, " MB (");
    st_u32(buf, vol_sectors);
    st_str(buf, " sectors x 512, cluster ");
    st_u32(buf, (uint32_t)vol_spc * SECTOR_SIZE / 1024u);
    st_str(buf, " KB)\r\n");
    if (capacity_fallback)
        st_str(buf, "Note: JEDEC capacity fallback/clamped volume\r\n");
    if (volume_mismatch)
        st_str(buf, "Note: live JEDEC adopted; volume sized at boot, replug to resize\r\n");
    st_str(buf, "State: ");
    st_str(buf, ejected ? "EJECTED (replug to remount)\r\n"
                        : "READY\r\n");
    st_str(buf, "Last detected file: ");
    if (last_name[0]) {
        st_str(buf, last_name);
        st_str(buf, " size=");
        st_u32(buf, last_size);
        st_str(buf, " start_cluster=");
        st_u32(buf, last_cluster);
        st_str(buf, " counted_data_bytes=");
        st_u32(buf, file_data_bytes);
        st_str(buf, "\r\n");
    } else {
        st_str(buf, "none yet - drag Flash.rom/Flash.bin here\r\n");
    }
    st_str(buf, "Total data bytes written: ");
    st_u32(buf, total_data_bytes);
    st_str(buf, "\r\n");
    st_str(buf, "Program state: ");
    st_str(buf, prog_state == PROG_IDLE ? "IDLE\r\n" :
                prog_state == PROG_RECEIVING ? "RECEIVING\r\n" :
                prog_state == PROG_PASS ? (prog_verify_skipped ? "PASS (verify SKIPPED by CONFIG.INI)\r\n"
                                 : "PASS (CRC verify OK)\r\n") :
                prog_state == PROG_FAIL ? "FAIL\r\n" :
                prog_state == PROG_VERIFYING ? "VERIFYING\r\n" : "ERROR\r\n");
    if (prog_error_msg) {
        st_str(buf, "Error: "); st_str(buf, prog_error_msg);
        st_str(buf, "\r\n");
    }
    st_str(buf, "Config: verify=");
    st_str(buf, cfg.verify ? "on" : "off");
    st_str(buf, " spi_speed=");
    if (cfg.spi_speed) st_u32(buf, cfg.spi_speed);
    else st_str(buf, "auto");
    st_str(buf, " drive=");
    st_str(buf, cfg.drive_low ? "low" : "high");
    if (cfg.learned_cap) {
        st_str(buf, " learned_cap=");
        st_u32(buf, cfg.learned_cap);
    }
    st_str(buf, " offset=");
    st_u32(buf, cfg.offset);
    st_str(buf, "\r\n");
    if (cfg_error[0]) {
        st_str(buf, "Config error: "); st_str(buf, cfg_error);
        st_str(buf, "\r\n");
    }
    st_str(buf, "Received sectors: ");
    st_u32(buf, prog_received_sectors);
    st_str(buf, "  CRC expected=");
    st_hex8(buf, (uint8_t)(prog_crc_expected >> 24));
    st_hex8(buf, (uint8_t)(prog_crc_expected >> 16));
    st_hex8(buf, (uint8_t)(prog_crc_expected >> 8));
    st_hex8(buf, (uint8_t)prog_crc_expected);
    st_str(buf, " readback=");
    st_hex8(buf, (uint8_t)(prog_crc_readback >> 24));
    st_hex8(buf, (uint8_t)(prog_crc_readback >> 16));
    st_hex8(buf, (uint8_t)(prog_crc_readback >> 8));
    st_hex8(buf, (uint8_t)prog_crc_readback);
    st_str(buf, "\r\n");
    st_str(buf, "Rewritten sectors: ");
    st_u32(buf, prog_rewrite_count);
    st_str(buf, "  data verify errors: ");
    st_u32(buf, prog_data_err_count);
    st_str(buf, "  unstable reads: ");
    st_u32(buf, prog_unstable_read_count);
    if (verify_bad_mb_count) {
        st_str(buf, "  bad MBs: ");
        st_u32(buf, verify_bad_mb_count);
        st_str(buf, " first=");
        st_u32(buf, (uint32_t)verify_first_bad_mb);
    }
    st_str(buf, "\r\n");
    if (prog_time_valid) {
        st_str(buf, "Total time: ");
        st_duration(buf, prog_total_ms);
        st_str(buf, " (program ");
        st_duration(buf, prog_program_ms);
        st_str(buf, ", verify ");
        st_duration(buf, prog_verify_ms);
        st_str(buf, ")\r\n");
    } else if (prog_state == PROG_RECEIVING ||
               prog_state == PROG_VERIFYING) {
        st_str(buf, "Total time: running...\r\n");
    }
    /* terminate last line, rest stays space padding */
    if (st_pos < STATUS_SIZE) buf[st_pos] = '\r';
    if (st_pos + 1 < STATUS_SIZE) buf[st_pos + 1] = '\n';
    /* STATUS_SIZE spans 2 sectors; serve the requested one */
    if (sector_idx * SECTOR_SIZE < STATUS_SIZE)
        memcpy(out, buf + sector_idx * SECTOR_SIZE, SECTOR_SIZE);
    else
        memset(out, ' ', SECTOR_SIZE);
}

/* ---- virtual FAT16 ---- */
static void dir_entry(uint8_t *e, const char name11[11],
                      uint8_t attr, uint32_t cluster, uint32_t size){
    memset(e, 0, 32);
    memcpy(e, name11, 11);
    e[11] = attr;
    /* 2026-12-17, 00:00:00 (FAT date/time) */
    put_le16(e + 14, 0);
    put_le16(e + 16, (uint16_t)(((2026 - 1980) << 9) | (12 << 5) | 17));
    put_le16(e + 18, get_le16(e + 16));
    put_le16(e + 20, (uint16_t)(cluster >> 16));
    put_le16(e + 22, 0);
    put_le16(e + 24, get_le16(e + 16));
    put_le16(e + 26, (uint16_t)cluster);
    put_le32(e + 28, size);
}

void msc_init(uint32_t capacity_bytes, const uint8_t jedec[3],
              int fallback){
    uint32_t spc = 1, fat, data, clusters, need;
    int i;
    chip_capacity = capacity_bytes;
    vol_capacity = capacity_bytes + VOL_MARGIN_BYTES;
    capacity_fallback = fallback;
    volume_mismatch = 0;
    jedec_id[0] = jedec[0]; jedec_id[1] = jedec[1];
    jedec_id[2] = jedec[2];
    vol_sectors = vol_capacity / SECTOR_SIZE;
    /* Keep cluster count within the RAM FAT image; FAT16
     * itself allows up to 65525 clusters. */
    while (vol_sectors / spc > 8704u && spc < 128u) spc *= 2;
    vol_spc = (uint8_t)spc;
    fat = 1;
    for (i = 0; i < 8; i++) {
        data = vol_sectors - 1 - 2 * fat - ROOT_SECTORS;
        clusters = data / spc;
        need = ((clusters + 2) * 2 + SECTOR_SIZE - 1) / SECTOR_SIZE;
        if (need == fat) break;
        fat = need;
    }
    if (fat > FAT_RAM_SECTORS) fat = FAT_RAM_SECTORS;
    vol_fat_sectors = fat;
    vol_root_start = 1 + 2 * fat;
    vol_data_start = vol_root_start + ROOT_SECTORS;
    vol_clusters = (vol_sectors - vol_data_start) / spc;

    /* Boot sector / BPB (superfloppy, no MBR) */
    memset(boot_sector, 0, SECTOR_SIZE);
    boot_sector[0] = 0xEB; boot_sector[1] = 0x3C; boot_sector[2] = 0x90;
    memcpy(boot_sector + 3, "CH32MSC ", 8);
    put_le16(boot_sector + 11, SECTOR_SIZE);
    boot_sector[13] = vol_spc;
    put_le16(boot_sector + 14, 1);          /* reserved */
    boot_sector[16] = 2;                    /* FATs */
    put_le16(boot_sector + 17, ROOT_ENTRIES);
    put_le16(boot_sector + 19,
             (uint16_t)(vol_sectors < 65536u ? vol_sectors : 0));
    boot_sector[21] = 0xF8;                 /* media */
    put_le16(boot_sector + 22, (uint16_t)fat);
    put_le16(boot_sector + 24, 63);         /* sectors/track */
    put_le16(boot_sector + 26, 255);        /* heads */
    put_le32(boot_sector + 28, 0);          /* hidden */
    put_le32(boot_sector + 32,
             vol_sectors < 65536u ? 0 : vol_sectors);
    boot_sector[36] = 0x80;                 /* drive number */
    boot_sector[38] = 0x29;                 /* ext boot sig */
    put_le32(boot_sector + 39, 0x30700001u);/* volume serial */
    memcpy(boot_sector + 43, "FLASH PROG ", 11);
    memcpy(boot_sector + 54, "FAT16   ", 8);
    boot_sector[510] = 0x55; boot_sector[511] = 0xAA;

    memset(fat_ram, 0, sizeof(fat_ram));
    put_le16(fat_ram + 0, 0xFFF8u);
    put_le16(fat_ram + 2, 0xFFFFu);
    put_le16(fat_ram + README_CLUSTER * 2, 0xFFFFu);
    put_le16(fat_ram + STATUS_CLUSTER * 2, 0xFFFFu);
    /* v3.7: CONFIG.INI on the LAST cluster, so host file
     * allocation (first-fit from cluster 4) is unchanged. */
    cfg_cluster = vol_clusters + 1;
    cfg_file_cluster = cfg_cluster;
    if ((cfg_cluster * 2u) + 1u < sizeof(fat_ram))
        put_le16(fat_ram + cfg_cluster * 2, 0xFFFFu);

    memset(root_ram, 0, sizeof(root_ram));
    dir_entry(root_ram, "FLASH PROG ", 0x08, 0, 0);
    dir_entry(root_ram + 32, "README  TXT", 0x20,
              README_CLUSTER, sizeof(readme_text) - 1);
    dir_entry(root_ram + 64, "STATUS  TXT", 0x20,
              STATUS_CLUSTER, STATUS_SIZE);
    dir_entry(root_ram + 96, "CONFIG  INI", 0x20,
              cfg_cluster, CONFIG_SIZE);

    for (i = 0; i < (int)CACHE_SECTORS; i++) {
        sector_cache[i].lba = 0xFFFFFFFFu;
        sector_cache[i].pinned = 0;
    }
    cache_victim = 0;
    ejected = 0; prevent_removal = 0;
    prog_state = PROG_IDLE; prog_size = 0;
    prog_received_sectors = 0; prog_error_msg = 0;
    prog_crc_expected = prog_crc_readback = 0;
    last_name[0] = 0; last_size = 0; last_cluster = 0;
    file_data_bytes = 0; total_data_bytes = 0;
    summary_size = 0; summary_counted = 0;
    sense_key = sense_asc = sense_ascq = 0;
    state = BOT_IDLE;
    msc_out_ready = 0; msc_out_len = 0;
    in_flight = 0;
}

/* v3.11: see msc.h. Only the cached identity/capacity
 * change; BPB/FAT/root geometry stays as mounted. */
int msc_update_jedec(const uint8_t jedec[3],
                     uint32_t capacity_bytes, int fallback){
    int changed = memcmp(jedec_id, jedec, 3) ||
                  chip_capacity != capacity_bytes;
    if (changed && (prog_state == PROG_RECEIVING ||
                    prog_state == PROG_VERIFYING))
        return -1;
    jedec_id[0] = jedec[0]; jedec_id[1] = jedec[1];
    jedec_id[2] = jedec[2];
    chip_capacity = capacity_bytes;
    capacity_fallback = fallback;
    volume_mismatch =
        vol_capacity != capacity_bytes + VOL_MARGIN_BYTES;
    return volume_mismatch ? 0 : 1;
}

static uint32_t cluster_first_lba(uint32_t cluster){
    return vol_data_start + (cluster - 2) * vol_spc;
}

/* ---- streaming programmer v2.3 ----
 * Data sectors are programmed as they arrive (no staging):
 * LBA -> cluster -> FAT chain index -> file offset. NOR pages
 * can be programmed in any order once their 4KB block is
 * erased, so out-of-order data is fine; only sectors whose
 * cluster mapping is not known yet (FAT/dir not updated) wait
 * in a 16KB reorder window. CRC32 of the received file is
 * kept as a segment-combine tree (crc32_combine over 512B
 * leaves), so CRC also works for any arrival order without
 * storing the file. CRC length is file size rounded up to
 * 512B (final-sector padding as written by the host), clamped
 * to chip capacity; verify reads back the same range. */
/* v3: table CRC32 (was bitwise; ~5x faster, matters at
 * 64MB x2 passes: receive + verify). */
static const uint32_t crc32_table[256] = {
    0x00000000u,0x77073096u,0xEE0E612Cu,0x990951BAu,
    0x076DC419u,0x706AF48Fu,0xE963A535u,0x9E6495A3u,
    0x0EDB8832u,0x79DCB8A4u,0xE0D5E91Eu,0x97D2D988u,
    0x09B64C2Bu,0x7EB17CBDu,0xE7B82D07u,0x90BF1D91u,
    0x1DB71064u,0x6AB020F2u,0xF3B97148u,0x84BE41DEu,
    0x1ADAD47Du,0x6DDDE4EBu,0xF4D4B551u,0x83D385C7u,
    0x136C9856u,0x646BA8C0u,0xFD62F97Au,0x8A65C9ECu,
    0x14015C4Fu,0x63066CD9u,0xFA0F3D63u,0x8D080DF5u,
    0x3B6E20C8u,0x4C69105Eu,0xD56041E4u,0xA2677172u,
    0x3C03E4D1u,0x4B04D447u,0xD20D85FDu,0xA50AB56Bu,
    0x35B5A8FAu,0x42B2986Cu,0xDBBBC9D6u,0xACBCF940u,
    0x32D86CE3u,0x45DF5C75u,0xDCD60DCFu,0xABD13D59u,
    0x26D930ACu,0x51DE003Au,0xC8D75180u,0xBFD06116u,
    0x21B4F4B5u,0x56B3C423u,0xCFBA9599u,0xB8BDA50Fu,
    0x2802B89Eu,0x5F058808u,0xC60CD9B2u,0xB10BE924u,
    0x2F6F7C87u,0x58684C11u,0xC1611DABu,0xB6662D3Du,
    0x76DC4190u,0x01DB7106u,0x98D220BCu,0xEFD5102Au,
    0x71B18589u,0x06B6B51Fu,0x9FBFE4A5u,0xE8B8D433u,
    0x7807C9A2u,0x0F00F934u,0x9609A88Eu,0xE10E9818u,
    0x7F6A0DBBu,0x086D3D2Du,0x91646C97u,0xE6635C01u,
    0x6B6B51F4u,0x1C6C6162u,0x856530D8u,0xF262004Eu,
    0x6C0695EDu,0x1B01A57Bu,0x8208F4C1u,0xF50FC457u,
    0x65B0D9C6u,0x12B7E950u,0x8BBEB8EAu,0xFCB9887Cu,
    0x62DD1DDFu,0x15DA2D49u,0x8CD37CF3u,0xFBD44C65u,
    0x4DB26158u,0x3AB551CEu,0xA3BC0074u,0xD4BB30E2u,
    0x4ADFA541u,0x3DD895D7u,0xA4D1C46Du,0xD3D6F4FBu,
    0x4369E96Au,0x346ED9FCu,0xAD678846u,0xDA60B8D0u,
    0x44042D73u,0x33031DE5u,0xAA0A4C5Fu,0xDD0D7CC9u,
    0x5005713Cu,0x270241AAu,0xBE0B1010u,0xC90C2086u,
    0x5768B525u,0x206F85B3u,0xB966D409u,0xCE61E49Fu,
    0x5EDEF90Eu,0x29D9C998u,0xB0D09822u,0xC7D7A8B4u,
    0x59B33D17u,0x2EB40D81u,0xB7BD5C3Bu,0xC0BA6CADu,
    0xEDB88320u,0x9ABFB3B6u,0x03B6E20Cu,0x74B1D29Au,
    0xEAD54739u,0x9DD277AFu,0x04DB2615u,0x73DC1683u,
    0xE3630B12u,0x94643B84u,0x0D6D6A3Eu,0x7A6A5AA8u,
    0xE40ECF0Bu,0x9309FF9Du,0x0A00AE27u,0x7D079EB1u,
    0xF00F9344u,0x8708A3D2u,0x1E01F268u,0x6906C2FEu,
    0xF762575Du,0x806567CBu,0x196C3671u,0x6E6B06E7u,
    0xFED41B76u,0x89D32BE0u,0x10DA7A5Au,0x67DD4ACCu,
    0xF9B9DF6Fu,0x8EBEEFF9u,0x17B7BE43u,0x60B08ED5u,
    0xD6D6A3E8u,0xA1D1937Eu,0x38D8C2C4u,0x4FDFF252u,
    0xD1BB67F1u,0xA6BC5767u,0x3FB506DDu,0x48B2364Bu,
    0xD80D2BDAu,0xAF0A1B4Cu,0x36034AF6u,0x41047A60u,
    0xDF60EFC3u,0xA867DF55u,0x316E8EEFu,0x4669BE79u,
    0xCB61B38Cu,0xBC66831Au,0x256FD2A0u,0x5268E236u,
    0xCC0C7795u,0xBB0B4703u,0x220216B9u,0x5505262Fu,
    0xC5BA3BBEu,0xB2BD0B28u,0x2BB45A92u,0x5CB36A04u,
    0xC2D7FFA7u,0xB5D0CF31u,0x2CD99E8Bu,0x5BDEAE1Du,
    0x9B64C2B0u,0xEC63F226u,0x756AA39Cu,0x026D930Au,
    0x9C0906A9u,0xEB0E363Fu,0x72076785u,0x05005713u,
    0x95BF4A82u,0xE2B87A14u,0x7BB12BAEu,0x0CB61B38u,
    0x92D28E9Bu,0xE5D5BE0Du,0x7CDCEFB7u,0x0BDBDF21u,
    0x86D3D2D4u,0xF1D4E242u,0x68DDB3F8u,0x1FDA836Eu,
    0x81BE16CDu,0xF6B9265Bu,0x6FB077E1u,0x18B74777u,
    0x88085AE6u,0xFF0F6A70u,0x66063BCAu,0x11010B5Cu,
    0x8F659EFFu,0xF862AE69u,0x616BFFD3u,0x166CCF45u,
    0xA00AE278u,0xD70DD2EEu,0x4E048354u,0x3903B3C2u,
    0xA7672661u,0xD06016F7u,0x4969474Du,0x3E6E77DBu,
    0xAED16A4Au,0xD9D65ADCu,0x40DF0B66u,0x37D83BF0u,
    0xA9BCAE53u,0xDEBB9EC5u,0x47B2CF7Fu,0x30B5FFE9u,
    0xBDBDF21Cu,0xCABAC28Au,0x53B39330u,0x24B4A3A6u,
    0xBAD03605u,0xCDD70693u,0x54DE5729u,0x23D967BFu,
    0xB3667A2Eu,0xC4614AB8u,0x5D681B02u,0x2A6F2B94u,
    0xB40BBE37u,0xC30C8EA1u,0x5A05DF1Bu,0x2D02EF8Du,
};
static uint32_t crc32_update(uint32_t crc, const uint8_t *buf,
                             uint32_t len){
    uint32_t i;
    crc = ~crc;
    for (i = 0; i < len; i++)
        crc = crc32_table[(crc ^ buf[i]) & 0xFFu] ^ (crc >> 8);
    return ~crc;
}
/* crc32_combine: CRC(A||B) = advance(crc(A), len(B)) ^ crc(B),
 * where advance() feeds len(B) zero bytes into the raw CRC
 * register (a GF(2)-linear operator, exponentiated by
 * squaring). Verified against zlib crc32 in host tests. */
static uint32_t crc_advance_byte(uint32_t r){
    int k;
    for (k = 0; k < 8; k++)
        r = (r >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(r & 1u));
    return r;
}
/* v3.12: inverse of crc_advance_byte. One forward bit step
 * is r = (r>>1) ^ (poly if old LSB); the poly MSB is 1 and
 * (r>>1) MSB is 0, so the result MSB reveals the old LSB
 * and the step unwinds exactly. advance^len is therefore
 * invertible, which the rewrite delta accumulator relies
 * on (see prog_rewrite_delta_acc). */
static uint32_t crc_retreat_byte(uint32_t r){
    int k;
    for (k = 0; k < 8; k++)
        r = (r >> 31) ? (((r ^ 0xEDB88320u) << 1) | 1u)
                      : (r << 1);
    return r;
}
static uint32_t lin_apply(const uint32_t *col, uint32_t x){
    uint32_t r = 0; int i;
    for (i = 0; i < 32; i++)
        if ((x >> i) & 1u) r ^= col[i];
    return r;
}
/* advance^len(x) (inverse=0) or retreat^len(x) (inverse=1):
 * GF(2)-linear operator exponentiated by squaring. */
static uint32_t crc_advance_pow(uint32_t x, uint32_t len,
                                int inverse){
    uint32_t base[32], result[32], tmp[32];
    int i;
    if (!len) return x;
    for (i = 0; i < 32; i++) {
        base[i] = inverse ? crc_retreat_byte(1u << i)
                          : crc_advance_byte(1u << i);
        result[i] = 1u << i;
    }
    while (len) {
        if (len & 1u) {
            for (i = 0; i < 32; i++)
                tmp[i] = lin_apply(base, result[i]);
            memcpy(result, tmp, sizeof(result));
        }
        len >>= 1;
        if (!len) break;
        for (i = 0; i < 32; i++)
            tmp[i] = lin_apply(base, base[i]);
        memcpy(base, tmp, sizeof(base));
    }
    return lin_apply(result, x);
}
static uint32_t crc32_combine_(uint32_t crc1, uint32_t crc2,
                               uint32_t len2){
    if (!len2) return crc1;
    return crc_advance_pow(crc1, len2, 0) ^ crc2;
}

static void prog_set_error(const char *msg){
    /* v3.10: never overwrite PASS/FAIL. A bus reset during a
     * blocking erase/program/recovery sets FAIL from the ISR;
     * the op then times out and must not resurrect the run
     * (ERROR -> cleared -> RECEIVING) behind the host. */
    if (prog_state == PROG_ERROR || prog_state == PROG_FAIL ||
        prog_state == PROG_PASS) return;
    prog_state = PROG_ERROR;
    prog_error_msg = msg;
    log_begin(); log_str("ERROR: "); log_str(msg); log_end();
    msc_led_result(0);
}
static void prog_reset(void){
    prog_state = PROG_RECEIVING;
    prog_size = 0;
    prog_received_sectors = 0;
    prog_crc_expected = prog_crc_readback = 0;
    prog_crc_invalid = 0;
    prog_prepare_done = 0;
    prog_error_msg = 0;
    prog_interval_count = 0;
    prog_last_log_kb = 0;
    prog_rewrite_count = 0;
    prog_rewrite_delta_acc = 0;
    prog_data_err_count = 0;
    prog_unstable_read_count = 0;
    verify_mb_crc = 0;
    verify_bad_mb_count = 0;
    verify_first_bad_mb = -1;
    memset(prog_mb_crc, 0, sizeof(prog_mb_crc));
    prog_complete_ms = 0;
    prog_complete_valid = 0;
    prog_complete_log_done = 0;
    prog_complete_size = 0;
    prog_complete_received = 0;
    prog_chain_cache_valid = 0;
    prog_chain_cache_cluster = 0;
    prog_chain_cache_idx = -1;
    prog_base = cfg.offset;   /* snapshot: mid-copy config
                               * edits apply to the NEXT run */
    prog_verify_skipped = 0;
    prog_start_ms = msc_now_ms();   /* v3.8 timing start */
    prog_verify_start_ms = 0;
    prog_program_ms = prog_verify_ms = prog_total_ms = 0;
    prog_time_valid = 0;
    prog_verify_timed = 0;
    prog_last_sector_ms = prog_start_ms;
    prog_watchdog_log_ms = 0;
    prog_ignore_log_done = 0;
    memset(prog_erased_map, 0, sizeof(prog_erased_map));
    memset(prog_crc_nodes, 0, sizeof(prog_crc_nodes));
    memset(prog_window, 0, sizeof(prog_window));
}
/* Insert [start,start+1) sector interval. 1=new, 0=duplicate,
 * -1=interval table full (too disordered). */
static int prog_interval_add(uint32_t start){
    uint32_t i;
    for (i = 0; i < prog_interval_count; i++) {
        uint32_t s = prog_intervals[i].start;
        uint32_t e = s + prog_intervals[i].count;
        if (start >= s && start < e) return 0;
        if (start == e) {                /* extend right */
            prog_intervals[i].count++;
            /* merge with next if now adjacent */
            if (i + 1 < prog_interval_count &&
                prog_intervals[i + 1].start == start + 1) {
                prog_intervals[i].count +=
                    prog_intervals[i + 1].count;
                memmove(&prog_intervals[i + 1],
                        &prog_intervals[i + 2],
                        (prog_interval_count - i - 2) *
                        sizeof(prog_intervals[0]));
                prog_interval_count--;
            }
            return 1;
        }
        if (start + 1 == s) {            /* extend left */
            prog_intervals[i].start = start;
            prog_intervals[i].count++;
            return 1;
        }
        if (start < s) {                 /* insert before i */
            if (prog_interval_count >= PROG_INTERVALS) return -1;
            memmove(&prog_intervals[i + 1], &prog_intervals[i],
                    (prog_interval_count - i) *
                    sizeof(prog_intervals[0]));
            prog_intervals[i].start = start;
            prog_intervals[i].count = 1;
            prog_interval_count++;
            return 1;
        }
    }
    if (prog_interval_count >= PROG_INTERVALS) return -1;
    prog_intervals[prog_interval_count].start = start;
    prog_intervals[prog_interval_count].count = 1;
    prog_interval_count++;
    return 1;
}
/* SMCPKG_SUPPORT>>>GrokBuildXXX */
/* static void prog_crc_insert(uint32_t start_sec, uint32_t crc){ */
#ifdef MSC_HOST_TEST
void prog_crc_insert(uint32_t start_sec, uint32_t crc){
#else
static void prog_crc_insert(uint32_t start_sec, uint32_t crc){
#endif
/* SMCPKG_SUPPORT<<<GrokBuildYYY */
    uint32_t i, host;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* Merging one neighbor and returning left the other
     * neighbor in its own slot. A sector that fills the gap
     * between [A..sec-1] and [sec+1..B] must fold both,
     * or a 64MB out-of-order copy exhausts the 96 nodes.
     * for (i = 0; i < PROG_CRC_NODES; i++) {
     *     if (!prog_crc_nodes[i].valid) continue;
     *     if (prog_crc_nodes[i].start + prog_crc_nodes[i].len ==
     *         start_sec) {
     *         prog_crc_nodes[i].crc = crc32_combine_(
     *             prog_crc_nodes[i].crc, crc, SECTOR_SIZE);
     *         prog_crc_nodes[i].len++;
     *         return;
     *     }
     *     if (start_sec + 1 == prog_crc_nodes[i].start) {
     *         prog_crc_nodes[i].crc = crc32_combine_(
     *             crc, prog_crc_nodes[i].crc,
     *             prog_crc_nodes[i].len * SECTOR_SIZE);
     *         prog_crc_nodes[i].start = start_sec;
     *         prog_crc_nodes[i].len++;
     *         return;
     *     }
     * }
     */
    host = PROG_CRC_NODES;
    for (i = 0; i < PROG_CRC_NODES; i++) {
        if (!prog_crc_nodes[i].valid) continue;
        if (prog_crc_nodes[i].start + prog_crc_nodes[i].len ==
            start_sec) {
            prog_crc_nodes[i].crc = crc32_combine_(
                prog_crc_nodes[i].crc, crc, SECTOR_SIZE);
            prog_crc_nodes[i].len++;
            host = i;
            break;
        }
        if (start_sec + 1 == prog_crc_nodes[i].start) {
            prog_crc_nodes[i].crc = crc32_combine_(
                crc, prog_crc_nodes[i].crc,
                prog_crc_nodes[i].len * SECTOR_SIZE);
            prog_crc_nodes[i].start = start_sec;
            prog_crc_nodes[i].len++;
            host = i;
            break;
        }
    }
    if (host == PROG_CRC_NODES) {
        for (i = 0; i < PROG_CRC_NODES; i++) {
            if (!prog_crc_nodes[i].valid) {
                prog_crc_nodes[i].valid = 1;
                prog_crc_nodes[i].start = start_sec;
                prog_crc_nodes[i].len = 1;
                prog_crc_nodes[i].crc = crc;
                return;
            }
        }
        prog_crc_invalid = 1;            /* tree full */
        return;
    }
    /* Nodes are unsorted, so the other neighbor can sit in
     * any slot. One sector bridges at most one extra node. */
    for (i = 0; i < PROG_CRC_NODES; i++) {
        if (i == host || !prog_crc_nodes[i].valid) continue;
        if (prog_crc_nodes[host].start +
            prog_crc_nodes[host].len ==
            prog_crc_nodes[i].start) {
            prog_crc_nodes[host].crc = crc32_combine_(
                prog_crc_nodes[host].crc,
                prog_crc_nodes[i].crc,
                prog_crc_nodes[i].len * SECTOR_SIZE);
            prog_crc_nodes[host].len += prog_crc_nodes[i].len;
            prog_crc_nodes[i].valid = 0;
            return;
        }
        if (prog_crc_nodes[i].start + prog_crc_nodes[i].len ==
            prog_crc_nodes[host].start) {
            prog_crc_nodes[host].crc = crc32_combine_(
                prog_crc_nodes[i].crc,
                prog_crc_nodes[host].crc,
                prog_crc_nodes[host].len * SECTOR_SIZE);
            prog_crc_nodes[host].start = prog_crc_nodes[i].start;
            prog_crc_nodes[host].len += prog_crc_nodes[i].len;
            prog_crc_nodes[i].valid = 0;
            return;
        }
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
#ifdef MSC_HOST_TEST
void msc_test_crc_reset(void){
    memset(prog_crc_nodes, 0, sizeof(prog_crc_nodes));
    prog_crc_invalid = 0;
}
int msc_test_crc_invalid(void){ return prog_crc_invalid; }
unsigned msc_test_crc_count(void){
    unsigned n = 0;
    uint32_t i;
    for (i = 0; i < PROG_CRC_NODES; i++)
        if (prog_crc_nodes[i].valid) n++;
    return n;
}
int msc_test_crc_only(uint32_t *start, uint32_t *len, uint32_t *crc){
    uint32_t i;
    unsigned n = 0;
    for (i = 0; i < PROG_CRC_NODES; i++) {
        if (!prog_crc_nodes[i].valid) continue;
        n++;
        if (start) *start = prog_crc_nodes[i].start;
        if (len) *len = prog_crc_nodes[i].len;
        if (crc) *crc = prog_crc_nodes[i].crc;
    }
    return n == 1;
}
#endif
static int prog_block_erased(uint32_t block){
    return (prog_erased_map[block >> 3] >> (block & 7u)) & 1u;
}
static void prog_mark_erased(uint32_t block){
    prog_erased_map[block >> 3] |= (uint8_t)(1u << (block & 7u));
}
/* v3.3: before the first erase/program of a run, main.c
 * re-verifies JEDEC ID 8/8 at the negotiated SPI speed and
 * drops speed on mismatch. If even 6MHz mismatches, refuse:
 * programming at an unstable clock corrupts silently (the
 * 2026-12-17 24MHz CRC-fail). Checked here as well as in
 * prog_on_file so no data path can reach flash unchecked. */
static int prog_prepare_once(void){
    if (prog_prepare_done) return 1;
    prog_prepare_done = 1;
    if (!prog_flash_prepare()) {
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* prog_set_error("SPI ID unstable at 6MHz, refused"); */
        prog_set_error("SPI ID unstable at slowest clock, refused");
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        return 0;
    }
    return 1;
}
/* v3 erase strategy: 64KB block erase (BE4B, typ 0.28s) is
 * ~1.7x faster per byte than sixteen 4KB sector erases
 * (typ 30ms each = 0.48s) on MX25L51245G-class parts.
 * Chip erase (typ 200s) is NOT used: it would stall BOT far
 * past host timeouts and cannot overlap streaming.
 * Use BE64 only when none of the 16 sub-blocks was erased
 * yet (a partially programmed region must never be block-
 * erased, e.g. rewrite RMW) and the file is known/seen to
 * be large: prog_size covers the whole region, or >1MB
 * already received / declared. Small files keep 4KB erase
 * so data beyond a small image is preserved. Tail region
 * of a large file is block-erased whole (bytes past EOF in
 * the last 64KB become FF) -- documented in README. */
static int prog_erase_block(uint32_t block){
    uint32_t region, i;
    int any_erased = 0, all_erased = 1;
    if (prog_block_erased(block)) return 1;
    region = block & ~15u;
    for (i = 0; i < 16; i++) {
        if (prog_block_erased(region + i)) any_erased = 1;
        else all_erased = 0;
    }
    if (all_erased) return 1;
    if (!any_erased &&
        ((prog_size && prog_base + prog_size >= (region + 16) * PROG_BLOCK) ||
         prog_size > 1024u * 1024u ||
         prog_received_sectors * SECTOR_SIZE > 1024u * 1024u)) {
        if (!prog_flash_erase64k(region * PROG_BLOCK)) {
            prog_set_error("block erase timeout");
            return 0;
        }
        for (i = 0; i < 16; i++) prog_mark_erased(region + i);
        return 1;
    }
    if (!prog_flash_erase4k(block * PROG_BLOCK)) {
        prog_set_error("sector erase timeout");
        return 0;
    }
    prog_mark_erased(block);
    return 1;
}
/* Program the non-FF pages of prog_rmw (one 4KB block). */
static int prog_program_block_pages(uint32_t block){
    uint32_t p;
    for (p = 0; p < PROG_BLOCK; p += 256) {
        uint32_t j; int all_ff = 1;
        for (j = 0; j < 256; j++)
            if (prog_rmw[p + j] != 0xFF) { all_ff = 0; break; }
        if (!all_ff &&
            !prog_flash_program(block * PROG_BLOCK + p,
                                prog_rmw + p, 256))
            return 0;
    }
    return 1;
}
/* Rewrite a whole 4KB block with buf merged at addr (RMW).
 * Used for sector rewrites and for v3.9 retry after a
 * partial program: re-programming a half-programmed page
 * without erase is not guaranteed, so erase first. Other
 * sectors already in the block are preserved via readback.
 * Returns 1 ok; on flash failure the caller may recover
 * (prog_flash_recover) and call again. No error state is
 * set here.
 * v3.10: *image_ready tracks that prog_rmw already holds
 * the full correct block image. A retry after the erase
 * (or a page program) failed part-way must reuse that
 * image, NOT re-read flash: the block then holds a
 * half-programmed copy of the preserved sectors, and
 * re-reading it loses their un-programmed bytes for good
 * (audit 2026-12-18: prior sector page read back FF in
 * its second half, CRC mismatch). Only a failed initial
 * read leaves *image_ready=0 so the retry re-reads. */
static int prog_rewrite_block(uint32_t addr, const uint8_t *buf,
                              uint32_t len, int *image_ready){
    uint32_t block = addr / PROG_BLOCK;
    if (!*image_ready) {
        if (!prog_flash_read(block * PROG_BLOCK, prog_rmw,
                             PROG_BLOCK))
            return 0;
        memcpy(prog_rmw + (addr % PROG_BLOCK), buf, len);
        *image_ready = 1;
    }
    prog_erased_map[block >> 3] &=
        (uint8_t)~(1u << (block & 7u));
    if (!prog_flash_erase4k(block * PROG_BLOCK))
        return 0;
    prog_mark_erased(block);
    return prog_program_block_pages(block);
}
/* v3.13: fold one sector CRC (first write) or CRC delta
 * (rewrite old^new) into the per-MB accumulator. */
static void prog_mb_fold(uint32_t offset, uint32_t sector_crc){
    uint32_t mb = offset >> 20;
    if (mb >= PROG_MB_COUNT) return;
    prog_mb_crc[mb] ^= crc_advance_pow(
        sector_crc, (offset & 0xFFFFFu) + SECTOR_SIZE, 1);
}
/* v3.13: read back a just-programmed sector and compare.
 * Catches program bit errors / busy-ignored commands at
 * marginal SPI speeds while buf is still available to
 * retry, instead of discovering them as a whole-file CRC
 * mismatch 7 minutes later. A mismatch is re-read once:
 * if the second read matches, it was a read glitch
 * (counted, speed dropped, data accepted); if both reads
 * disagree with buf, the programmed data is wrong. */
static int prog_readback_ok(uint32_t addr, const uint8_t *buf,
                            uint32_t len){
    int matches = 0, i;
    if (!prog_flash_read(addr, prog_verify_buf, len))
        return 0;
    if (!memcmp(prog_verify_buf, buf, len)) return 1;
    /* v3.17: vote with 3 re-reads before declaring a data
     * error / dropping speed / RMW-rewriting the sector.
     * One mismatching read on marginal wiring is as likely
     * a read glitch as a program error; v3.16 dropped speed
     * (and learned a persistent cap) on the first mismatch
     * that a single re-read could not confirm, then the
     * recovery path died. >=2 matching re-reads: data is
     * correct, count a glitch, keep speed. Exactly 1:
     * data probably correct but reads are marginal, accept
     * and drop speed. 0: real program error. */
    for (i = 0; i < 3; i++) {
        if (prog_flash_read(addr, prog_verify_buf, len) &&
            !memcmp(prog_verify_buf, buf, len))
            matches++;
    }
    if (!matches) return 0;
    prog_unstable_read_count++;
    log_begin();
    log_str("unstable flash read addr=");
    log_u32(addr);
    log_str(" (");
    log_u32((uint32_t)matches);
    log_str("/3 re-reads OK");
    log_str(matches >= 2 ? ", read glitch, keeping speed)"
                         : ", marginal, dropping SPI speed)");
    log_end();
    if (matches < 2) prog_flash_speed_drop();
    return 1;
}
/* v3.13: after an RMW block rewrite, verify the WHOLE 4KB
 * block against the merged image, not just the rewritten
 * sector: the rewrite re-programs preserved sectors too,
 * and a bit error there (sim64 scenario J) otherwise slips
 * past the sector readback and surfaces as a CRC mismatch
 * in a sector nobody rewrote. Chunked through the 512B
 * verify buffer; a chunk mismatch is re-read once to
 * distinguish read glitch from programmed-data error. */
static int prog_readback_block_ok(uint32_t block_addr,
                                  const uint8_t *image){
    uint32_t off;
    for (off = 0; off < PROG_BLOCK; off += SECTOR_SIZE) {
        if (!prog_flash_read(block_addr + off, prog_verify_buf,
                             SECTOR_SIZE))
            return 0;
        if (!memcmp(prog_verify_buf, image + off, SECTOR_SIZE))
            continue;
        {
            /* v3.17: same 3 re-read vote as prog_readback_ok */
            int matches = 0, i;
            for (i = 0; i < 3; i++) {
                if (prog_flash_read(block_addr + off,
                                    prog_verify_buf,
                                    SECTOR_SIZE) &&
                    !memcmp(prog_verify_buf, image + off,
                            SECTOR_SIZE))
                    matches++;
            }
            if (!matches) return 0;
            prog_unstable_read_count++;
            log_begin();
            log_str("unstable flash read addr=");
            log_u32(block_addr + off);
            log_str(" (");
            log_u32((uint32_t)matches);
            log_str("/3 re-reads OK");
            log_str(matches >= 2 ?
                    ", read glitch, keeping speed)" :
                    ", marginal, dropping SPI speed)");
            log_end();
            if (matches < 2) prog_flash_speed_drop();
            continue;
        }
    }
    return 1;
}
static void prog_note_data_error(uint32_t offset){
    prog_data_err_count++;
    if (prog_data_err_count <= 4) {
        log_begin();
        log_str("data verify error offset=");
        log_u32(offset);
        log_str(" (readback != written, retrying)");
        log_end();
    }
    prog_flash_speed_drop();
}
/* Program one 512B file sector at byte offset. */
static void prog_program_sector(uint32_t offset,
                                const uint8_t *buf){
    /* offset = file offset; flash addr = prog_base + offset
     * (CONFIG.INI offset, 4KB aligned, snapshot at reset).
     * Intervals/CRC keep file offsets; erase/program/read
     * use the flash address. */
    uint32_t addr = prog_base + offset;
    uint32_t block = addr / PROG_BLOCK;
    uint32_t len = SECTOR_SIZE;
    int dup;
    if (prog_state != PROG_RECEIVING) return;
    if (!prog_prepare_once()) return;
    if (addr >= chip_capacity || addr >= PROG_MAX_BYTES)
        return; /* preallocated beyond chip/EOF: ignore */
    if (len > chip_capacity - addr) len = chip_capacity - addr;
    dup = prog_interval_add(offset / SECTOR_SIZE);
    if (dup < 0) {
        prog_set_error("too disordered (interval table full)");
        return;
    }
    if (dup == 0) {
        /* Rewrite of an already-programmed sector: identical
         * data is ignored; different data needs block RMW and
         * invalidates the streamed CRC. */
        if (!prog_flash_read(addr, prog_rmw, SECTOR_SIZE)) {
            prog_set_error("flash read timeout");
            return;
        }
        /* v3.13: old_crc below is folded into the expected
         * CRC, so a glitched read of the old sector poisons
         * the accounting even if the rewrite itself lands
         * perfectly (expected CRC then differs run to run).
         * Read twice; on disagreement drop speed and take a
         * third read as the old content. */
        if (prog_flash_read(addr, prog_verify_buf,
                            SECTOR_SIZE) &&
            memcmp(prog_rmw, prog_verify_buf, SECTOR_SIZE)) {
            prog_unstable_read_count++;
            log_begin();
            log_str("unstable flash read offset=");
            log_u32(offset);
            log_str(" (old sector, dropping SPI speed)");
            log_end();
            prog_flash_speed_drop();
            if (!prog_flash_read(addr, prog_rmw, SECTOR_SIZE)) {
                prog_set_error("flash read timeout");
                return;
            }
        }
        if (!memcmp(prog_rmw, buf, len)) {
            prog_last_sector_ms = msc_now_ms();
            if (prog_complete_valid)
                prog_complete_ms = prog_last_sector_ms;
            return;
        }
        {
            uint32_t sec = offset / SECTOR_SIZE;
            uint32_t old_crc = crc32_update(0, prog_rmw,
                                            SECTOR_SIZE);
            uint32_t new_crc = crc32_update(0, buf,
                                            SECTOR_SIZE);
            int attempt, ok = 0, image_ready = 0;
            for (attempt = 0; attempt < 3 && !ok; attempt++) {
                if (attempt) {
                    if (prog_state != PROG_RECEIVING) break;
                    if (!prog_flash_recover()) break;
                }
                ok = prog_rewrite_block(addr, buf, len,
                                        &image_ready);
                if (ok && !prog_readback_block_ok(
                        addr & ~(PROG_BLOCK - 1u), prog_rmw)) {
                    ok = 0;
                    prog_note_data_error(offset);
                }
                if (!ok)
                    log_simple("rewrite failed, recovering...");
            }
            if (!ok) {
                prog_set_error("page program timeout "
                               "(rewrite, recovery failed)");
                return;
            }
            /* v3.12: fold the delta into the O(1)
             * accumulator only once the rewrite landed.
             * Unlimited rewrites, same sector included. */
            prog_rewrite_delta_acc ^= crc_advance_pow(
                old_crc ^ new_crc,
                (sec + 1u) * SECTOR_SIZE, 1);
            prog_mb_fold(offset, old_crc ^ new_crc);
            prog_rewrite_count++;
            prog_last_sector_ms = msc_now_ms();
            if (prog_complete_valid)
                prog_complete_ms = prog_last_sector_ms;
            if (prog_rewrite_count <= 4) {
                log_begin();
                log_str("sector rewritten offset=");
                log_u32(offset);
                log_str(" (final data wins, CRC adjusted)");
                log_end();
            }
        }
        return;
    }
    /* v3.9: no erase-ahead (single-threaded streaming gains
     * nothing from it, and an erase-ahead failure used to
     * fail the whole run before the current sector was
     * even programmed). Erase+program with recovery retry:
     * a transient timeout (chip busy/brownout, ID FF) is
     * recovered and the sector rewritten via block RMW
     * instead of failing the run and discarding the rest
     * of the copy (2026-12-18 64MB stall). */
    {
        int attempt, ok = 0, need_rmw = 0, image_ready = 0;
        for (attempt = 0; attempt < 3 && !ok; attempt++) {
            uint32_t done = 0;
            if (attempt) {
                log_begin();
                log_str("flash op failed offset=");
                log_u32(offset);
                log_str(", recovery attempt ");
                log_u32((uint32_t)attempt);
                log_end();
                if (prog_state != PROG_RECEIVING) break;
                if (!prog_flash_recover()) break;
                if (need_rmw) {
                    ok = prog_rewrite_block(addr, buf, len,
                                            &image_ready);
                    if (ok && !prog_readback_block_ok(
                            addr & ~(PROG_BLOCK - 1u), prog_rmw)) {
                        ok = 0;
                        prog_note_data_error(offset);
                    }
                    continue;
                }
                /* v3.10: the ERASE failed, so the block may
                 * still hold the OLD image. Retrying via RMW
                 * would preserve those old bytes in the
                 * not-yet-received sectors, mark the block
                 * erased, and later sectors would program
                 * over old data (NOR AND corruption; silent
                 * PASS with verify=off). Fall through and
                 * re-erase + program directly instead. RMW
                 * is only for a failed PROGRAM, where the
                 * block was already erased this run and its
                 * other sectors are this run's data or FF. */
            }
            if (!prog_erase_block(block)) {
                if (prog_state != PROG_ERROR) break;
                /* prog_erase_block set the error state;
                 * clear it and retry via recovery below. */
                prog_state = PROG_RECEIVING;
                prog_error_msg = 0;
                continue;
            }
            ok = 1;
            while (done < len) {
                uint32_t page = 256u - ((addr + done) & 0xFFu);
                uint32_t j; int all_ff = 1;
                if (page > len - done) page = len - done;
                /* erased block reads FF; skip all-FF pages */
                for (j = 0; j < page; j++)
                    if (buf[done + j] != 0xFF) { all_ff = 0; break; }
                if (all_ff) { done += page; continue; }
                if (!prog_flash_program(addr + done, buf + done,
                                        page)) {
                    ok = 0;
                    need_rmw = 1; /* page may be half-done */
                    break;
                }
                done += page;
            }
            /* v3.13: verify the sector landed as written;
             * a mismatch retries via block RMW at a dropped
             * SPI speed (need_rmw: page may be half-done). */
            if (ok && !prog_readback_ok(addr, buf, len)) {
                ok = 0;
                need_rmw = 1;
                prog_note_data_error(offset);
            }
        }
        if (!ok) {
            prog_set_error("page program timeout "
                           "(recovery failed)");
            return;
        }
    }
    prog_received_sectors++;
    prog_last_sector_ms = msc_now_ms();
    prog_check_complete();
    {
        uint32_t sec_crc = crc32_update(0, buf, SECTOR_SIZE);
        prog_crc_insert(offset / SECTOR_SIZE, sec_crc);
        prog_mb_fold(offset, sec_crc);
    }
    if ((prog_received_sectors * SECTOR_SIZE) /
            (4u * 1024u * 1024u) > prog_last_log_kb) {
        prog_last_log_kb = (prog_received_sectors * SECTOR_SIZE) /
                           (4u * 1024u * 1024u);
        log_begin();
        log_str("programming... ");
        log_u32(prog_received_sectors * SECTOR_SIZE /
                (1024u * 1024u));
        log_str(" MB received");
        if (prog_size) {
            log_str(" / ");
            log_u32(prog_size / (1024u * 1024u));
            log_str(" MB");
        }
        log_end();
    }
}
/* Cluster -> chain index, -1 if not (yet) in chain. */
static int32_t prog_cluster_index(uint32_t cluster){
    uint32_t c = last_cluster, idx = 0, guard;
    if (cluster == last_cluster) return 0;
    if (prog_chain_cache_idx >= 0 &&
        prog_chain_cache_cluster >= 2 &&
        cluster >= prog_chain_cache_cluster) {
        c = prog_chain_cache_cluster;
        idx = (uint32_t)prog_chain_cache_idx;
        if (cluster == c) return (int32_t)idx;
    }
    for (guard = 0; guard < vol_clusters + 2; guard++) {
        uint32_t next;
        if (c < 2 || c >= vol_clusters + 2) return -1;
        if ((c * 2u) + 1u >= sizeof(fat_ram)) return -1;
        next = get_le16(fat_ram + c * 2u);
        if (next >= 0xFFF8u) return -1;  /* end of chain */
        if (next < 2) return -1;         /* free/bad: not updated */
        idx++;
        if (next == cluster) {
            prog_chain_cache_cluster = cluster;
            prog_chain_cache_idx = (int32_t)idx;
            return (int32_t)idx;
        }
        c = next;
    }
    return -1;
}
static int prog_try_map_sector(uint32_t lba, const uint8_t *buf,
                               int contiguous_fallback){
    uint32_t rel, cluster, off_in_cluster;
    int32_t idx;
    if (lba < vol_data_start) return 1;  /* not data: consumed */
    rel = lba - vol_data_start;
    cluster = 2 + rel / vol_spc;
    off_in_cluster = rel % vol_spc;
    if (cluster == README_CLUSTER || cluster == STATUS_CLUSTER ||
            cluster == cfg_cluster || cluster == cfg_file_cluster)
        return 1;
    idx = prog_cluster_index(cluster);
    if (idx < 0 && contiguous_fallback &&
        cluster >= last_cluster)
        idx = (int32_t)(cluster - last_cluster);
    if (idx < 0) return 0;               /* mapping unknown */
    {
        uint32_t offset = ((uint32_t)idx * vol_spc +
                           off_in_cluster) * SECTOR_SIZE;
        /* v2.3: directory size is provisional during copy
         * (host updates it in batches, data may already be
         * ahead). Never drop sectors beyond it; finalize
         * CRC length uses the final size. */
        prog_program_sector(offset, buf);
    }
    return 1;
}
/* Clusters in the file chain if it reaches EOC, else 0. */
static uint32_t prog_chain_clusters(void){
    uint32_t c = last_cluster, n = 0, guard;
    if (c < 2) return 0;
    for (guard = 0; guard < vol_clusters + 2; guard++) {
        uint32_t next;
        if (c < 2 || c >= vol_clusters + 2) return 0;
        if ((c * 2u) + 1u >= sizeof(fat_ram)) return 0;
        n++;
        next = get_le16(fat_ram + c * 2u);
        if (next >= 0xFFF8u) return n;   /* EOC: complete */
        if (next < 2) return 0;          /* free/bad: incomplete */
        c = next;
    }
    return 0;
}
/* Drop buffered sectors that cannot belong to the file, so
 * system/other-file sectors buffered while the start cluster
 * was still unknown (v2.1) are never mis-programmed by the
 * contiguous fallback. mode 0 (during copy): only when the
 * size is known and a complete chain already covers it --
 * before that the chain may still grow into a buffered
 * cluster. mode 1 (finalize): chain complete -> drop every
 * non-chain sector; chain incomplete -> drop sectors whose
 * cluster is FAT-allocated but not in the chain (remaining
 * FAT-free sectors keep the contiguous fallback). */
static void prog_purge_foreign_window(int mode){
    uint32_t i, chain = prog_chain_clusters();
    if (last_cluster < 2) return;
    if (!mode && (!prog_size || !chain ||
        chain * vol_spc * SECTOR_SIZE < prog_size))
        return;
    for (i = 0; i < PROG_WINDOW_SECTORS; i++) {
        uint32_t cluster;
        if (!prog_window[i].valid) continue;
        if (prog_window[i].lba < vol_data_start) {
            prog_window[i].valid = 0;
            continue;
        }
        cluster = 2 + (prog_window[i].lba - vol_data_start) /
                  vol_spc;
        if (cluster == README_CLUSTER ||
            cluster == STATUS_CLUSTER ||
            cluster == cfg_cluster || cluster == cfg_file_cluster) {
            prog_window[i].valid = 0;
            continue;
        }
        if (prog_cluster_index(cluster) >= 0) continue;
        if (!mode || chain ||
            (cluster * 2u + 1u < sizeof(fat_ram) &&
             get_le16(fat_ram + cluster * 2u) != 0))
            prog_window[i].valid = 0;
    }
}
static void prog_flush_window(int contiguous_fallback){
    int progress = 1;
    while (progress) {
        uint32_t i;
        progress = 0;
        for (i = 0; i < PROG_WINDOW_SECTORS; i++) {
            if (!prog_window[i].valid) continue;
            if (prog_try_map_sector(prog_window[i].lba,
                                    prog_window[i].data,
                                    contiguous_fallback)) {
                prog_window[i].valid = 0;
                progress = 1;
            }
        }
    }
    prog_purge_foreign_window(0);
}
static uint32_t prog_window_used(void){
    uint32_t i, n = 0;
    for (i = 0; i < PROG_WINDOW_SECTORS; i++)
        if (prog_window[i].valid) n++;
    return n;
}
static int prog_window_put(uint32_t lba, const uint8_t *buf){
    uint32_t i;
    for (i = 0; i < PROG_WINDOW_SECTORS; i++) {
        if (prog_window[i].valid && prog_window[i].lba == lba) {
            memcpy(prog_window[i].data, buf, SECTOR_SIZE);
            return 1;
        }
    }
    for (i = 0; i < PROG_WINDOW_SECTORS; i++) {
        if (!prog_window[i].valid) {
            prog_window[i].valid = 1;
            prog_window[i].lba = lba;
            memcpy(prog_window[i].data, buf, SECTOR_SIZE);
            return 1;
        }
    }
    prog_set_error("reorder window overflow (16KB)");
    return 1;
}
/* v3.4: is the detected Flash.rom/.bin entry still present
 * in the root dir with the same start cluster and size?
 * Guards the re-drag restart below against the file having
 * been deleted and its cluster reused by another file. */
static int prog_root_entry_present(void){
    uint32_t i;
    const char *name11 = !strcmp(last_name, "FLASH.BIN") ?
                         "FLASH   BIN" : "FLASH   ROM";
    for (i = 0; i < ROOT_SECTORS * SECTOR_SIZE / 32u; i++) {
        const uint8_t *e = root_ram + i * 32u;
        uint32_t cluster;
        if (e[0] == 0x00 || e[0] == 0xE5) continue;
        if ((e[11] & 0x0Fu) == 0x0Fu) continue;  /* LFN */
        if (e[11] & 0x18u) continue;             /* label/dir */
        if (memcmp(e, name11, 11)) continue;
        cluster = get_le16(e + 26) |
                  ((uint32_t)get_le16(e + 20) << 16);
        if (cluster == last_cluster &&
            get_le32(e + 28) == last_size)
            return 1;
    }
    return 0;
}
/* Data-region sector from write_sector. Returns 1 if consumed
 * by the programmer (skip sector cache). */
static int prog_on_data_sector(uint32_t lba, const uint8_t *buf){
    uint32_t rel, cluster;
    if (!last_name[0])
        return 0;
    rel = lba - vol_data_start;
    cluster = 2 + rel / vol_spc;
    if (cluster == README_CLUSTER || cluster == STATUS_CLUSTER ||
            cluster == cfg_cluster || cluster == cfg_file_cluster)
        return prog_state == PROG_RECEIVING;
    if (prog_state == PROG_PASS || prog_state == PROG_FAIL ||
        prog_state == PROG_ERROR) {
        /* v3.4 re-drag fix: re-copying the same file (same
         * name/size/start cluster) after a finished run may
         * produce a root-dir entry identical to the previous
         * one, which parse_root_sector's no-change check
         * skips -- so is_new never fires, the data sectors
         * were ignored, pre-program ID check never re-ran,
         * and eject/finalize just said "already done" with
         * the old PASS/FAIL still showing. A data sector
         * that maps into the still-present file's chain
         * after a finished run therefore starts a fresh
         * run (with prepare) here. Metadata-only root/FAT
         * rewrites do not restart anything. */
        if (last_cluster < 2 ||
            prog_cluster_index(cluster) < 0 ||
            !prog_root_entry_present())
            return 0;
        /* v3.9: only a sector mapping to file offset 0 may
         * restart a finished/failed run. Mid-copy sectors
         * after an ERROR used to restart repeatedly: each
         * restart discarded the count/intervals, sectors
         * during the refused period were silently dropped,
         * and the run then progressed to ~60MB with the
         * first ~137 sectors missing and no way to PASS
         * (2026-12-18). Now they are consumed+ignored once
         * logged; finalize reports the real error, and a
         * genuine re-drag (offset 0 first) still restarts. */
        {
            int32_t idx = prog_cluster_index(cluster);
            uint32_t rel2 = lba - vol_data_start;
            uint32_t off = ((uint32_t)idx * vol_spc +
                            rel2 % vol_spc) * SECTOR_SIZE;
            if (off != 0) {
                if (!prog_ignore_log_done) {
                    prog_ignore_log_done = 1;
                    log_simple("data after finished/failed run "
                               "ignored (re-drag file to "
                               "reprogram)");
                }
                return 1;
            }
        }
        prog_reset();
        prog_size = last_size;
        file_data_bytes = 0;
        summary_size = 0; summary_counted = 0;
        msc_led_result(-1);
        log_simple("re-drag after finished run: restarting "
                   "streaming program");
        if (!prog_prepare_once()) return 1;
    } else if (prog_state != PROG_RECEIVING) {
        return 0;
    }
    /* v2.1: dir entry exists but start cluster not yet known
     * (host created FLASH.ROM size=0 cluster=0, writes data,
     * updates size/cluster on close -- 2026-12-17 log). The
     * data cannot be mapped yet, and FAT cannot tell file
     * sectors from system sectors at this point, so buffer
     * everything in the window; prog_on_file flushes what
     * maps once the cluster arrives and
     * prog_purge_foreign_window drops the rest. In v2 these
     * sectors only landed in the 4-sector cache and were
     * lost (finalize FAIL incomplete, received 0). */
    if (last_cluster < 2)
        return prog_window_put(lba, buf);
    if (prog_try_map_sector(lba, buf, 0)) return 1;
    /* Mapping unknown: if FAT says this cluster is allocated
     * to something else (chain ended, entry non-free), it is
     * a system/other file sector: ignore. Otherwise buffer. */
    if (cluster * 2u + 1u < sizeof(fat_ram) &&
        get_le16(fat_ram + cluster * 2u) != 0)
        return 0;
    return prog_window_put(lba, buf);
}
static void prog_on_file(int is_new, uint32_t size){
    if (is_new) {
        prog_reset();
        log_simple("streaming program started (erase-on-write)");
        if (!prog_prepare_once()) return;
    }
    if (prog_state != PROG_RECEIVING) return;
    if (size) {
        prog_size = size;
        if (size > chip_capacity - prog_base ||
            prog_base + size > PROG_MAX_BYTES) {
            prog_set_error("offset+file larger than chip capacity, refused");
            return;
        }
    }
    prog_flush_window(0);
    prog_check_complete();
}
static void prog_fail(const char *msg){
    prog_state = PROG_FAIL;
    prog_error_msg = msg;
    prog_time_finish();
    log_begin(); log_str("FAIL: "); log_str(msg); log_end();
    log_total_time();
    msc_led_result(0);
}
void msc_finalize(void){
    uint32_t expected, crc_len;
    if (prog_state == PROG_IDLE) {
        log_simple("finalize: no Flash.rom/Flash.bin received");
        return;
    }
    if (prog_state == PROG_PASS || prog_state == PROG_FAIL) {
        log_simple("finalize: already done (drag again to reprogram)");
        return;
    }
    if (prog_state == PROG_VERIFYING) {
        log_simple("finalize: verify already running");
        return;
    }
    prog_flush_window(0);
    if (prog_window_used())
        prog_purge_foreign_window(1); /* never fallback foreign */
    if (prog_window_used()) {
        log_simple("WARNING: FAT chain incomplete, "
                   "assuming contiguous clusters");
        prog_flush_window(1);
    }
    if (prog_state == PROG_ERROR) {
        prog_fail(prog_error_msg ? prog_error_msg : "error");
        return;
    }
    if (!prog_size) {
        prog_fail("incomplete: file size never finalized by host");
        return;
    }
    expected = (prog_size + SECTOR_SIZE - 1) / SECTOR_SIZE;
    if (prog_window_used() ||
        prog_received_sectors < expected ||
        prog_interval_count != 1 ||
        prog_intervals[0].start != 0 ||
        prog_intervals[0].count < expected) {
        log_begin();
        log_str("received "); log_u32(prog_received_sectors);
        log_str(" of ");      log_u32(expected);
        log_str(" sectors, intervals=");
        log_u32(prog_interval_count);
        log_str(" first=");
        log_u32(prog_interval_count ? prog_intervals[0].start : 0);
        log_end();
        prog_fail("incomplete copy (cancelled/unplugged?)");
        return;
    }
    if (!cfg.verify) {
        /* v3.7 verify=off: completeness still checked above;
         * CRC readback skipped (saves ~0.5min on 64MB). */
        prog_verify_skipped = 1;
        prog_state = PROG_PASS;
        prog_time_finish();
        log_simple("PASS: programmed (verify SKIPPED by CONFIG.INI)");
        log_total_time();
        msc_led_result(1);
        return;
    }
    if (prog_crc_invalid) {
        prog_fail("CRC cannot verify (CRC tree full)");
        return;
    }
    /* Merge CRC tree into one expected CRC. */
    {
        uint32_t i, nodes = 0;
        prog_crc_expected = 0;
        for (i = 0; i < PROG_CRC_NODES; i++) {
            if (!prog_crc_nodes[i].valid) continue;
            nodes++;
            if (nodes == 1) {
                prog_crc_expected = prog_crc_nodes[i].crc;
            }
        }
        if (nodes != 1) {
            /* merge sorted by start (insertion order may vary):
             * repeatedly combine adjacent pairs */
            int merged = 1;
            while (merged) {
                uint32_t a, b;
                merged = 0;
                for (a = 0; a < PROG_CRC_NODES && !merged; a++) {
                    if (!prog_crc_nodes[a].valid) continue;
                    for (b = 0; b < PROG_CRC_NODES; b++) {
                        if (b == a || !prog_crc_nodes[b].valid)
                            continue;
                        if (prog_crc_nodes[a].start +
                            prog_crc_nodes[a].len ==
                            prog_crc_nodes[b].start) {
                            prog_crc_nodes[a].crc =
                                crc32_combine_(
                                    prog_crc_nodes[a].crc,
                                    prog_crc_nodes[b].crc,
                                    prog_crc_nodes[b].len *
                                    SECTOR_SIZE);
                            prog_crc_nodes[a].len +=
                                prog_crc_nodes[b].len;
                            prog_crc_nodes[b].valid = 0;
                            merged = 1;
                            break;
                        }
                    }
                }
            }
            nodes = 0;
            for (i = 0; i < PROG_CRC_NODES; i++)
                if (prog_crc_nodes[i].valid) {
                    nodes++;
                    prog_crc_expected = prog_crc_nodes[i].crc;
                }
            if (nodes != 1) {
                prog_fail("CRC tree incomplete");
                return;
            }
        }
    }
    crc_len = expected * SECTOR_SIZE;
    if (crc_len > chip_capacity - prog_base)
        crc_len = chip_capacity - prog_base;
    if (prog_rewrite_count) {
        log_begin();
        log_str("rewritten sectors: ");
        log_u32(prog_rewrite_count);
        log_str(" (CRC adjusted to final data)");
        log_end();
        /* v3.12: un-normalize the delta accumulator to the
         * final CRC length (see prog_rewrite_delta_acc). */
        prog_crc_expected ^= crc_advance_pow(
            prog_rewrite_delta_acc, crc_len, 0);
    }
    /* v3.13: per-MB expected CRCs for verify localization,
     * plus a cross-check of the two independent accountings
     * (segment tree + rewrite delta vs per-MB folds). A
     * disagreement here is an accounting bug, not flash
     * corruption, and is logged as such. */
    {
        uint32_t mb, nmb = (crc_len + 0xFFFFFu) >> 20;
        uint32_t combined = 0;
        if (nmb > PROG_MB_COUNT) nmb = PROG_MB_COUNT;
        for (mb = 0; mb < nmb; mb++) {
            uint32_t mb_len = crc_len - (mb << 20);
            if (mb_len > 0x100000u) mb_len = 0x100000u;
            prog_mb_crc[mb] = crc_advance_pow(prog_mb_crc[mb],
                                              mb_len, 0);
            combined = crc32_combine_(combined, prog_mb_crc[mb],
                                      mb_len);
        }
        if (combined != prog_crc_expected) {
            log_begin();
            log_str("CRC accounting mismatch tree=");
            log_hex8((uint8_t)(prog_crc_expected >> 24));
            log_hex8((uint8_t)(prog_crc_expected >> 16));
            log_hex8((uint8_t)(prog_crc_expected >> 8));
            log_hex8((uint8_t)prog_crc_expected);
            log_str(" perMB=");
            log_hex8((uint8_t)(combined >> 24));
            log_hex8((uint8_t)(combined >> 16));
            log_hex8((uint8_t)(combined >> 8));
            log_hex8((uint8_t)combined);
            log_end();
        }
        if (prog_data_err_count || prog_unstable_read_count) {
            log_begin();
            log_str("data verify errors=");
            log_u32(prog_data_err_count);
            log_str(" unstable reads=");
            log_u32(prog_unstable_read_count);
            log_str(" (retried at dropped SPI speed)");
            log_end();
        }
    }
    /* v3.2: non-blocking verify. v2.3/v3.1 ran the whole
     * readback inside msc_finalize(), starving msc_poll() and
     * the main loop for minutes on a 64MB image: host MSC
     * commands went unanswered (bus reset / FAIL LED) and CDC
     * progress lines could be dropped while EP was busy, so
     * verify looked hung at 12/64MB with red blinking.
     * Now finalize only arms the state machine; msc_poll()
     * verifies 64KB per call between BOT steps, progress
     * every 1MB, red LED toggles per chunk as heartbeat. */
    verify_off = 0;
    verify_len = crc_len;
    verify_crc = 0;
    verify_mb_crc = 0;
    verify_bad_mb_count = 0;
    verify_first_bad_mb = -1;
    verify_next_log = 1024u * 1024u;
    prog_verify_start_ms = msc_now_ms();
    prog_verify_timed = 1;
    prog_state = PROG_VERIFYING;
    log_begin();
    log_str("verifying "); log_u32(prog_size);
    log_str(" bytes, CRC32 readback (non-blocking)...");
    log_end();
}
void msc_verify_step(void){
    uint32_t budget = 65536u;
    if (prog_state != PROG_VERIFYING) return;
    while (budget && verify_off < verify_len) {
        uint32_t n = verify_len - verify_off;
        if (n > PROG_BLOCK) n = PROG_BLOCK;   /* 4KB reads */
        if (!prog_flash_read(prog_base + verify_off, prog_rmw, n)) {
            prog_fail("verify read timeout");
            return;
        }
        verify_crc = crc32_update(verify_crc, prog_rmw, n);
        verify_mb_crc = crc32_update(verify_mb_crc, prog_rmw, n);
        verify_off += n;
        /* v3.13: per-MB compare at each MB boundary (4KB
         * chunks never straddle a 1MB boundary). */
        if ((verify_off & 0xFFFFFu) == 0 ||
            verify_off == verify_len) {
            uint32_t mb = (verify_off - 1u) >> 20;
            if (mb < PROG_MB_COUNT &&
                verify_mb_crc != prog_mb_crc[mb]) {
                if (verify_first_bad_mb < 0) {
                    verify_first_bad_mb = (int32_t)mb;
                    log_begin();
                    log_str("first bad MB=");
                    log_u32(mb);
                    log_str(" expected=");
                    log_hex8((uint8_t)(prog_mb_crc[mb] >> 24));
                    log_hex8((uint8_t)(prog_mb_crc[mb] >> 16));
                    log_hex8((uint8_t)(prog_mb_crc[mb] >> 8));
                    log_hex8((uint8_t)prog_mb_crc[mb]);
                    log_str(" readback=");
                    log_hex8((uint8_t)(verify_mb_crc >> 24));
                    log_hex8((uint8_t)(verify_mb_crc >> 16));
                    log_hex8((uint8_t)(verify_mb_crc >> 8));
                    log_hex8((uint8_t)verify_mb_crc);
                    log_end();
                }
                verify_bad_mb_count++;
            }
            verify_mb_crc = 0;
        }
        budget -= n < budget ? n : budget;
        if (verify_off >= verify_next_log &&
            verify_off < verify_len) {
            log_begin();
            log_str("verifying... ");
            log_u32(verify_off / (1024u * 1024u));
            log_str(" / ");
            log_u32(verify_len / (1024u * 1024u));
            log_str(" MB");
            log_end();
            verify_next_log += 1024u * 1024u;
        }
    }
    msc_led_toggle();               /* heartbeat per 64KB */
    if (verify_off < verify_len) return;
    prog_crc_readback = verify_crc;
    log_begin();
    log_str("CRC expected=");
    log_hex8((uint8_t)(prog_crc_expected >> 24));
    log_hex8((uint8_t)(prog_crc_expected >> 16));
    log_hex8((uint8_t)(prog_crc_expected >> 8));
    log_hex8((uint8_t)prog_crc_expected);
    log_str(" readback=");
    log_hex8((uint8_t)(verify_crc >> 24));
    log_hex8((uint8_t)(verify_crc >> 16));
    log_hex8((uint8_t)(verify_crc >> 8));
    log_hex8((uint8_t)verify_crc);
    log_end();
    if (verify_crc == prog_crc_expected) {
        prog_state = PROG_PASS;
        prog_time_finish();
        log_simple("PASS: programmed + CRC32 verify OK");
        log_total_time();
        msc_led_result(1);
    } else {
        if (verify_bad_mb_count) {
            log_begin();
            log_str("bad MBs=");
            log_u32(verify_bad_mb_count);
            log_str(" first=");
            log_u32((uint32_t)verify_first_bad_mb);
            log_str(" data verify errors=");
            log_u32(prog_data_err_count);
            log_str(" unstable reads=");
            log_u32(prog_unstable_read_count);
            log_end();
        }
        prog_fail("CRC32 mismatch");
    }
}


static void gen_sector(uint32_t lba, uint8_t *buf){
    uint32_t i;
    if (lba == 0) { memcpy(buf, boot_sector, SECTOR_SIZE); return; }
    if (lba < vol_root_start) {                 /* FAT1 / FAT2 */
        uint32_t off = ((lba - 1) % vol_fat_sectors) * SECTOR_SIZE;
        if (off + SECTOR_SIZE <= sizeof(fat_ram))
            memcpy(buf, fat_ram + off, SECTOR_SIZE);
        else
            memset(buf, 0, SECTOR_SIZE);
        return;
    }
    if (lba < vol_data_start) {                 /* root dir */
        memcpy(buf, root_ram + (lba - vol_root_start) * SECTOR_SIZE,
               SECTOR_SIZE);
        return;
    }
    /* data region */
    {
        uint32_t rel = lba - vol_data_start;
        uint32_t cluster = 2 + rel / vol_spc;
        uint32_t off_in_cluster = rel % vol_spc;
        if (cluster == STATUS_CLUSTER) {
            gen_status(buf, off_in_cluster);    /* always fresh */
            return;
        }
        if (cluster == cfg_cluster) {
            gen_config(buf, off_in_cluster);
            return;
        }
        for (i = 0; i < CACHE_SECTORS; i++) {
            if (sector_cache[i].lba == lba) {
                memcpy(buf, sector_cache[i].data, SECTOR_SIZE);
                return;
            }
        }
        if (cluster == README_CLUSTER) {
            /* readme_text is >512B: slice per sector
             * (v2.2 memcpy overflowed sector_buf). */
            uint32_t off = off_in_cluster * SECTOR_SIZE;
            uint32_t len = sizeof(readme_text) - 1;
            memset(buf, 0, SECTOR_SIZE);
            if (off < len) {
                if (len - off > SECTOR_SIZE) len = off + SECTOR_SIZE;
                memcpy(buf, readme_text + off, len - off);
            }
            return;
        }
        /* v2.3: serve file data from the SPI flash so host
         * read-modify-write of a partially filled cluster
         * merges with real data instead of zeros (zero
         * readback caused sector rewrites with zeroed data
         * during large copies). */
        if (last_name[0] && last_cluster >= 2 &&
            prog_state != PROG_IDLE) {
            int32_t idx = prog_cluster_index(cluster);
            if (idx >= 0) {
                uint32_t offset = ((uint32_t)idx * vol_spc +
                                   off_in_cluster) * SECTOR_SIZE;
                if (prog_base + offset < chip_capacity &&
                    prog_flash_read(prog_base + offset, buf,
                                    SECTOR_SIZE))
                    return;
            }
        }
        memset(buf, 0, SECTOR_SIZE);
    }
}

static void log_summary_if_changed(void){
    if (!last_name[0]) return;
    if (summary_size == last_size &&
        summary_counted == file_data_bytes) return;
    summary_size = last_size;
    summary_counted = file_data_bytes;
    log_begin();
    log_str("summary ");
    log_str(last_name);
    log_str(" size=");    log_u32(last_size);
    log_str(" counted="); log_u32(file_data_bytes);
    log_str(" (streaming)");
    log_end();
}

/* Scan a root-dir sector being written for FLASH.ROM/.BIN. */
static void parse_root_sector(const uint8_t *sec){
    uint32_t i;
    for (i = 0; i < SECTOR_SIZE / 32; i++) {
        const uint8_t *e = sec + i * 32;
        uint8_t attr = e[11];
        const char *disp = 0;
        uint32_t cluster, size;
        if (e[0] == 0x00 || e[0] == 0xE5) continue;
        if ((attr & 0x0Fu) == 0x0Fu) continue;  /* LFN */
        if (attr & 0x18u) continue;             /* label/dir */
        if (!memcmp(e, "CONFIG  INI", 11)) {
            uint32_t cc = get_le16(e + 26) |
                          ((uint32_t)get_le16(e + 20) << 16);
            if (cc >= 2) cfg_file_cluster = cc;
            continue;
        }
        if (!memcmp(e, "FLASH   ROM", 11)) disp = "FLASH.ROM";
        else if (!memcmp(e, "FLASH   BIN", 11)) disp = "FLASH.BIN";
        else continue;                          /* ignore others */
        cluster = get_le16(e + 26) |
                  ((uint32_t)get_le16(e + 20) << 16);
        size = get_le32(e + 28);
        if (!strcmp(last_name, disp) && last_cluster == cluster &&
            last_size == size)
            continue;                           /* no change */
        /* New copy: different name/cluster, or truncated
         * back to 0 after a finished file -> restart.
         * v2.1 exception: same name, still RECEIVING, start
         * cluster transitions 0 -> valid (host created the
         * entry with cluster=0 and only fills it in on
         * close). That is the same copy, not a new one:
         * resetting here would discard the window sectors
         * buffered while the cluster was unknown. */
        {
            int cluster_filled_in =
                !strcmp(last_name, disp) &&
                prog_state == PROG_RECEIVING &&
                last_cluster < 2 && cluster >= 2;
            int is_new = !cluster_filled_in &&
                (strcmp(last_name, disp) ||
                cluster != last_cluster ||
                (size == 0 && last_size > 0) ||
                prog_state == PROG_PASS || prog_state == PROG_FAIL ||
                prog_state == PROG_ERROR);
            if (is_new) {
                file_data_bytes = 0;
                summary_size = 0; summary_counted = 0;
            }
            strcpy(last_name, disp);
            last_cluster = cluster;
            last_size = size;
            prog_on_file(is_new, size);
        }
        log_begin();
        log_str("detected ");
        log_str(disp);
        log_str(" size=");          log_u32(size);
        log_str(" start_cluster="); log_u32(cluster);
        if (cluster >= 2) {
            log_str(" start_lba=");
            log_u32(cluster_first_lba(cluster));
        }
        log_str(" (streaming)");
        log_end();
    }
}

static void write_sector(uint32_t lba, const uint8_t *buf){
    uint32_t i;
    msc_led_toggle();
    if (lba == 0) { memcpy(boot_sector, buf, SECTOR_SIZE); return; }
    if (lba < vol_root_start) {
        uint32_t off = ((lba - 1) % vol_fat_sectors) * SECTOR_SIZE;
        if (off + SECTOR_SIZE <= sizeof(fat_ram))
            memcpy(fat_ram + off, buf, SECTOR_SIZE);
        prog_chain_cache_cluster = 0;
        prog_chain_cache_idx = -1;
        fat_version++;          /* chain may now be EOC */
        prog_flush_window(0);   /* chain may now be known */
        prog_check_complete();
        return;
    }
    if (lba < vol_data_start) {
        memcpy(root_ram + (lba - vol_root_start) * SECTOR_SIZE,
               buf, SECTOR_SIZE);
        parse_root_sector(buf);
        return;
    }
    /* data region: stream-program file sectors, cache rest */
    total_data_bytes += SECTOR_SIZE;
    {
        uint32_t rel = lba - vol_data_start;
        uint32_t cluster = 2 + rel / vol_spc;
        if (cluster == cfg_cluster ||
            cluster == cfg_file_cluster) {
            cfg_parse_sector(buf);   /* CONFIG.INI saved */
            return;
        }
    }
    if (prog_on_data_sector(lba, buf)) return;
    if (last_name[0] && last_cluster >= 2) {
        uint32_t first = cluster_first_lba(last_cluster);
        uint32_t span = last_size
            ? (last_size + SECTOR_SIZE - 1) / SECTOR_SIZE
            : 0xFFFFFFFFu;      /* size not final yet */
        if (lba >= first && lba - first < span)
            file_data_bytes += SECTOR_SIZE;
    }
    {
        uint32_t rel = lba - vol_data_start;
        uint32_t cluster = 2 + rel / vol_spc;
        if (cluster == STATUS_CLUSTER) return; /* regenerated */
    }
    for (i = 0; i < CACHE_SECTORS; i++)
        if (sector_cache[i].lba == lba) break;
    if (i == CACHE_SECTORS) {
        /* round-robin victim, skipping pinned subdir sectors */
        uint32_t tries;
        i = cache_victim;
        for (tries = 0; tries < CACHE_SECTORS &&
             sector_cache[i].pinned; tries++)
            i = (i + 1) % CACHE_SECTORS;
        cache_victim = (uint8_t)((i + 1) % CACHE_SECTORS);
    }
    sector_cache[i].lba = lba;
    /* Pin subdirectory sectors ("." / ".." entries) so hosts
     * can read back System Volume Information / .Trashes. */
    sector_cache[i].pinned =
        buf[0] == '.' && buf[1] == ' ' && buf[32] == '.' &&
        buf[33] == '.';
    memcpy(sector_cache[i].data, buf, SECTOR_SIZE);
}

/* ---- SCSI ---- */
static void set_sense(uint8_t key, uint8_t asc, uint8_t ascq){
    sense_key = key; sense_asc = asc; sense_ascq = ascq;
    csw_status = 1;
}

enum data_mode { DM_NONE, DM_IN_BUF, DM_IN_SECTORS,
                 DM_OUT_SECTORS, DM_OUT_DISCARD };
static enum data_mode dispatch(const uint8_t *cb){
    uint8_t op = cb[0];
    memset(resp_buf, 0, sizeof(resp_buf));
    switch (op) {
    case 0x00: /* TEST UNIT READY */
        if (ejected) set_sense(0x02, 0x3A, 0x00); /* not ready */
        return DM_NONE;
    case 0x03: { /* REQUEST SENSE */
        resp_buf[0] = 0x70;
        resp_buf[2] = sense_key;
        resp_buf[7] = 10;
        resp_buf[12] = sense_asc;
        resp_buf[13] = sense_ascq;
        sense_key = sense_asc = sense_ascq = 0;
        in_to_send = 18;
        return DM_IN_BUF;
    }
    case 0x12: { /* INQUIRY */
        if (cb[1] & 0x01) {             /* EVPD */
            if (cb[2] == 0x00) {
                resp_buf[3] = 2;
                resp_buf[4] = 0x00; resp_buf[5] = 0x80;
                in_to_send = 6;
            } else if (cb[2] == 0x80) {
                resp_buf[1] = 0x80; resp_buf[3] = 8;
                memcpy(resp_buf + 4, "CH32MSC1", 8);
                in_to_send = 12;
            } else {
                set_sense(0x05, 0x24, 0x00);
                return DM_NONE;
            }
            return DM_IN_BUF;
        }
        resp_buf[1] = 0x80;             /* removable */
        resp_buf[2] = 0x05;             /* SPC-3 */
        resp_buf[3] = 0x02;             /* response format */
        resp_buf[4] = 31;               /* additional length */
        memcpy(resp_buf + 8,  "CH32V307", 8);
        memcpy(resp_buf + 16, "SPI FLASH PROG  ", 16);
        memcpy(resp_buf + 32, "1.00", 4);
        in_to_send = 36;
        return DM_IN_BUF;
    }
    case 0x1A: { /* MODE SENSE(6) */
        uint8_t page = cb[2] & 0x3Fu;
        uint32_t n = 4;
        if (!(cb[1] & 0x08)) {          /* block descriptor */
            put_be32(resp_buf + 4, vol_sectors - 1);
            resp_buf[4] = 0;            /* density */
            resp_buf[10] = (uint8_t)(SECTOR_SIZE >> 8); /* blk len BE24 */
            resp_buf[11] = (uint8_t)SECTOR_SIZE;
            n = 12;
        }
        if (page == 0x08 || page == 0x3F) { /* caching page */
            resp_buf[n] = 0x08; resp_buf[n + 1] = 0x0A;
            n += 12;
        } else if (page != 0x00) {
            set_sense(0x05, 0x24, 0x00);
            return DM_NONE;
        }
        resp_buf[0] = (uint8_t)(n - 1);
        resp_buf[3] = (uint8_t)(n - 4 > 8 ? 8 : (n == 12 ? 8 : 0));
        if (cb[1] & 0x08) resp_buf[3] = 0;
        in_to_send = n;
        return DM_IN_BUF;
    }
    case 0x5A: { /* MODE SENSE(10) */
        uint8_t page = cb[2] & 0x3Fu;
        uint32_t n = 8;
        if (!(cb[1] & 0x08)) {
            put_be32(resp_buf + 8, vol_sectors);
            resp_buf[14] = (uint8_t)(SECTOR_SIZE >> 8); /* blk len BE24 */
            resp_buf[15] = (uint8_t)SECTOR_SIZE;
            n = 16;
            put_be16(resp_buf + 6, 8);
        }
        if (page == 0x08 || page == 0x3F) {
            resp_buf[n] = 0x08; resp_buf[n + 1] = 0x0A;
            n += 12;
        } else if (page != 0x00) {
            set_sense(0x05, 0x24, 0x00);
            return DM_NONE;
        }
        put_be16(resp_buf, (uint16_t)(n - 2));
        in_to_send = n;
        return DM_IN_BUF;
    }
    case 0x1B: { /* START STOP UNIT */
        int start = cb[4] & 0x01, loej = cb[4] & 0x02;
        if (loej && !start) {
            if (!ejected) {
                log_summary_if_changed();
                if (prog_state == PROG_RECEIVING ||
                    prog_state == PROG_ERROR)
                    msc_finalize();
                ejected = 1;
                log_simple("ejected (START STOP) - replug to remount");
            }
        } else if (start) {
            if (ejected) log_simple("loaded (START STOP)");
            ejected = 0;
        }
        return DM_NONE;
    }
    case 0x1E: /* PREVENT/ALLOW MEDIUM REMOVAL */
        prevent_removal = cb[4] & 0x01;
        return DM_NONE;
    case 0x1D: /* SEND DIAGNOSTIC */
        return DM_NONE;
    case 0x23: /* READ FORMAT CAPACITIES */
        resp_buf[3] = 8;
        put_be32(resp_buf + 4, vol_sectors);
        resp_buf[8] = 0x02;             /* formatted media */
        resp_buf[10] = (uint8_t)(SECTOR_SIZE >> 8);
        resp_buf[11] = (uint8_t)SECTOR_SIZE;
        in_to_send = 12;
        return DM_IN_BUF;
    case 0x25: /* READ CAPACITY(10) */
        put_be32(resp_buf, vol_sectors - 1);
        put_be32(resp_buf + 4, SECTOR_SIZE);
        in_to_send = 8;
        return DM_IN_BUF;
    case 0x9E: /* READ CAPACITY(16) via SERVICE ACTION IN */
        if ((cb[1] & 0x1Fu) != 0x10) {
            set_sense(0x05, 0x20, 0x00);
            return DM_NONE;
        }
        put_be32(resp_buf + 4, vol_sectors - 1); /* low 32 of 64 */
        put_be32(resp_buf + 8, SECTOR_SIZE);
        in_to_send = 32;
        return DM_IN_BUF;
    case 0x28: case 0x2A: case 0x2F: { /* READ/WRITE/VERIFY(10) */
        uint32_t lba = get_be32(cb + 2);
        uint32_t count = get_be16(cb + 7);
        if (op == 0x2F && !(cb[1] & 0x02))
            return DM_NONE;             /* verify, no data */
        if (ejected) {
            set_sense(0x02, 0x3A, 0x00);
            return op == 0x28 ? DM_NONE : DM_OUT_DISCARD;
        }
        if (count && (lba >= vol_sectors ||
                      count > vol_sectors - lba)) {
            set_sense(0x05, 0x21, 0x00); /* LBA out of range */
            return op == 0x28 ? DM_NONE : DM_OUT_DISCARD;
        }
        cur_lba = lba; sectors_left = count;
        return op == 0x28 ? DM_IN_SECTORS
               : op == 0x2A ? DM_OUT_SECTORS : DM_OUT_DISCARD;
    }
    case 0x08: case 0x0A: { /* READ(6)/WRITE(6) */
        uint32_t lba = ((uint32_t)(cb[1] & 0x1Fu) << 16) |
                       ((uint32_t)cb[2] << 8) | cb[3];
        uint32_t count = cb[4] ? cb[4] : 256;
        if (ejected || lba >= vol_sectors ||
            count > vol_sectors - lba) {
            if (ejected) set_sense(0x02, 0x3A, 0x00);
            else set_sense(0x05, 0x21, 0x00);
            return op == 0x08 ? DM_NONE : DM_OUT_DISCARD;
        }
        cur_lba = lba; sectors_left = count;
        return op == 0x08 ? DM_IN_SECTORS : DM_OUT_SECTORS;
    }
    case 0x35: /* SYNCHRONIZE CACHE(10) */
        log_summary_if_changed();
        return DM_NONE;
    case 0x15: case 0x55: /* MODE SELECT(6)/(10): accept, discard */
    case 0x42:            /* UNMAP: dry-run, discard list */
    case 0x41:            /* WRITE SAME(10): discard block */
        return DM_OUT_DISCARD;
    default:
        set_sense(0x05, 0x20, 0x00);    /* invalid opcode */
        return DM_NONE;
    }
}

/* ---- BOT plumbing ---- */
static void start_csw(void){
    put_le32(csw_buf, 0x53425355u);     /* "USBS" */
    put_le32(csw_buf + 4, cbw_tag);
    put_le32(csw_buf + 8, cbw_len - xfer_done); /* residue */
    csw_buf[12] = csw_status;
    csw_sent = 0;
    in_flight = 0;
    state = BOT_CSW;
}

static void handle_cbw(void){
    uint8_t cb[16];
    enum data_mode mode;
    msc_led_toggle();
    cbw_tag = get_le32(msc_out_buf + 4);
    cbw_len = get_le32(msc_out_buf + 8);
    cbw_dir_in = (msc_out_buf[12] & 0x80u) != 0;
    memcpy(cb, msc_out_buf + 15, 16);
    csw_status = 0;
    xfer_done = 0;
    in_to_send = 0;
    {
        uint8_t epoch = bot_epoch;
        mode = dispatch(cb);   /* eject finalize can program */
        if (epoch != bot_epoch) return; /* reset: ISR set IDLE */
    }

    if (cbw_len == 0) {
        if (mode != DM_NONE && csw_status == 0)
            set_sense(0x05, 0x24, 0x00);
        start_csw();
        return;
    }
    if (cbw_dir_in) {
        if (mode == DM_IN_BUF) {
            in_src = SRC_BUF;
        } else if (mode == DM_IN_SECTORS) {
            in_src = SRC_SECTORS;
            in_to_send = sectors_left * SECTOR_SIZE;
            sector_off = SECTOR_SIZE;   /* force generation */
        } else {
            in_src = SRC_BUF;           /* short/no data + CSW */
            in_to_send = 0;
            if (csw_status == 0) set_sense(0x05, 0x24, 0x00);
        }
        if (in_to_send > cbw_len) in_to_send = cbw_len;
        in_sent = 0;
        zlp_sent = 0;
        zlp_needed = in_to_send < cbw_len &&
                     (in_to_send % MSC_PKT_SIZE) == 0;
        in_flight = 0;
        state = BOT_DATA_IN;
            /* OUT stays NAKed until CSW completes */
    } else {
        out_discard = mode != DM_OUT_SECTORS;
        if (mode == DM_IN_BUF || mode == DM_IN_SECTORS) {
            if (csw_status == 0) set_sense(0x05, 0x24, 0x00);
            out_discard = 1;
        }
        out_remaining = cbw_len;
        sector_off = 0;
        state = BOT_DATA_OUT;
            ep_out_release();                  /* take WRITE data */
    }
}

static const char *bot_state_name(void){
    return state == BOT_IDLE ? "IDLE" :
           state == BOT_DATA_IN ? "DATA_IN" :
           state == BOT_DATA_OUT ? "DATA_OUT" :
           state == BOT_CSW ? "CSW" : "WAIT_RESET";
}
static void bot_abort(const char *why){
    log_simple(why);
    /* v3.9: a BOT timeout mid-WRITE means the host stopped
     * sending; fail the run explicitly instead of leaving
     * it RECEIVING forever with identical 'm' output. */
    if (state == BOT_DATA_OUT && prog_state == PROG_RECEIVING)
        prog_set_error("BOT timeout mid-write (host stopped)");
    state = BOT_IDLE;
    msc_out_ready = 0;
#ifdef MSC_TRANSPORT_HS
    usbhs_out_flush(); /* stale data pkts are not a CBW */
#endif
    in_flight = 0;
    ep_in_nak();
    ep_out_release();
}

/* One BOT step. Returns 1 on progress, 0 when waiting for the
 * host (IN completion / OUT packet). */
static int bot_step(void){
    uint8_t epoch = bot_epoch;
    if (bot_reset_log_pending) {
        bot_reset_log_pending = 0;
        log_simple("BOT reset (class request)");
    }
    if (!tp_configured()) {
        if (state != BOT_IDLE && state != BOT_WAIT_RESET) {
            state = BOT_IDLE;
            msc_out_ready = 0;
            in_flight = 0;
        }
        return 0;
    }
    switch (state) {
    case BOT_IDLE:
        tp_out_pump();                  /* ring -> staging */
        if (!msc_out_ready) return 0;
        if (msc_out_len != 31 ||
            get_le32(msc_out_buf) != 0x43425355u || /* "USBC" */
            (msc_out_buf[13] & 0x0Fu) != 0 ||       /* LUN 0 */
            msc_out_buf[14] == 0 || msc_out_buf[14] > 16) {
            msc_out_ready = 0;
            clear_halt_seen = 0;
            ep_out_stall();
            ep_in_stall();
            state = BOT_WAIT_RESET;
            log_simple("invalid CBW, stalled (awaiting reset)");
            return 1;
        }
        if (epoch != bot_epoch) return 1; /* reset after pump */
        msc_out_ready = 0;              /* OUT stays NAKed */
        handle_cbw();
        return 1;
    case BOT_DATA_IN:
        if (in_flight) {
            if (tp_in_busy()) return 0;
            in_flight = 0;
        }
        if (in_sent < in_to_send) {
            uint32_t chunk = in_to_send - in_sent;
            const uint8_t *src;
            if (chunk > MSC_PKT_SIZE) chunk = MSC_PKT_SIZE;
            if (in_src == SRC_BUF) {
                src = resp_buf + in_sent;
            } else {
                if (sector_off >= SECTOR_SIZE) {
                    gen_sector(cur_lba, sector_buf);
                    msc_led_toggle();
                    cur_lba++;
                    if (sectors_left) sectors_left--;
                    sector_off = 0;
                }
                if (chunk > SECTOR_SIZE - sector_off)
                    chunk = SECTOR_SIZE - sector_off;
                src = sector_buf + sector_off;
            }
            if (epoch != bot_epoch) return 1; /* reset in gen */
            if (tp_send(src, (uint16_t)chunk)) {
                in_flight = 1;
                in_sent += chunk;
                xfer_done += chunk;
                if (in_src == SRC_SECTORS) sector_off += chunk;
                return 1;
            }
            return 0;
        }
        if (zlp_needed && !zlp_sent) {
            if (epoch != bot_epoch) return 1;
            if (tp_send(resp_buf, 0)) {
                zlp_sent = 1;
                in_flight = 1;
                return 1;
            }
            return 0;
        }
        start_csw();
        return 1;
    case BOT_DATA_OUT: {
        uint32_t n, take;
        tp_out_pump();                  /* ring -> staging */
        if (epoch != bot_epoch) return 1; /* staged pkt is the
                                           * post-reset CBW;
                                           * leave it for IDLE */
        if (!msc_out_ready) return 0;
        n = msc_out_len;
        take = n > out_remaining ? out_remaining : n;
        xfer_done += take;
        out_remaining -= take;
        if (!out_discard) {
            uint32_t off = 0;
            while (off < take) {
                uint32_t part = SECTOR_SIZE - sector_off;
                if (part > take - off) part = take - off;
                memcpy(sector_buf + sector_off,
                       msc_out_buf + off, part);
                sector_off += part;
                off += part;
                if (sector_off == SECTOR_SIZE) {
                    if (sectors_left) {
                        write_sector(cur_lba, sector_buf);
                        cur_lba++;
                        sectors_left--;
                    }
                    sector_off = 0;
                }
            }
        }
        msc_out_ready = 0;
        if (epoch != bot_epoch) return 1; /* reset during
                                           * erase/program: no
                                           * stale CSW */
        if (out_remaining == 0) {
            if (!out_discard && sectors_left && csw_status == 0)
                set_sense(0x05, 0x24, 0x00); /* short WRITE */
            start_csw();                /* OUT stays NAKed */
        } else {
            ep_out_release();
        }
        return 1;
    }
    case BOT_CSW:
        if (in_flight) {
            if (tp_in_busy()) return 0;
            in_flight = 0;
            state = BOT_IDLE;
            ep_out_release();              /* ready for next CBW */
            return 1;
        }
        if (epoch != bot_epoch) return 1;
        if (!csw_sent && tp_send(csw_buf, 13)) {
            csw_sent = 1;
            in_flight = 1;
            return 1;
        }
        return 0;
    case BOT_WAIT_RESET:
        return 0;                       /* reset/clear-halt frees */
    }
    return 0;
}

/* Service the BOT machine in bursts from the main loop: the
 * main loop ticks ~1ms, which would otherwise cap MSC at one
 * 64B packet per ms (64KB/s). Burst up to 4096 progress steps
 * (~256KB) per call, yield after 5ms without progress so CDC
 * stays responsive, abort a transfer stalled >10s. */
static uint32_t no_progress_us;
/* v3.16: record a data-error speed drop as a persistent
 * cap for subsequent runs/boots. Persist is deferred to
 * msc_poll idle: cfg_persist erases an MCU flash page with
 * interrupts off, which must not stall a BOT transfer. */
void msc_learn_speed_cap(uint8_t cap_mhz){
    if (!cap_mhz) return;
    if (cfg.learned_cap && cfg.learned_cap <= cap_mhz) return;
    cfg.learned_cap = cap_mhz;
    cfg_learn_pending = 1;
    log_begin();
    log_str("learned SPI speed cap ");
    log_u32(cap_mhz);
    log_str("MHz from data verify error; applies to "
            "subsequent runs (set spi_speed or C to clear)");
    log_end();
}
void msc_poll(void){
    int steps;
    msc_verify_step();
    if (cfg_learn_pending && prog_state != PROG_RECEIVING &&
        prog_state != PROG_VERIFYING) {
        cfg_learn_pending = 0;
        {
            int rc = cfg_persist(&cfg);
            if (rc != 1) {
                log_begin();
                log_str("config: learned cap persist FAILED rc=");
                log_u32((uint32_t)-rc);
                log_str(" (1=unlock 2=erase-tmo 3=erase-wrprot "
                        "4=prog-tmo 5=prog-wrprot 6=readback), "
                        "applies until replug");
                log_end();
            } else {
                log_simple("config: learned speed cap persisted");
            }
        }
    }
    /* v3.9 progress watchdog: RECEIVING but no sector
     * programmed for >10s -> log where things are stuck
     * (host/BOT/ring) once per 10s. v3.12: silent once
     * complete -- waiting for eject is not a stall. */
    if (prog_state == PROG_RECEIVING && !prog_complete_valid) {
        uint32_t now = msc_now_ms();
        if (now - prog_last_sector_ms >= 10000u &&
            now - prog_watchdog_log_ms >= 10000u) {
            prog_watchdog_log_ms = now;
            log_begin();
            log_str("watchdog: no sector for ");
            log_u32((now - prog_last_sector_ms) / 1000u);
            log_str("s received=");
            log_u32(prog_received_sectors);
            if (prog_size) {
                log_str("/");
                log_u32((prog_size + SECTOR_SIZE - 1) /
                        SECTOR_SIZE);
            }
            log_str(" BOT="); log_str(bot_state_name());
            log_str(" out_rem="); log_u32(out_remaining);
#ifdef MSC_TRANSPORT_HS
            log_str(" ring="); log_u32(usbhs_out_ring_count());
            log_str("/16 ep1="); log_u32(usbhs_ep1_state());
#endif
            log_end();
        }
    }
    for (steps = 0; steps < 4096; steps++) {
        if (bot_step()) {
            no_progress_us = 0;
            if (state == BOT_IDLE && !msc_out_ready) return;
            continue;
        }
        if (state == BOT_IDLE || state == BOT_WAIT_RESET ||
            !tp_configured())
            return;
        Delay_Us(50);
        no_progress_us += 50;
        if (no_progress_us >= 10000000u) {
            no_progress_us = 0;
            bot_abort("BOT transfer timeout, reset");
            return;
        }
        if (no_progress_us >= 5000u) return; /* yield to CDC */
    }
}

void msc_on_bus_reset(void){
    bot_epoch++;
    if (prog_state == PROG_RECEIVING) {
        prog_state = PROG_FAIL;
        prog_error_msg = "incomplete: unplugged/reset mid-copy";
        prog_time_finish();
        msc_led_result(0);
    }
    /* PROG_VERIFYING survives bus reset: programming already
     * completed, verify keeps running from msc_poll(). */
    state = BOT_IDLE;
    msc_out_ready = 0;
    in_flight = 0;
    ejected = 0;                        /* replug remounts */
    sense_key = sense_asc = sense_ascq = 0;
}

void msc_bot_reset(void){
    bot_epoch++;
    state = BOT_IDLE;
    msc_out_ready = 0;
    in_flight = 0;
    ep_in_nak();
    ep_out_release();
    bot_reset_log_pending = 1; /* log from msc_poll, not ISR */
}

void msc_on_clear_halt(uint8_t ep_addr){
    if (ep_addr == MSC_EP_OUT) clear_halt_seen |= 1;
    if (ep_addr == (MSC_EP_IN | 0x80u)) clear_halt_seen |= 2;
    if (state == BOT_WAIT_RESET && clear_halt_seen == 3) {
        state = BOT_IDLE;
        ep_out_release();
        ep_in_nak();
    }
}

void msc_print_status(void){
    log_begin();
    log_str("chip ");
    log_u32(chip_capacity >> 20);
    log_str("MB vol ");
    log_u32(vol_capacity >> 20);
    log_str("MB sectors=");  log_u32(vol_sectors);
    log_str(" spc=");        log_u32(vol_spc);
    log_str(" fat_sec=");    log_u32(vol_fat_sectors);
    log_str(" data_lba=");   log_u32(vol_data_start);
    log_str(" clusters=");   log_u32(vol_clusters);
    log_end();
    log_begin();
    log_str("JEDEC ");
    log_hex8(jedec_id[0]); log_str(" ");
    log_hex8(jedec_id[1]); log_str(" ");
    log_hex8(jedec_id[2]);
    log_str(ejected ? " EJECTED" : " READY");
    if (prevent_removal) log_str(" prevent-removal");
    if (capacity_fallback) log_str(" (capacity fallback)");
    if (volume_mismatch)
        log_str(" (volume sized at boot; replug to resize)");
    log_end();
    if (last_name[0]) {
        log_begin();
        log_str("last ");
        log_str(last_name);
        log_str(" size=");    log_u32(last_size);
        log_str(" cluster="); log_u32(last_cluster);
        log_str(" counted="); log_u32(file_data_bytes);
        log_end();
    } else {
        log_simple("no Flash.rom/Flash.bin detected yet");
    }
    log_begin();
    log_str("prog ");
    log_str(prog_state == PROG_IDLE ? "IDLE" :
            prog_state == PROG_RECEIVING ? "RECEIVING" :
            prog_state == PROG_PASS ? "PASS" :
            prog_state == PROG_FAIL ? "FAIL" :
            prog_state == PROG_VERIFYING ? "VERIFYING" : "ERROR");
    log_str(" size=");     log_u32(prog_size);
    log_str(" received_sectors="); log_u32(prog_received_sectors);
    log_str(" rewrites="); log_u32(prog_rewrite_count);
    log_str(" data_err="); log_u32(prog_data_err_count);
    log_str(" unstable_rd="); log_u32(prog_unstable_read_count);
    if (prog_error_msg) { log_str(" err="); log_str(prog_error_msg); }
    log_end();
    log_total_time();               /* v3.8 last run time */
    log_begin();
    log_str("BOT "); log_str(bot_state_name());
    log_str(" out_rem="); log_u32(out_remaining);
    log_str(" sectors_left="); log_u32(sectors_left);
    if (prog_state == PROG_RECEIVING) {
        log_str(" last_sector_age_s=");
        log_u32((msc_now_ms() - prog_last_sector_ms) / 1000u);
    }
    log_end();
    msc_config_print();
#ifdef MSC_TRANSPORT_HS
    log_begin();
    log_str("ep1 ring ");
    log_u32(usbhs_out_ring_count());
    log_str("/16 peak=");
    log_u32(usbhs_out_ring_peak);
    log_str("/16 pkts (8KB, ring overlap)");
    log_end();
#endif
}
