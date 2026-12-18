/* Host-side BOT simulation for src/msc.c (no hardware).
 * Build: cc -DMSC_HOST_TEST host_test.c ../src/msc.c -o /tmp/msc_test
 * Drives CBW/WRITE packets through msc_out_buf, captures EP5 IN
 * chunks via a USBFS_Endp_DataUp stub, checks CSW + FAT content. */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include "../src/msc.h"
#include "../src/out_ring.h" /* v3.5 burst sim */

volatile uint8_t USBFS_DevConfig = 1;
volatile uint8_t USBFS_Endp_Busy[8];
static uint8_t in_capture[65536];
static uint32_t in_len;
static int failures;
#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("FAIL: %s (line %d)\n", msg, __LINE__); \
                   failures++; } \
    else printf("ok: %s\n", msg); } while (0)

uint8_t USBFS_Endp_DataUp(uint8_t endp, uint8_t *pbuf,
                          uint16_t len, uint8_t mod){
    (void)mod;
    if (USBFS_Endp_Busy[endp]) return 1;
    memcpy(in_capture + in_len, pbuf, len);
    in_len += len;
    USBFS_Endp_Busy[endp] = 1; /* ISR clears on next poll tick */
    return 0;
}
static char log_capture[65536];
static uint32_t log_len;
void msc_cdc_log(const char *s){
    printf("LOG %s", s);
    uint32_t n = strlen(s);
    if (log_len + n < sizeof(log_capture)) {
        memcpy(log_capture + log_len, s, n);
        log_len += n; log_capture[log_len] = 0;
    }
}
/* Simulated SPI flash: 64MB, erase=FF, program=AND */
static uint8_t *sim_flash;
static int led_result_seen = -1;
void msc_led_result(int pass){ led_result_seen = pass; }
static int prepare_calls;
/* v3.8 fake clock for total-time checks */
static uint32_t fake_ms, verify_advance_ms;
static int prepare_fail; /* v3.9: simulate ID FF refusal */
int prog_flash_prepare(void){
    prepare_calls++;
    return !prepare_fail;
}
static int recover_calls, recover_fail;
static int speed_drop_calls;
int prog_flash_speed_drop(void){ speed_drop_calls++; return 1; }
int prog_flash_recover(void){
    recover_calls++;
    return !recover_fail;
}
static int arm_bot_reset_in_erase; /* v3.6 regression hook */
static int erase_fail_left; /* v3.10 injection: erase cmd lost, no erase */
int prog_flash_erase4k(uint32_t addr){
    if (erase_fail_left > 0) { erase_fail_left--; return 0; }
    memset(sim_flash + addr, 0xFF, 4096);
    if (arm_bot_reset_in_erase) {
        arm_bot_reset_in_erase = 0;
        msc_bot_reset(); /* ISR lands mid-erase */
    }
    return 1;
}
static int erase64_calls;
int prog_flash_erase64k(uint32_t addr){
    if (erase_fail_left > 0) { erase_fail_left--; return 0; }
    erase64_calls++;
    memset(sim_flash + (addr & ~0xFFFFu), 0xFF, 65536);
    return 1;
}
static int program_fail_left; /* v3.9 timeout injection:
                               * partial program then fail */
int prog_flash_program(uint32_t addr, const uint8_t *buf, uint32_t len){
    uint32_t i;
    if (program_fail_left > 0) {
        program_fail_left--;
        for (i = 0; i < len / 2; i++)
            sim_flash[addr + i] &= buf[i]; /* half-programmed */
        return 0;
    }
    for (i = 0; i < len; i++) sim_flash[addr + i] &= buf[i];
    return 1;
}
static int read_glitch_left; /* v3.17: corrupt N readbacks */
static uint32_t read_glitch_addr;
int prog_flash_read(uint32_t addr, uint8_t *buf, uint32_t len){
    if (verify_advance_ms) { fake_ms += verify_advance_ms;
                             verify_advance_ms = 0; }
    memcpy(buf, sim_flash + addr, len);
    if (read_glitch_left > 0 && addr == read_glitch_addr &&
        len == 512) {
        read_glitch_left--;
        buf[0] ^= 0xFF;   /* read glitch, flash data correct */
    }
    return 1;
}
void msc_led_toggle(void){}
/* v3.7 config stubs: record persist/apply calls */
static struct msc_config persisted_cfg;
static int persist_calls, apply_calls;
static uint8_t last_apply_cap;
static int persist_rc = 1; /* v3.17: negative = reason code */
int cfg_persist(const struct msc_config *cfg){
    persisted_cfg = *cfg; persist_calls++; return persist_rc;
}
void cfg_apply_spi_speed(uint8_t cap){
    apply_calls++; last_apply_cap = cap;
}
static int drive_calls; static uint8_t last_drive_low;
void cfg_apply_drive(uint8_t drive_low){
    drive_calls++; last_drive_low = drive_low;
}

void Delay_Us(uint32_t n){ (void)n; }
uint32_t msc_now_ms(void){ return fake_ms; }
void prog_crc_insert(uint32_t start_sec, uint32_t crc);
void msc_test_crc_reset(void);
int msc_test_crc_invalid(void);
unsigned msc_test_crc_count(void);
int msc_test_crc_only(uint32_t *start, uint32_t *len, uint32_t *crc);

/* Poll until state settles: simulate EP5 IN completion each tick. */
static void pump(int ticks){
    int i;
    for (i = 0; i < ticks; i++) {
        USBFS_Endp_Busy[MSC_EP_IN] = 0;
        msc_poll();
    }
}
static uint32_t tag_ctr = 0x1000;
static void send_cbw(const uint8_t *cb, uint8_t cb_len,
                     uint32_t xfer_len, int dir_in){
    memset(msc_out_buf, 0, 64);
    memcpy(msc_out_buf, "USBC", 4);
    memcpy(msc_out_buf + 4, &tag_ctr, 4);
    memcpy(msc_out_buf + 8, &xfer_len, 4);
    msc_out_buf[12] = dir_in ? 0x80 : 0x00;
    msc_out_buf[14] = cb_len;
    memcpy(msc_out_buf + 15, cb, cb_len);
    in_len = 0;
    msc_out_len = 31;
    msc_out_ready = 1;
    pump(4);
}
/* After data phase, last 13 captured bytes must be a good CSW. */
static int check_csw(uint32_t want_residue, const char *what){
    uint8_t *csw;
    pump(8);
    if (in_len < 13) { printf("FAIL: %s no CSW\n", what); failures++; return 0; }
    csw = in_capture + in_len - 13;
    if (memcmp(csw, "USBS", 4) || csw[12] != 0) {
        printf("FAIL: %s CSW sig/status=%d\n", what, csw[12]);
        failures++; return 0;
    }
    uint32_t residue; memcpy(&residue, csw + 8, 4);
    if (residue != want_residue) {
        printf("FAIL: %s residue=%u want %u\n", what, residue, want_residue);
        failures++; return 0;
    }
    printf("ok: %s CSW pass residue=%u\n", what, residue);
    return 1;
}
static void scsi_read10(uint32_t lba, uint16_t count, uint8_t *out){
    uint8_t cb[10] = {0x28,0,0,0,0,0,0,0,0,0};
    cb[2]=lba>>24; cb[3]=lba>>16; cb[4]=lba>>8; cb[5]=lba;
    cb[7]=count>>8; cb[8]=count;
    send_cbw(cb, 10, (uint32_t)count * 512, 1);
    pump(count * 16 + 16);
    memcpy(out, in_capture, (uint32_t)count * 512);
    check_csw(0, "READ(10)");
}
static void scsi_write10(uint32_t lba, uint16_t count, const uint8_t *data){
    uint8_t cb[10] = {0x2A,0,0,0,0,0,0,0,0,0};
    uint32_t total = (uint32_t)count * 512, off;
    cb[2]=lba>>24; cb[3]=lba>>16; cb[4]=lba>>8; cb[5]=lba;
    cb[7]=count>>8; cb[8]=count;
    send_cbw(cb, 10, total, 0);
    for (off = 0; off < total; off += 64) {
        memcpy(msc_out_buf, data + off, 64);
        msc_out_len = 64;
        msc_out_ready = 1;
        pump(2);
    }
    check_csw(0, "WRITE(10)");
}
static uint16_t le16(const uint8_t *p){ return p[0] | (p[1] << 8); }
static uint32_t le32(const uint8_t *p){
    return p[0] | (p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}

int main(void){
    uint8_t jedec[3] = {0xC2, 0x20, 0x1A};
    static uint8_t sec[8192];
    uint8_t cb[16];
    sim_flash = malloc(64u * 1024 * 1024);
    memset(sim_flash, 0xFF, 64u * 1024 * 1024);
    msc_init(64u * 1024 * 1024, jedec, 0);

    /* INQUIRY */
    memset(cb, 0, sizeof cb); cb[0] = 0x12; cb[4] = 36;
    send_cbw(cb, 6, 36, 1); pump(8);
    CHECK(in_len == 36 + 13 && in_capture[1] == 0x80 &&
          !memcmp(in_capture + 8, "CH32V307", 8), "INQUIRY");
    check_csw(0, "INQUIRY");

    /* TEST UNIT READY + READ CAPACITY */
    memset(cb, 0, sizeof cb); cb[0] = 0x00;
    send_cbw(cb, 6, 0, 0); check_csw(0, "TEST UNIT READY");
    memset(cb, 0, sizeof cb); cb[0] = 0x25;
    send_cbw(cb, 10, 8, 1); pump(8);
    uint32_t last_lba = ((uint32_t)in_capture[0]<<24)|(in_capture[1]<<16)|
                        (in_capture[2]<<8)|in_capture[3];
    CHECK(last_lba == 139263,
          "READ CAPACITY last LBA 139263 (64MB chip + 4MB margin)");
    check_csw(0, "READ CAPACITY");

    /* Boot sector BPB */
    scsi_read10(0, 1, sec);
    CHECK(sec[510]==0x55 && sec[511]==0xAA, "BPB 55AA");
    CHECK(le16(sec+11)==512 && sec[13]==16 && sec[16]==2,
          "BPB 512B/sec spc=16 nfats=2");
    uint32_t fat_sec = le16(sec+22), root_start = 1 + 2*fat_sec;
    uint32_t data_start = root_start + 8;
    CHECK(le32(sec+32)==139264, "BPB total sectors 139264 (68MB vol)");
    CHECK(!memcmp(sec+54,"FAT16   ",8), "BPB FAT16 type");
    printf("info: fat_sec=%u root_lba=%u data_lba=%u\n",
           fat_sec, root_start, data_start);

    /* Root dir: label, README, STATUS */
    scsi_read10(root_start, 1, sec);
    CHECK(!memcmp(sec, "FLASH PROG ", 11) && sec[11]==0x08, "vol label");
    CHECK(!memcmp(sec+32, "README  TXT", 11), "README.TXT entry");
    CHECK(!memcmp(sec+64, "STATUS  TXT", 11) && le32(sec+64+28)==1024,
          "STATUS.TXT entry size 1024");

    /* STATUS content (cluster 3) */
    scsi_read10(data_start + 16, 1, sec);
    CHECK(strstr((char*)sec, "C2 20 1A") && strstr((char*)sec, "64 MB"),
          "STATUS.TXT JEDEC+capacity");

    /* Simulate host copying Flash.rom: root entry cluster 4
     * size 0, data write, then size update to 3000. */
    scsi_read10(root_start, 1, sec);
    uint8_t *e = sec + 96;
    memset(e, 0, 32); memcpy(e, "FLASH   ROM", 11);
    e[11] = 0x20; e[26] = 4; /* cluster 4, size 0 */
    scsi_write10(root_start, 1, sec);
    static uint8_t filedata[4096];
    memset(filedata, 0xA5, sizeof filedata);
    fake_ms += 351000u; /* v3.12: 5m51s of programming */
    scsi_write10(data_start + 2*16, 6, filedata); /* cluster4, 6 sec */
    e[28] = 3000 & 0xFF; e[29] = 3000 >> 8;
    scsi_write10(root_start, 1, sec);
    /* real host close also terminates the FAT chain (EOC);
     * audit fix requires it before declaring complete */
    scsi_read10(1, 1, sec);
    sec[4*2] = 0xFF; sec[4*2+1] = 0xFF;
    scsi_write10(1, 1, sec);
    scsi_read10(root_start, 1, sec);

    /* STATUS now shows detected file + counted bytes */
    scsi_read10(data_start + 16, 1, sec);
    CHECK(strstr((char*)sec, "FLASH.ROM") &&
          strstr((char*)sec, "size=3000"),
          "STATUS.TXT last detected file");

    /* v2: eject finalizes + CRC verifies the 3000B file.
     * v3.8/v3.12: 5m51s programming (above), then 10min
     * idle waiting for eject (must NOT count), 32s verify. */
    fake_ms += 600000u; verify_advance_ms = 32000u;
    log_len = 0; log_capture[0] = 0;
    memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
    send_cbw(cb, 6, 0, 0); check_csw(0, "eject finalize 3000B");
    CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
          "3000B streaming PASS on eject");
    CHECK(led_result_seen == 1, "LED result PASS");
    CHECK(strstr(log_capture,
          "total time: 6m 23s (program 5m 51s, verify 32s)"),
          "v3.12 CDC total time excludes idle wait");
    {   /* STATUS.TXT (2 sectors) shows total time;
         * replug first: medium is ejected after finalize */
        static uint8_t sec2[1024];
        msc_on_bus_reset();
        scsi_read10(data_start + 16, 2, sec2);
        CHECK(strstr((char*)sec2,
              "Total time: 6m 23s (program 5m 51s, verify 32s)"),
              "v3.12 STATUS.TXT total time excludes idle");
    }
    CHECK(sim_flash[0] == 0xA5 && sim_flash[2999] == 0xA5,
          "sim flash programmed");
    msc_on_bus_reset();   /* replug */

    /* SYNCHRONIZE CACHE + eject, then TUR must fail */
    memset(cb, 0, sizeof cb); cb[0] = 0x35;
    send_cbw(cb, 10, 0, 0); check_csw(0, "SYNCHRONIZE CACHE");
    memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02; /* LoEj */
    send_cbw(cb, 6, 0, 0); check_csw(0, "START STOP eject");
    memset(cb, 0, sizeof cb); cb[0] = 0x00;
    send_cbw(cb, 6, 0, 0); pump(8);
    CHECK(in_len >= 13 && in_capture[in_len-1] == 1,
          "TUR fails after eject");
    /* REQUEST SENSE: not ready / medium not present */
    memset(cb, 0, sizeof cb); cb[0] = 0x03; cb[4] = 18;
    send_cbw(cb, 6, 18, 1); pump(8);
    CHECK(in_capture[2]==0x02 && in_capture[12]==0x3A,
          "REQUEST SENSE 02/3A");
    check_csw(0, "REQUEST SENSE");
    /* replug */
    msc_on_bus_reset();
    memset(cb, 0, sizeof cb); cb[0] = 0x00;
    send_cbw(cb, 6, 0, 0); check_csw(0, "TUR ok after bus reset");

    /* Unknown opcode -> CSW fail, then sense 05/20 */
    memset(cb, 0, sizeof cb); cb[0] = 0xFF;
    send_cbw(cb, 6, 0, 0); pump(8);
    CHECK(in_len >= 13 && in_capture[in_len-1] == 1,
          "unknown opcode CSW fail");

    /* MODE SENSE(6) all pages, with block descriptor */
    memset(cb, 0, sizeof cb); cb[0] = 0x1A; cb[2] = 0x3F; cb[4] = 64;
    send_cbw(cb, 6, 64, 1); pump(8);
    CHECK(in_capture[3] == 8 && in_capture[10] == 0x02 &&
          in_capture[11] == 0x00 && in_capture[12] == 0x08,
          "MODE SENSE(6) blkdesc 512 + caching page");
    /* FLASH.BIN detection; System Volume Information ignored */
    scsi_read10(root_start, 1, sec);
    memset(sec + 96, 0, 32);
    memcpy(sec + 96, "SYSTEM~1   ", 11); sec[96+11] = 0x10; /* dir */
    memset(sec + 128, 0, 32);
    memcpy(sec + 128, "FLASH   BIN", 11); sec[128+11] = 0x20;
    sec[128+26] = 6; sec[128+28] = 0x00; sec[128+29] = 0x08; /* 2048 */
    scsi_write10(root_start, 1, sec);
    scsi_read10(data_start + 16, 1, sec);
    CHECK(strstr((char*)sec, "FLASH.BIN") &&
          strstr((char*)sec, "size=2048"), "FLASH.BIN detected");
    /* Invalid CBW -> stall state, BOT reset recovers */
    memset(msc_out_buf, 0xEE, 64);
    in_len = 0; msc_out_len = 31; msc_out_ready = 1; pump(4);
    msc_bot_reset(); pump(4);
    memset(cb, 0, sizeof cb); cb[0] = 0x00;
    send_cbw(cb, 6, 0, 0); check_csw(0, "TUR ok after BOT reset");
    /* v2 streaming: 11845B file, clusters 10->11 (spc=16,
     * 8KB/cluster), data written out of order (cluster 11
     * sectors first, then cluster 10), FAT chain written
     * after first data cluster (window), eject -> PASS. */
    {
        static uint8_t big[16384];
        uint32_t i;
        for (i = 0; i < sizeof(big); i++)
            big[i] = (uint8_t)(i * 37u + (i >> 8));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        /* root entry FLASH.ROM cluster 10 size 0 */
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 10;
        memset(sec + 128, 0, 32);
        scsi_write10(root_start, 1, sec);
        /* data: cluster 11 first (file offset 8192..), 8 sec */
        scsi_write10(data_start + 9*16, 8, big + 8192);
        /* FAT chain 10->11->EOC (FAT1 sector 1) */
        scsi_read10(1, 1, sec);
        sec[10*2] = 11; sec[10*2+1] = 0;
        sec[11*2] = 0xFF; sec[11*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        /* data: cluster 10 (offset 0..8191), 16 sec */
        scsi_write10(data_start + 8*16, 16, big);
        /* size update 11845 */
        scsi_read10(root_start, 1, sec);
        sec[96+28] = 11845 & 0xFF; sec[96+29] = 11845 >> 8;
        scsi_write10(root_start, 1, sec);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject finalize 11845B");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "11845B out-of-order streaming PASS");
        CHECK(!memcmp(sim_flash, big, 11845),
              "sim flash matches 11845B file");
        CHECK(led_result_seen == 1, "LED PASS 11845B");
        /* STATUS shows PASS */
        msc_on_bus_reset();
        scsi_read10(data_start + 16, 1, sec);
        CHECK(strstr((char*)sec, "PASS"), "STATUS.TXT PASS state");
        /* incomplete copy: new file, partial data, eject -> FAIL */
        scsi_read10(root_start, 1, sec);
        sec[96+26] = 20; sec[96+28] = 0; sec[96+29] = 0x20; /* 8192 */
        scsi_write10(root_start, 1, sec);
        scsi_write10(data_start + 18*16, 4, big); /* only 2KB */
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject incomplete");
        CHECK(strstr(log_capture, "FAIL: incomplete"),
              "incomplete copy FAIL");
        CHECK(led_result_seen == 0, "LED FAIL incomplete");
        msc_on_bus_reset();
    }
    /* v2.1 regression (2026-12-17 user log): host creates
     * FLASH.ROM size=0 start_cluster=0, writes data sectors
     * (cluster 7) BEFORE the final dir update sets
     * size=670 start_cluster=7. Data must not be lost, and
     * the 0->7 cluster transition must not restart the copy.
     * Sequence: dir 0/0 -> data (2 sec) -> FAT 7=EOC ->
     * dir 670/7 -> eject -> PASS, flash matches 670B. */
    {
        static uint8_t small[1024];
        uint32_t i;
        for (i = 0; i < sizeof(small); i++)
            small[i] = (uint8_t)(i * 13u + 0x5Au);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        msc_init(64u * 1024 * 1024, jedec, 0);
        /* root entry FLASH.ROM size 0 cluster 0 */
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; /* cluster 0, size 0 */
        scsi_write10(root_start, 1, sec);
        /* data sectors at cluster 7 before dir knows it */
        scsi_write10(data_start + 5*16, 2, small);
        /* FAT chain cluster 7 = EOC */
        scsi_read10(1, 1, sec);
        sec[7*2] = 0xFF; sec[7*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        /* final dir update size=670 cluster=7 */
        scsi_read10(root_start, 1, sec);
        sec[96+26] = 7;
        sec[96+28] = 670 & 0xFF; sec[96+29] = 670 >> 8;
        log_len = 0; log_capture[0] = 0;
        scsi_write10(root_start, 1, sec);
        CHECK(!strstr(log_capture,
                      "streaming program started"),
              "670B 0->7 cluster does not restart copy");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject finalize 670B");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "670B data-before-cluster PASS on eject");
        CHECK(!memcmp(sim_flash, small, 670),
              "sim flash matches 670B file");
        CHECK(led_result_seen == 1, "LED PASS 670B");
        msc_on_bus_reset();
    }

    /* v3.4 regression: re-drag the identical 670B file
     * (same name/size/start cluster 7) after PASS, with
     * different content, data sectors first and then an
     * identical root-dir entry. v3.3 ignored the data
     * (no-change dir entry skipped, prepare never re-ran,
     * old PASS stood). Must restart, re-prepare, program
     * the new content and PASS again. */
    {
        static uint8_t small2[1024];
        uint32_t i;
        int pc0 = prepare_calls;
        for (i = 0; i < sizeof(small2); i++)
            small2[i] = (uint8_t)(i * 7u + 0x31u);
        led_result_seen = -1;
        scsi_write10(data_start + 5*16, 2, small2);
        scsi_read10(root_start, 1, sec);
        scsi_write10(root_start, 1, sec); /* identical entry */
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject re-drag 670B");
        CHECK(prepare_calls == pc0 + 1,
              "v3.4 re-drag re-runs pre-program prepare");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v3.4 re-drag identical file PASS again");
        CHECK(!memcmp(sim_flash, small2, 670),
              "v3.4 re-drag flash matches new content");
        CHECK(led_result_seen == 1, "LED PASS re-drag");
        msc_on_bus_reset();
    }
    /* v2.1 guard: a foreign/system sector buffered during
     * the unknown-cluster phase must not be mis-programmed.
     * 9000B file on non-contiguous clusters 7->9, system
     * sector on cluster 8 (FAT EOC, not in chain) written
     * while dir still says cluster=0. Contiguous fallback
     * would map cluster 8 onto file offset 8192; the purge
     * must drop it instead -> PASS, flash matches file. */
    {
        static uint8_t big2[16384];
        static uint8_t syssec[512];
        uint32_t i;
        for (i = 0; i < sizeof(big2); i++)
            big2[i] = (uint8_t)(i * 29u + 0x11u);
        memset(syssec, 0xEE, sizeof(syssec));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; /* cluster 0, size 0 */
        scsi_write10(root_start, 1, sec);
        /* system sector cluster 8 + file data 7 and 9,
         * all before the dir update reveals cluster 7 */
        scsi_write10(data_start + 6*16, 1, syssec);
        scsi_write10(data_start + 5*16, 16, big2);
        scsi_write10(data_start + 7*16, 2, big2 + 8192);
        /* FAT: 7->9, 9=EOC, 8=EOC (foreign) */
        scsi_read10(1, 1, sec);
        sec[7*2] = 9;    sec[7*2+1] = 0;
        sec[9*2] = 0xFF; sec[9*2+1] = 0xFF;
        sec[8*2] = 0xFF; sec[8*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        scsi_read10(root_start, 1, sec);
        sec[96+26] = 7;
        sec[96+28] = 9000 & 0xFF; sec[96+29] = 9000 >> 8;
        scsi_write10(root_start, 1, sec);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject finalize 9000B");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "9000B foreign-sector-in-window PASS");
        CHECK(!memcmp(sim_flash, big2, 9000),
              "sim flash matches 9000B, no system sector");
        CHECK(led_result_seen == 1, "LED PASS 9000B");
        msc_on_bus_reset();
    }
    /* v2.2 capacity margin: 64MiB chip -> 68MiB volume,
     * free space (clusters-2 README/STATUS) must fit a
     * full 64MiB file; >64MiB file refused; exactly
     * 64MiB accepted (finalize then incomplete, no data). */
    {
        uint32_t clusters, free_bytes;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(0, 1, sec);
        fat_sec = le16(sec+22); root_start = 1 + 2*fat_sec;
        data_start = root_start + 8;
        clusters = (le32(sec+32) - data_start) / sec[13];
        free_bytes = (clusters - 2) * sec[13] * 512u;
        printf("info: vol clusters=%u free=%u bytes\n",
               clusters, free_bytes);
        CHECK(sec[13] == 16 && clusters >= 4085 &&
              clusters <= 65525, "68MB FAT16 geometry valid");
        CHECK(free_bytes >= 64u * 1024 * 1024,
              "free space fits 64MiB file");
        /* oversize: 64MiB+1 refused */
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 10;
        { uint32_t sz = 64u * 1024 * 1024 + 1;
          memcpy(sec + 96 + 28, &sz, 4); }
        log_len = 0; log_capture[0] = 0;
        scsi_write10(root_start, 1, sec);
        CHECK(strstr(log_capture,
                     "file larger than chip capacity, refused"),
              ">64MiB file refused");
        /* exactly 64MiB: accepted, finalize = incomplete */
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 10;
        { uint32_t sz = 64u * 1024 * 1024;
          memcpy(sec + 96 + 28, &sz, 4); }
        log_len = 0; log_capture[0] = 0;
        scsi_write10(root_start, 1, sec);
        CHECK(!strstr(log_capture, "refused"),
              "exactly 64MiB file accepted");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject 64MiB no data");
        CHECK(strstr(log_capture, "FAIL: incomplete"),
              "64MiB no-data finalize incomplete (not refused)");
        msc_on_bus_reset();
    }
    /* Geometry scaling: 16MB chip -> 20MB vol, spc=8 */
    msc_init(16u * 1024 * 1024, jedec, 0);
    memset(cb, 0, sizeof cb); cb[0] = 0x25;
    send_cbw(cb, 10, 8, 1); pump(8);
    last_lba = ((uint32_t)in_capture[0]<<24)|(in_capture[1]<<16)|
               (in_capture[2]<<8)|in_capture[3];
    CHECK(last_lba == 40959, "16MB chip READ CAPACITY (20MB vol)");
    check_csw(0, "16MB READ CAPACITY");
    scsi_read10(0, 1, sec);
    CHECK(sec[13] == 8, "16MB chip BPB spc=8");


    /* v2.3 regression 1: directory size lags data (host
     * updates size in 1MB batches, data ahead of size).
     * Sectors beyond provisional size must not be dropped.
     * 2MB file, clusters 4..259 contiguous. */
    {
        static uint8_t *big3;
        uint32_t i, c;
        big3 = malloc(2u * 1024 * 1024);
        for (i = 0; i < 2u * 1024 * 1024; i++)
            big3[i] = (uint8_t)(i * 17u + (i >> 10));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(0, 1, sec);
        fat_sec = le16(sec+22); root_start = 1 + 2*fat_sec;
        data_start = root_start + 8;
        /* dir: cluster 4 size 0; FAT chain 4..259 */
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        scsi_write10(root_start, 1, sec);
        for (i = 0; i < fat_sec; i++) {
            memset(sec, 0, 512);
            if (i == 0) { sec[0]=0xF8; sec[1]=0xFF; sec[2]=0xFF; sec[3]=0xFF;
                          sec[4]=0xFF; sec[5]=0xFF; sec[6]=0xFF; sec[7]=0xFF; }
            { uint32_t cl;
              for (cl = 4; cl < 260; cl++) {
                  uint32_t off = cl * 2;
                  if (off / 512 == i) {
                      uint16_t v = cl + 1 < 260 ? cl + 1 : 0xFFFF;
                      sec[off % 512] = v & 0xFF;
                      sec[off % 512 + 1] = v >> 8;
                  }
              } }
            scsi_write10(1 + i, 1, sec);
        }
        /* batch 1: 1MB data, then size=1MB; batch 2 data
         * (ahead of size), then size=2MB */
        for (c = 0; c < 128; c++)
            scsi_write10(data_start + (2 + c) * 16, 16,
                         big3 + c * 8192);
        scsi_read10(root_start, 1, sec);
        { uint32_t sz = 1024 * 1024; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        for (c = 128; c < 256; c++)
            scsi_write10(data_start + (2 + c) * 16, 16,
                         big3 + c * 8192);
        scsi_read10(root_start, 1, sec);
        { uint32_t sz = 2 * 1024 * 1024; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); pump(64); /* non-blocking verify: 2MB/64KB */
        check_csw(0, "eject size-lag 2MB");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v2.3 size-lag data not dropped PASS");
        CHECK(!memcmp(sim_flash, big3, 2u * 1024 * 1024),
              "v2.3 size-lag flash matches");
        free(big3);
        msc_on_bus_reset();
    }
    /* v2.3 regression 2: append read-modify-write. Host
     * writes 12KB, reads cluster back (must get real data,
     * not zeros), merges +4KB, writes cluster back, size
     * 16KB. Final data wins, CRC adjusted -> PASS. Also
     * direct rewrite with different data -> PASS. */
    {
        static uint8_t f16[16384];
        static uint8_t cl[8192];
        uint32_t i;
        for (i = 0; i < sizeof(f16); i++)
            f16[i] = (uint8_t)(i * 31u + (i >> 8));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        { uint32_t sz = 12288; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[4*2] = 5; sec[4*2+1] = 0;
        sec[5*2] = 0xFF; sec[5*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        scsi_write10(data_start + 2*16, 24, f16); /* 12KB */
        scsi_read10(data_start + 3*16, 16, cl);   /* cluster 5 */
        CHECK(!memcmp(cl, f16 + 8192, 4096),
              "v2.3 file readback returns programmed data");
        memcpy(cl + 4096, f16 + 12288, 4096);
        scsi_write10(data_start + 3*16, 16, cl);  /* RMW back */
        /* direct rewrite sector 0 with different data */
        memset(cl, 0x3C, 512);
        scsi_write10(data_start + 2*16, 1, cl);
        memset(f16, 0x3C, 512);
        scsi_read10(root_start, 1, sec);
        { uint32_t sz = 16384; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject RMW 16KB");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v2.3 RMW+rewrite final-data PASS");
        CHECK(!memcmp(sim_flash, f16, 16384),
              "v2.3 RMW flash matches final data");
        CHECK(led_result_seen == 1, "LED PASS RMW");
        msc_on_bus_reset();
    }
    /* v2.3: README.TXT (>512B) reads across 2 sectors */
    {
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(data_start, 2, sec);
        CHECK(strstr((char*)sec, "STREAMING") &&
              sec[512] != 0, "v2.3 README second sector present");
    }

    /* v3.5 burst-write-during-erase simulation: one
     * WRITE(10) of 32 sectors (16KB file, clusters 4->5).
     * The host streams 512B packets into the EP1 ring while
     * the consumer is stalled (erase): 16 queue, the rest
     * are NAK-held and retried as the consumer drains into
     * msc_poll(). No packet may be lost or reordered; the
     * file must program and PASS exactly as before. */
    {
        static uint8_t burst_data[16384];
        static out_ring_t bring;
        uint32_t i, host_idx = 0, recvd = 0, nak_held = 0;
        for (i = 0; i < sizeof(burst_data); i++)
            burst_data[i] = (uint8_t)(i * 23u + (i >> 9) + 0x41u);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        memset(&bring, 0, sizeof bring);
        led_result_seen = -1;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(0, 1, sec);
        fat_sec = le16(sec+22); root_start = 1 + 2*fat_sec;
        data_start = root_start + 8;
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        { uint32_t sz = 16384; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[4*2] = 5; sec[4*2+1] = 0;
        sec[5*2] = 0xFF; sec[5*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        /* WRITE(10) CBW: 32 sectors at cluster 4 */
        memset(cb, 0, sizeof cb); cb[0] = 0x2A;
        { uint32_t lba = data_start + 2*16;
          cb[2]=lba>>24; cb[3]=lba>>16; cb[4]=lba>>8; cb[5]=lba;
          cb[7]=0; cb[8]=32; }
        send_cbw(cb, 10, 16384, 0);
        /* Host burst while consumer stalled in erase:
         * fill the ring, then NAK. */
        while (host_idx < 32 &&
               out_ring_push(&bring, burst_data + host_idx*512,
                             512))
            host_idx++;
        CHECK(host_idx == OUT_RING_SLOTS,
              "v3.5 burst: 16 pkts queued during erase stall");
        CHECK(!out_ring_push(&bring, burst_data + host_idx*512,
                             512),
              "v3.5 burst: 17th pkt NAK-held, not dropped");
        nak_held++;
        /* Drain: consumer pops into staging + msc_poll
         * (erase/program), host retries held packets. */
        while (recvd < 32) {
            uint16_t plen;
            if (out_ring_pop(&bring, msc_out_buf, &plen)) {
                msc_out_len = plen;
                msc_out_ready = 1;
                pump(2);
                recvd++;
            }
            while (host_idx < 32 &&
                   out_ring_push(&bring,
                                 burst_data + host_idx*512, 512))
                host_idx++;
        }
        CHECK(host_idx == 32 && bring.peak == OUT_RING_SLOTS,
              "v3.5 burst: all 32 pkts delivered, peak=16");
        check_csw(0, "v3.5 burst WRITE(10)");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); pump(16);
        check_csw(0, "eject v3.5 burst 16KB");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v3.5 burst file PASS on eject");
        CHECK(!memcmp(sim_flash, burst_data, 16384),
              "v3.5 burst flash matches, no loss/reorder");
        CHECK(led_result_seen == 1, "LED PASS v3.5 burst");
        msc_on_bus_reset();
    }
    /* v3.6 regression: BOT reset landing during the last
     * WRITE sector's erase must not produce a stale CSW for
     * the aborted transfer (host would read it as the reply
     * to its next CBW). The next CBW must get its own CSW. */
    {
        msc_init(64u * 1024 * 1024, jedec, 0);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        { uint32_t sz = 512; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        memset(sec, 0x5A, 512);
        arm_bot_reset_in_erase = 1;
        /* WRITE(10) 1 sector, packets by hand so the CSW
         * capture is not consumed by check_csw */
        memset(cb, 0, sizeof cb); cb[0] = 0x2A;
        { uint32_t lba = data_start + 2*16;
          cb[2]=lba>>24; cb[3]=lba>>16; cb[4]=lba>>8; cb[5]=lba;
          cb[7]=0; cb[8]=1; }
        send_cbw(cb, 10, 512, 0);
        { uint32_t off;
          for (off = 0; off < 512; off += 64) {
              memcpy(msc_out_buf, sec + off, 64);
              msc_out_len = 64; msc_out_ready = 1; pump(2);
          } }
        pump(8);
        CHECK(in_len == 0,
              "v3.6 no stale CSW after BOT reset in erase");
        memset(cb, 0, sizeof cb); cb[0] = 0x00;
        send_cbw(cb, 6, 0, 0); pump(8);
        CHECK(in_len == 13 && !memcmp(in_capture, "USBS", 4) &&
              in_capture[12] == 0,
              "v3.6 next CBW gets its own CSW after reset");
        msc_on_bus_reset();
    }
    /* v3.7 CONFIG.INI: generated file, parse valid/invalid,
     * verify=off, offset programming, oversize refusal. */
    {
        static uint8_t small3[1024];
        struct msc_config cfgv = {1, 0, 1, 0, 0};
        uint32_t clusters, cfg_cluster, cfg_lba, i;
        int pc0, ac0;
        for (i = 0; i < sizeof(small3); i++)
            small3[i] = (uint8_t)(i * 11u + 0x77u);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        msc_config_init(&cfgv);
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(0, 1, sec);
        fat_sec = le16(sec+22); root_start = 1 + 2*fat_sec;
        data_start = root_start + 8;
        clusters = (le32(sec+32) - data_start) / sec[13];
        cfg_cluster = clusters + 1;
        cfg_lba = data_start + (cfg_cluster - 2) * sec[13];
        scsi_read10(root_start, 1, sec);
        CHECK(!memcmp(sec+96, "CONFIG  INI", 11) &&
              le32(sec+96+28) == 1024,
              "v3.7 CONFIG.INI root entry");
        CHECK((uint32_t)(sec[96+26] | (sec[96+27] << 8)) == (cfg_cluster & 0xFFFF),
              "v3.7 CONFIG.INI on last cluster");
        scsi_read10(cfg_lba, 1, sec);
        CHECK(strstr((char*)sec, "verify=on") &&
              strstr((char*)sec, "spi_speed=auto") &&
              strstr((char*)sec, "offset=0") &&
              strstr((char*)sec, "drive=low"),
              "v3.7/v3.16 CONFIG.INI generated defaults");
        /* valid edit: verify off, cap 12, offset 64KB */
        memset(sec, 0, 512);
        strcpy((char*)sec,
               "; edited\r\n[programmer]\r\nverify=off\r\n"
               "spi_speed=12\r\noffset=0x10000\r\n");
        pc0 = persist_calls; ac0 = apply_calls;
        scsi_write10(cfg_lba, 1, sec);
        msc_config_get(&cfgv);
        CHECK(cfgv.verify == 0 && cfgv.spi_speed == 12 &&
              cfgv.offset == 65536,
              "v3.7 config parse valid values");
        CHECK(persist_calls == pc0 + 1 &&
              persisted_cfg.offset == 65536,
              "v3.7 config persisted");
        CHECK(apply_calls == ac0 + 1 && last_apply_cap == 12,
              "v3.7 spi_speed cap applied");
        scsi_read10(cfg_lba, 1, sec);
        CHECK(strstr((char*)sec, "verify=off") &&
              strstr((char*)sec, "spi_speed=12") &&
              strstr((char*)sec, "offset=65536"),
              "v3.7 CONFIG.INI regenerated with values");
        /* invalid edit: all bad, previous values kept */
        memset(sec, 0, 512);
        strcpy((char*)sec,
               "verify=maybe\r\nspi_speed=99\r\n"
               "offset=123\r\nbogus=1\r\n");
        log_len = 0; log_capture[0] = 0;
        scsi_write10(cfg_lba, 1, sec);
        msc_config_get(&cfgv);
        CHECK(cfgv.verify == 0 && cfgv.spi_speed == 12 &&
              cfgv.offset == 65536,
              "v3.7 invalid config keeps previous values");
        CHECK(strstr(log_capture, "config error"),
              "v3.7 invalid config logged");
        scsi_read10(data_start + 16, 1, sec); /* STATUS */
        CHECK(strstr((char*)sec, "Config: verify=off") &&
              strstr((char*)sec, "Config error:"),
              "v3.7 STATUS shows config + error");
        /* offset programming + verify off: 670B at 64KB */
        scsi_read10(root_start, 1, sec);
        memset(sec + 128, 0, 32);
        memcpy(sec + 128, "FLASH   ROM", 11);
        sec[128+11] = 0x20; sec[128+26] = 7;
        sec[128+28] = 670 & 0xFF; sec[128+29] = 670 >> 8;
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[7*2] = 0xFF; sec[7*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        scsi_write10(data_start + 5*16, 2, small3);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject offset 670B");
        CHECK(strstr(log_capture, "verify SKIPPED"),
              "v3.7 verify=off PASS skipped");
        CHECK(!memcmp(sim_flash + 65536, small3, 670) &&
              sim_flash[0] == 0xFF,
              "v3.7 offset flash content at 64KB, base untouched");
        CHECK(led_result_seen == 1, "LED PASS offset verify-off");
        msc_on_bus_reset();
        /* offset+size beyond capacity refused */
        memset(sec, 0, 512);
        strcpy((char*)sec, "offset=67104768\r\n"); /* 64MB-4KB */
        scsi_write10(cfg_lba, 1, sec);
        scsi_read10(root_start, 1, sec);
        memset(sec + 128, 0, 32);
        memcpy(sec + 128, "FLASH   ROM", 11);
        sec[128+11] = 0x20; sec[128+26] = 9;
        { uint32_t sz = 8192; memcpy(sec + 128 + 28, &sz, 4); }
        log_len = 0; log_capture[0] = 0;
        scsi_write10(root_start, 1, sec);
        CHECK(strstr(log_capture, "offset+file larger"),
              "v3.7 offset+size beyond chip refused");
        /* v3.16 drive option + learned cap */
        memset(sec, 0, 512);
        strcpy((char*)sec, "drive=high\r\n");
        scsi_write10(cfg_lba, 1, sec);
        msc_config_get(&cfgv);
        CHECK(cfgv.drive_low == 0 && drive_calls >= 1 &&
              last_drive_low == 0 && persisted_cfg.drive_low == 0,
              "v3.16 drive=high parsed/applied/persisted");
        memset(sec, 0, 512);
        strcpy((char*)sec, "drive=medium\r\n");
        scsi_write10(cfg_lba, 1, sec);
        msc_config_get(&cfgv);
        CHECK(cfgv.drive_low == 0,
              "v3.16 invalid drive keeps previous");
        /* learned cap: recorded, persisted at idle poll */
        pc0 = persist_calls;
        msc_learn_speed_cap(12);
        msc_config_get(&cfgv);
        CHECK(cfgv.learned_cap == 12 &&
              msc_config_effective_cap() == 12,
              "v3.16 learned cap effective");
        pump(4);
        CHECK(persist_calls > pc0 &&
              persisted_cfg.learned_cap == 12,
              "v3.16 learned cap persisted at idle");
        /* explicit spi_speed clears learned cap */
        memset(sec, 0, 512);
        strcpy((char*)sec, "spi_speed=auto\r\n");
        scsi_write10(cfg_lba, 1, sec);
        msc_config_get(&cfgv);
        CHECK(cfgv.learned_cap == 0 &&
              msc_config_effective_cap() == 0,
              "v3.16 explicit spi_speed clears learned cap");
        /* reset to defaults */
        msc_config_reset();
        msc_config_get(&cfgv);
        CHECK(cfgv.verify == 1 && cfgv.spi_speed == 0 &&
              cfgv.drive_low == 1 && cfgv.learned_cap == 0 &&
              cfgv.offset == 0 && last_apply_cap == 0,
              "v3.7/v3.16 config reset defaults + auto speed");
        msc_on_bus_reset();
    }
    /* v3.9 regression (2026-12-18 64MB stall): page program
     * timeout mid-copy, chip recovers. Sector must be
     * retried via block RMW, run must PASS with exact
     * content -- not ERROR + discarded remainder. */
    {
        static uint8_t f39[16384];
        uint32_t i;
        for (i = 0; i < sizeof(f39); i++)
            f39[i] = (uint8_t)(i * 17u + (i >> 7) + 0x3Cu);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        led_result_seen = -1;
        recover_calls = 0; recover_fail = 0;
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 7;
        { uint32_t sz = 12000; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[7*2] = 8; sec[7*2+1] = 0;
        sec[8*2] = 0xFF; sec[8*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        /* cluster 7 (16 sectors) fine, then inject two
         * program timeouts during cluster 8 */
        scsi_write10(data_start + 5*16, 16, f39);
        program_fail_left = 2;
        scsi_write10(data_start + 6*16, 8, f39 + 8192);
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject v3.9 timeout retry");
        CHECK(recover_calls >= 1,
              "v3.9 program timeout triggers recovery");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v3.9 timeout+recovery run PASS");
        CHECK(!memcmp(sim_flash, f39, 12000),
              "v3.9 flash exact after partial-program retry");
        msc_on_bus_reset();
    }
    /* v3.9: prepare refusal (ID FF) then host keeps sending
     * mid-file sectors: must NOT restart repeatedly /
     * discard count silently. Only offset-0 sector (true
     * re-drag) restarts. */
    {
        static uint8_t f39b[8192];
        uint32_t i;
        int pc0;
        for (i = 0; i < sizeof(f39b); i++)
            f39b[i] = (uint8_t)(i * 11u + 0x77u);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        msc_init(64u * 1024 * 1024, jedec, 0);
        prepare_fail = 1;
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 7;
        { uint32_t sz = 4096; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec); /* prepare refused */
        scsi_read10(1, 1, sec);
        sec[7*2] = 0xFF; sec[7*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        pc0 = prepare_calls;
        /* mid-file sectors (offset 2048..): no restart */
        log_len = 0; log_capture[0] = 0;
        scsi_write10(data_start + 5*16 + 4, 4, f39b + 2048);
        CHECK(prepare_calls == pc0,
              "v3.9 mid-copy sectors do not restart failed run");
        CHECK(strstr(log_capture, "ignored"),
              "v3.9 mid-copy ignore logged once");
        /* true re-drag: offset-0 sector restarts, ID back */
        prepare_fail = 0;
        scsi_write10(data_start + 5*16, 8, f39b);
        CHECK(prepare_calls == pc0 + 1,
              "v3.9 offset-0 re-drag restarts + re-prepares");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); check_csw(0, "eject v3.9 re-drag");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v3.9 re-drag after refusal PASS");
        CHECK(!memcmp(sim_flash, f39b, 4096),
              "v3.9 re-drag flash exact");
        msc_on_bus_reset();
    }
    /* v3.9 watchdog: RECEIVING, clock jumps 11s with no
     * sector -> watchdog log with BOT state. */
    {
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 7;
        { uint32_t sz = 67108864u; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        log_len = 0; log_capture[0] = 0;
        fake_ms += 11000u;
        pump(4);
        CHECK(strstr(log_capture, "watchdog: no sector for"),
              "v3.9 watchdog logs stall with BOT state");
        msc_on_bus_reset();
    }
    /* v3.12: complete receive -> one "programming complete"
     * log, then watchdog stays silent while waiting for
     * eject (2026-12-18: 740s of watchdog spam). */
    {
        static uint8_t f312[4096]; uint32_t i;
        for (i = 0; i < sizeof(f312); i++)
            f312[i] = (uint8_t)(i * 13u + (i >> 6));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        { uint32_t sz = 4096; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[4*2] = 0xFF; sec[4*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        log_len = 0; log_capture[0] = 0;
        scsi_write10(data_start + 2*16, 8, f312);
        CHECK(strstr(log_capture,
              "programming complete, eject or press f"),
              "v3.12 complete log once at last sector");
        log_len = 0; log_capture[0] = 0;
        fake_ms += 120000u;
        pump(8);
        CHECK(!strstr(log_capture, "watchdog"),
              "v3.12 no watchdog spam after complete");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); pump(64);
        check_csw(0, "eject v3.12 complete");
        CHECK(strstr(log_capture,
              "PASS: programmed + CRC32 verify OK"),
              "v3.12 complete-then-idle PASS");
        msc_on_bus_reset();
    }

    /* v3.10 A: erase timeout (cmd lost) with OLD image in flash.
     * Retry must not preserve old sectors 1..7 then program over. */
    {
        static uint8_t fa[8192]; uint32_t i;
        for (i=0;i<sizeof(fa);i++) fa[i]=(uint8_t)(i*17u+(i>>7)+0x3Cu);
        memset(sim_flash, 0x0F, 64u*1024*1024); /* old image */
        msc_init(64u*1024*1024, jedec, 0);
        scsi_read10(root_start,1,sec);
        memset(sec+96,0,32); memcpy(sec+96,"FLASH   ROM",11);
        sec[96+11]=0x20; sec[96+26]=7;
        { uint32_t sz=8192; memcpy(sec+96+28,&sz,4); }
        scsi_write10(root_start,1,sec);
        scsi_read10(1,1,sec); sec[7*2]=0xFF; sec[7*2+1]=0xFF;
        scsi_write10(1,1,sec);
        erase_fail_left=1; recover_fail=0;
        scsi_write10(data_start+5*16,16,fa);
        log_len=0; log_capture[0]=0;
        memset(cb,0,sizeof cb); cb[0]=0x1B; cb[4]=0x02;
        send_cbw(cb,6,0,0); check_csw(0,"eject audit A");
        CHECK(strstr(log_capture,"PASS: programmed + CRC32 verify OK"),"v3.10 A erase-fail retry PASS");
        CHECK(!memcmp(sim_flash,fa,8192),"v3.10 A flash exact (no old-data AND)");
        msc_on_bus_reset();
    }
    /* v3.10 B: program fail, then fail again during RMW rewrite
     * of block containing prior good sectors. Retry must reuse
     * saved RMW image, not re-read half-programmed block. */
    {
        static uint8_t fb[8192]; uint32_t i;
        for (i=0;i<sizeof(fb);i++) fb[i]=(uint8_t)(i*29u+(i>>5)+0x51u);
        memset(sim_flash,0xFF,64u*1024*1024);
        msc_init(64u*1024*1024,jedec,0);
        scsi_read10(root_start,1,sec);
        memset(sec+96,0,32); memcpy(sec+96,"FLASH   ROM",11);
        sec[96+11]=0x20; sec[96+26]=7;
        { uint32_t sz=8192; memcpy(sec+96+28,&sz,4); }
        scsi_write10(root_start,1,sec);
        scsi_read10(1,1,sec); sec[7*2]=0xFF; sec[7*2+1]=0xFF;
        scsi_write10(1,1,sec);
        scsi_write10(data_start+5*16,4,fb);      /* sectors 0-3 good */
        program_fail_left=2; recover_fail=0;     /* sector4 + rewrite page */
        scsi_write10(data_start+5*16+4,1,fb+2048);
        scsi_write10(data_start+5*16+5,11,fb+2560);
        log_len=0; log_capture[0]=0;
        memset(cb,0,sizeof cb); cb[0]=0x1B; cb[4]=0x02;
        send_cbw(cb,6,0,0); check_csw(0,"eject audit B");
        CHECK(strstr(log_capture,"PASS: programmed + CRC32 verify OK"),"v3.10 B double program-fail PASS");
        CHECK(!memcmp(sim_flash,fb,8192),"v3.10 B flash exact (prior sector intact)");
        if (memcmp(sim_flash,fb,8192)) {
            uint32_t d=0; while(d<8192 && sim_flash[d]==fb[d]) d++;
            printf("v3.10 B first diff at %u got %02X want %02X\n",d,sim_flash[d],fb[d]);
        }
        msc_on_bus_reset();
    }
    /* v3.11: 'm' live JEDEC adoption. Boot cache FF/fallback
     * must be replaced by a later valid live ID; a different
     * capacity updates chip bounds but not mounted volume
     * geometry; a different chip mid-run is deferred. */
    {
        uint8_t ff[3] = {0xFF,0xFF,0xFF};
        uint8_t id32[3] = {0xC2,0x20,0x19}; /* 32MB */
        msc_init(64u*1024*1024, ff, 1);
        log_len=0; log_capture[0]=0;
        msc_print_status();
        CHECK(strstr(log_capture,"JEDEC FF FF FF") &&
              strstr(log_capture,"capacity fallback"),
              "v3.11 boot FF fallback shown before live re-read");
        CHECK(msc_update_jedec(jedec,64u*1024*1024,0)==1,
              "v3.11 live C2 20 1A adopted, volume matches");
        log_len=0; log_capture[0]=0;
        msc_print_status();
        CHECK(strstr(log_capture,"chip 64MB vol 68MB") &&
              strstr(log_capture,"JEDEC C2 20 1A") &&
              !strstr(log_capture,"capacity fallback"),
              "v3.11 m status shows live ID, fallback cleared");
        scsi_read10(data_start+16,1,sec);
        CHECK(strstr((char*)sec,"JEDEC ID: C2 20 1A") &&
              !strstr((char*)sec,"capacity fallback"),
              "v3.11 STATUS.TXT shows live ID");
        CHECK(msc_update_jedec(id32,32u*1024*1024,0)==0,
              "v3.11 different capacity adopted, volume mismatch");
        log_len=0; log_capture[0]=0;
        msc_print_status();
        CHECK(strstr(log_capture,"chip 32MB vol 68MB") &&
              strstr(log_capture,"JEDEC C2 20 19") &&
              strstr(log_capture,"replug to resize") &&
              !strstr(log_capture,"capacity fallback"),
              "v3.11 m status chip capacity updated, volume boot-sized");
        scsi_read10(data_start+16,1,sec);
        CHECK(strstr((char*)sec,"Chip capacity: 32 MB") &&
              strstr((char*)sec,"live JEDEC adopted"),
              "v3.11 STATUS.TXT capacity + resize note");
        /* Deferred while RECEIVING: bounds must not move
         * under an active run. */
        msc_init(64u*1024*1024, jedec, 0);
        scsi_read10(root_start,1,sec);
        memset(sec+96,0,32); memcpy(sec+96,"FLASH   ROM",11);
        sec[96+11]=0x20; sec[96+26]=7;
        { uint32_t sz=67108864u; memcpy(sec+96+28,&sz,4); }
        scsi_write10(root_start,1,sec);
        CHECK(msc_update_jedec(id32,32u*1024*1024,0)==-1,
              "v3.11 different chip deferred while RECEIVING");
        log_len=0; log_capture[0]=0;
        msc_print_status();
        CHECK(strstr(log_capture,"chip 64MB vol 68MB") &&
              strstr(log_capture,"JEDEC C2 20 1A"),
              "v3.11 deferred adoption keeps run cache");
        msc_on_bus_reset();
    }
    /* v3.13-audit REPRO: Windows-like batch size updates (sim64 B /
     * host_test v2.3 size-lag pattern): 16KB file, batch1
     * 8KB data then dir size=8192, 5min later batch2 8KB
     * then size=16384, 10min idle, eject. Correct: no
     * complete log / watchdog silence at batch1, program
     * time ~5m. v3.12 bug: complete at batch1, program 0s. */
    {
        static uint8_t fb[16384]; uint32_t i;
        for (i = 0; i < sizeof(fb); i++) fb[i] = (uint8_t)(i * 29u + (i >> 7));
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(0, 1, sec);
        fat_sec = le16(sec+22); root_start = 1 + 2*fat_sec;
        data_start = root_start + 8;
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4; /* cluster4 size0 */
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[4*2] = 5; sec[4*2+1] = 0;
        sec[5*2] = 0xFF; sec[5*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        scsi_write10(data_start + 2*16, 16, fb); /* batch1 8KB */
        scsi_read10(root_start, 1, sec);
        { uint32_t sz = 8192; memcpy(sec + 96 + 28, &sz, 4); }
        log_len = 0; log_capture[0] = 0;
        scsi_write10(root_start, 1, sec); /* size=batch1 */
        CHECK(!strstr(log_capture, "programming complete"),
              "v3.13-audit no premature complete at provisional size");
        fake_ms += 300000u; /* 5min stall / batch2 programming */
        log_len = 0; log_capture[0] = 0;
        pump(8);
        CHECK(strstr(log_capture, "watchdog"),
              "v3.13-audit watchdog still active before true complete");
        scsi_write10(data_start + 3*16, 16, fb + 8192);
        scsi_read10(root_start, 1, sec);
        { uint32_t sz = 16384; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        fake_ms += 600000u; /* idle wait for eject */
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); pump(64);
        check_csw(0, "eject audit batch");
        CHECK(strstr(log_capture, "PASS: programmed + CRC32 verify OK"),
              "v3.13-audit batch copy PASS");
        CHECK(strstr(log_capture, "(program 5m 0s,"),
              "v3.13-audit program time includes batch2 (5m)");
        msc_on_bus_reset();
    }
    /* v3.17: single readback glitch must be voted down by
     * 3 clean re-reads: no speed drop, no recovery, no
     * learned cap, run PASSes. v3.16 dropped speed on a
     * mismatch one re-read could not confirm. */
    {
        static uint8_t fg[4096]; uint32_t i;
        int sd0, rc0;
        for (i = 0; i < sizeof(fg); i++)
            fg[i] = (uint8_t)(i * 19u + (i >> 5) + 0x27u);
        memset(sim_flash, 0xFF, 64u * 1024 * 1024);
        msc_init(64u * 1024 * 1024, jedec, 0);
        scsi_read10(root_start, 1, sec);
        memset(sec + 96, 0, 32);
        memcpy(sec + 96, "FLASH   ROM", 11);
        sec[96+11] = 0x20; sec[96+26] = 4;
        { uint32_t sz = 4096; memcpy(sec + 96 + 28, &sz, 4); }
        scsi_write10(root_start, 1, sec);
        scsi_read10(1, 1, sec);
        sec[4*2] = 0xFF; sec[4*2+1] = 0xFF;
        scsi_write10(1, 1, sec);
        sd0 = speed_drop_calls; rc0 = recover_calls;
        read_glitch_addr = 0; read_glitch_left = 1;
        log_len = 0; log_capture[0] = 0;
        scsi_write10(data_start + 2*16, 8, fg);
        CHECK(strstr(log_capture, "3/3 re-reads OK") &&
              strstr(log_capture, "read glitch, keeping speed"),
              "v3.17 read glitch voted down 3/3");
        CHECK(speed_drop_calls == sd0 && recover_calls == rc0,
              "v3.17 glitch: no speed drop, no recovery");
        log_len = 0; log_capture[0] = 0;
        memset(cb, 0, sizeof cb); cb[0] = 0x1B; cb[4] = 0x02;
        send_cbw(cb, 6, 0, 0); pump(64);
        check_csw(0, "eject v3.17 glitch");
        CHECK(strstr(log_capture,
              "PASS: programmed + CRC32 verify OK"),
              "v3.17 glitch run PASS");
        CHECK(!memcmp(sim_flash, fg, 4096),
              "v3.17 glitch flash exact");
        msc_on_bus_reset();
    }
    /* v3.17: persist failure logs the reason code. */
    {
        persist_rc = -6;
        log_len = 0; log_capture[0] = 0;
        msc_learn_speed_cap(6);
        pump(4);
        CHECK(strstr(log_capture,
              "learned cap persist FAILED rc=6"),
              "v3.17 persist failure logs reason code");
        persist_rc = 1;
        msc_config_reset();
        msc_on_bus_reset();
    }
    /* Gap between two CRC nodes: inserting the missing sector
     * must coalesce BOTH neighbors and free a slot. Otherwise
     * a 64MB out-of-order copy fills prog_crc_nodes[96]. */
    {
        uint32_t i, start = 0, len = 0, crc = 0, ref = 0;
        msc_test_crc_reset();
        prog_crc_insert(0, 0x11111111u);
        prog_crc_insert(1, 0x22222222u);
        prog_crc_insert(2, 0x33333333u);
        CHECK(msc_test_crc_only(&start, &len, &ref) &&
              start == 0 && len == 3,
              "sequential sectors are one CRC node");
        msc_test_crc_reset();
        prog_crc_insert(0, 0x11111111u);
        prog_crc_insert(2, 0x33333333u);
        CHECK(msc_test_crc_count() == 2,
              "gap leaves two CRC nodes");
        prog_crc_insert(1, 0x22222222u);
        CHECK(msc_test_crc_only(&start, &len, &crc) &&
              start == 0 && len == 3 && crc == ref,
              "right-then-gap merges both sides, CRC matches");
        CHECK(!msc_test_crc_invalid(),
              "right-then-gap does not mark the tree full");
        msc_test_crc_reset();
        prog_crc_insert(2, 0x33333333u);
        prog_crc_insert(0, 0x11111111u);
        prog_crc_insert(1, 0x22222222u);
        CHECK(msc_test_crc_only(&start, &len, &crc) &&
              start == 0 && len == 3 && crc == ref,
              "left-extend gap merges both sides, CRC matches");
        msc_test_crc_reset();
        for (i = 0; i < 96u; i++)
            prog_crc_insert(i * 2u, 0xA0000000u + i);
        CHECK(msc_test_crc_count() == 96u && !msc_test_crc_invalid(),
              "96 isolated sectors fill the CRC tree");
        prog_crc_insert(1, 0xB0000001u);
        CHECK(msc_test_crc_count() == 95u,
              "bridging one gap frees a CRC slot");
        prog_crc_insert(1000, 0xC0000001u);
        CHECK(!msc_test_crc_invalid() && msc_test_crc_count() == 96u,
              "freed slot accepts a non-adjacent sector");
        msc_test_crc_reset();
    }
    CHECK(prepare_calls >= 3, "v3.3 pre-program prepare called per run");
    printf(failures ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n",
           failures);
    return failures ? 1 : 0;
}
