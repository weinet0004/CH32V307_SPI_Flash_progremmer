/* USBFS composite CDC+MSC drag-drop v2.2 (streaming) for
 * YD-CH32V307VCT6, based on hardware-proven SPI test v3.
 * CDC COM (EP1/2/3) + MSC drive (EP4 OUT/EP5 IN) on the
 * Full-Speed port (PA11/12). Virtual FAT16 sized from the
 * JEDEC capacity byte at boot; dragging Flash.rom/Flash.bin
 * is stream-programmed (erase-on-write, CRC verify on
 * eject or CDC 'f').
 * SPI1 erase/write/verify test (t/T) kept from v3.
 * Stage 1: 3.3V SPI NOR only, direct wiring, no level shifter yet.
 * PA4=CS(GPIO) PA5=SCK PA6=MISO PA7=MOSI; WP#/HOLD# to 3.3V.
 * Hardware-confirmed chip: Macronix C2 20 1A (MX25L51245G /
 * MX66L51235F family, 512Mbit/64MB, 3.3V). CDC: i=JEDEC ID,
 * r=read 16B@0, t/T=erase+write+verify test (two-step confirm),
 * ?=help, every received char echoes.
 * 4-byte-address opcodes (Macronix/JEDEC standard, no EN4B mode
 * switch needed): READ4B 0x13, PP4B 0x12, SE4B 0x21 (4KB sector).
 * Test sector 0x3FFF000 = last 4KB sector of the 64MB chip.
 * LED: red PA15 slow blink=waiting, toggles per SPI command;
 * blue PB4 solid=configured, toggles per RX packet.
 * v2 fix: v1 sent a 90-byte banner in one USBFS_Endp_DataUp call
 * into the 64-byte EP3 buffer (TLEN>wMaxPacketSize), wedging EP3
 * busy so all later TX (echo/commands) silently failed. All TX
 * now goes through cdc_send(), chunked to <=64 bytes, and the
 * banner/prompt no longer depends on DTR. */
#include "ch32v30x.h"
#include "cdc_echo.h"
#include "msc.h"
#include "usbhs_device.h"
#include <string.h>
void *memcpy(void *d, const void *s, size_t n){
    uint8_t *dd=d; const uint8_t *ss=s;
    while(n--) *dd++=*ss++;
    return d;
}
void *memmove(void *d, const void *s, size_t n){
    uint8_t *dd=d; const uint8_t *ss=s;
    if (dd < ss) { while(n--) *dd++=*ss++; }
    else { dd+=n; ss+=n; while(n--) *--dd=*--ss; }
    return d;
}
void *memset(void *d, int v, size_t n){
    uint8_t *dd=d; while(n--) *dd++=(uint8_t)v; return d;
}
int memcmp(const void *a, const void *b, size_t n){
    const uint8_t *aa=a, *bb=b;
    while(n--){ if(*aa!=*bb) return *aa-*bb; aa++; bb++; }
    return 0;
}
int strcmp(const char *a, const char *b){
    while(*a && *a==*b){ a++; b++; }
    return (uint8_t)*a - (uint8_t)*b;
}
char *strcpy(char *d, const char *s){
    char *r=d; while((*d++=*s++)){} return r;
}
static inline void delay_reg(uint32_t n){
    __asm volatile ("1: addi %0, %0, -1\n\tbnez %0, 1b" : "+r"(n));
}
void Delay_Us(uint32_t n){ delay_reg(n * 24u); }
/* v3.8 monotonic ms for programming-time measurement.
 * SysTick free-running up-counter, HCLK/8 = 12MHz at
 * 96MHz core, no interrupt, CMP=max so it never reloads
 * in practice (64-bit CNT). Main-loop tick counting was
 * unusable: msc_poll() blocks for whole erase/program
 * operations, so loop iterations undercount badly.
 * Callers use unsigned subtraction, wrap-safe. */
static void systick_init(void){
    SysTick->CTLR = 0;
    SysTick->CNT = 0;
    SysTick->CMP = ~(uint64_t)0;
    SysTick->SR = 0;
    SysTick->CTLR = 1;   /* STE, STCLK=0 -> HCLK/8 */
}
uint32_t msc_now_ms(void){
    /* CNT/12000 via 16-bit limbs: plain 64-bit division
     * pulls in __udivdi3, unavailable in this nostdlib
     * clang/lld link. Result wraps at 2^32 ms (49 days);
     * callers subtract unsigned, so wrap is harmless. */
    uint64_t cnt = SysTick->CNT;
    uint32_t rem = 0, ms = 0;
    int i;
    for (i = 3; i >= 0; i--) {
        uint32_t cur = (rem << 16) |
                       ((uint32_t)(cnt >> (i * 16)) & 0xFFFFu);
        ms = (ms << 16) | (cur / 12000u);
        rem = cur % 12000u;
    }
    return ms;
}
void Delay_Ms(uint32_t n){ while(n--) delay_reg(24000u); }

#define LED_RED_PORT  GPIOA
#define LED_RED_PIN   GPIO_Pin_15
#define LED_BLUE_PORT GPIOB
#define LED_BLUE_PIN  GPIO_Pin_4

static void led_init(void){
    GPIO_InitTypeDef g = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    AFIO->PCFR1 = (AFIO->PCFR1 & 0xF0FFFFFFu) | 0x02000000u;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin = LED_RED_PIN;  GPIO_Init(LED_RED_PORT, &g);
    g.GPIO_Pin = LED_BLUE_PIN; GPIO_Init(LED_BLUE_PORT, &g);
    GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
    GPIO_ResetBits(LED_BLUE_PORT, LED_BLUE_PIN);
}

/* SPI1 mode 0, MSB first. PCLK2=96MHz; candidate clocks
 * 48/24/12/6MHz (BR 0/1/2/3). The chip is rated for 48MHz,
 * but Dupont wiring may not be: on hardware 2026-12-17 the
 * old double-read check passed 24MHz, then a 670B burn CRC-
 * failed and JEDEC read back garbage (16 1C 30). v3.3
 * therefore requires 8/8 identical, plausible JEDEC IDs at
 * boot for the chosen speed, re-verifies 8/8 before every
 * programming run, and drops one speed step on any mismatch.
 * v3.18: ID reads also fall back to 3MHz (BR 4) and 1.5MHz
 * (BR 5), matching spi-flash. 6MHz stays the floor for a
 * data-verify speed drop (prog_flash_speed_drop); noisy
 * jumper wires can still identify the chip below that. */
/* SMCPKG_SUPPORT>>>GrokBuildXXX */
/* static const uint8_t spi_br_table[4] = {0, 1, 2, 3}; */
/* static const char *const spi_mhz_table[4] = */
/*     {"48MHz", "24MHz", "12MHz", "6MHz"}; */
/* static uint8_t spi_speed_idx = 3; */
/* static uint8_t spi_br = 3; */
/* static char spi_mode_str[72] = "6MHz (not negotiated yet)"; */
static const uint8_t spi_br_table[] = {0, 1, 2, 3, 4, 5};
static const char *const spi_mhz_table[] = {
    "48MHz", "24MHz", "12MHz", "6MHz", "3MHz", "1.5MHz"};
#define SPI_SPEED_COUNT \
    ((uint8_t)(sizeof(spi_br_table) / sizeof(spi_br_table[0])))
#define SPI_SPEED_PROG_FLOOR 3u  /* index of 6MHz */
#define SPI_SPEED_LAST (SPI_SPEED_COUNT - 1u)
_Static_assert(sizeof(spi_mhz_table) / sizeof(spi_mhz_table[0]) ==
               sizeof(spi_br_table) / sizeof(spi_br_table[0]),
               "spi speed tables differ in length");
static uint8_t spi_speed_idx = SPI_SPEED_LAST; /* 1.5MHz until negotiate */
static uint8_t spi_br = 5;             /* spi_br_table[5], /64 = 1.5MHz */
static char spi_mode_str[80] = "1.5MHz (not negotiated yet)";
/* SMCPKG_SUPPORT<<<GrokBuildYYY */
static uint8_t boot_jedec_id[3] = {0xFF, 0xFF, 0xFF};
static uint8_t boot_id_stable = 0;     /* 8/8 identical at boot */
static uint8_t flash_fast_read = 0;    /* Macronix C2: 0x0C */
/* v3.20: `s` pins the ceiling so `i` cannot climb back to
 * 24MHz. Cleared by boot / CONFIG re-negotiation. */
static uint8_t spi_speed_manual = 0;
/* v3.16: GPIO slew for CS/SCK/MOSI. 50MHz slew on Dupont
 * wiring rings badly (2026-12-18: 24MHz JEDEC 8/8 stable
 * yet data verify error at 2MB into a 64MB burn). Low
 * drive still softens edges, but only at clocks the pin
 * can actually make. v3.18: a fixed GPIO_Speed_10MHz while
 * boot probes 24MHz (or 12MHz) stretches SCK until the
 * flash samples a shifted ID. Driver speed follows SCK;
 * drive=high keeps 50MHz slew at every clock. */
static uint8_t spi_drive_low = 1;
#define FLASH_CS_PORT GPIOA
#define FLASH_CS_PIN  GPIO_Pin_4
/* PCLK2/2^br. 12MHz and above need the 50MHz driver;
 * GPIO_Speed_10MHz is specified only to 10MHz. */
static GPIOSpeed_TypeDef spi_pin_speed(uint8_t br){
    if (br <= 2u) return GPIO_Speed_50MHz;
    if (!spi_drive_low) return GPIO_Speed_50MHz;
    if (br <= 4u) return GPIO_Speed_10MHz; /* 6MHz, 3MHz */
    return GPIO_Speed_2MHz;                /* 1.5MHz */
}
static void spi1_init(void){
    GPIO_InitTypeDef g = {0};
    uint32_t guard;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_SPI1,
                           ENABLE);
    if (spi_speed_idx >= SPI_SPEED_COUNT)
        spi_speed_idx = SPI_SPEED_LAST;
    spi_br = spi_br_table[spi_speed_idx];
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* CS# idle is high. ODR resets to 0, and GPIO_Init of an
     * output push-pull publishes ODR immediately, so configuring
     * the pin before SetBits glitches CS low and clocks a false
     * command into the flash.
     * g.GPIO_Mode = GPIO_Mode_Out_PP;
     * g.GPIO_Speed = spi_drive_low ? GPIO_Speed_10MHz
     *                              : GPIO_Speed_50MHz;
     * g.GPIO_Pin = FLASH_CS_PIN;
     * GPIO_Init(FLASH_CS_PORT, &g);
     * GPIO_SetBits(FLASH_CS_PORT, FLASH_CS_PIN);
     */
    GPIO_SetBits(FLASH_CS_PORT, FLASH_CS_PIN);
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = spi_pin_speed(spi_br);
    g.GPIO_Pin = FLASH_CS_PIN;
    GPIO_Init(FLASH_CS_PORT, &g);
    GPIO_SetBits(FLASH_CS_PORT, FLASH_CS_PIN);
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &g);
    g.GPIO_Mode = GPIO_Mode_IPU;
    g.GPIO_Pin = GPIO_Pin_6;
    GPIO_Init(GPIOA, &g);
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* Disabling SPE while BSY is set (or leaving a wedged
     * peripheral in place) drops an in-flight byte and sticks
     * OVR. Drain the shifter, then reset SPI1 through RCC.
     * SPI1->CTLR1 = 0;
     * SPI1->CTLR1 = SPI_CTLR1_MSTR | SPI_CTLR1_SSM | SPI_CTLR1_SSI |
     *               ((uint32_t)spi_br << 3) | SPI_CTLR1_SPE;
     */
    (void)SPI1->DATAR;
    (void)SPI1->STATR;          /* OVR: DATAR then STATR */
    guard = 100000u;
    while ((SPI1->STATR & SPI_STATR_BSY) && --guard) { }
    SPI1->CTLR1 &= (uint16_t)~SPI_CTLR1_SPE;
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_SPI1, ENABLE);
    RCC_APB2PeriphResetCmd(RCC_APB2Periph_SPI1, DISABLE);
    SPI1->CTLR1 = SPI_CTLR1_MSTR | SPI_CTLR1_SSM | SPI_CTLR1_SSI |
                  ((uint32_t)spi_br << 3) | SPI_CTLR1_SPE;
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
static int spi_timeout;
static uint8_t spi1_xfer(uint8_t out){
    uint32_t guard = 100000u;
    while (!(SPI1->STATR & SPI_STATR_TXE) && --guard) { }
    if (!guard) spi_timeout = 1;
    SPI1->DATAR = out;
    guard = 100000u;
    while (!(SPI1->STATR & SPI_STATR_RXNE) && --guard) { }
    if (!guard) spi_timeout = 1;
    return (uint8_t)SPI1->DATAR;
}
static void flash_cs(int active){
    if (active) GPIO_ResetBits(FLASH_CS_PORT, FLASH_CS_PIN);
    else        GPIO_SetBits(FLASH_CS_PORT, FLASH_CS_PIN);
    Delay_Us(2);
}
/* v3.9: recover after a flash op timeout / ID reading
 * FF FF FF (2026-12-18 64MB run: page program timeout,
 * then JEDEC FF = MISO pulled up, chip not driving --
 * busy, browned out, or SPI peripheral wedged). CS high,
 * clear any overrun, reinit SPI1 at the current clock. */
static void spi_recover(void){
    GPIO_SetBits(FLASH_CS_PORT, FLASH_CS_PIN);
    Delay_Ms(1);
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* CH32V307 / STM32F1 clear OVR only when DATAR is read
     * first and STATR second. The old order left OVR set, so
     * the next transfer never raised RXNE and RDID timed out
     * or returned the stuck byte.
     * (void)SPI1->STATR;
     * (void)SPI1->DATAR;
     */
    (void)SPI1->DATAR;
    (void)SPI1->STATR;
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    spi_timeout = 0;
    spi1_init();
    Delay_Ms(1);
}

/* CDC now on USBHS EP5 (single cable); chunk <=512. */
static void cdc_send(const char *s, uint16_t len){
    uint32_t guard = 200u;   /* ~20ms max, then drop */
    while (len && guard--) {
        uint16_t chunk = len > 512u ? 512u : len;
        if (USBHS_CDC_DataUp((uint8_t *)s, chunk) == 0) {
            s += chunk;
            len = (uint16_t)(len - chunk);
        } else Delay_Us(100);
    }
}
static void cdc_puts(const char *s){
    uint16_t n = 0;
    while (s[n]) n++;
    cdc_send(s, n);
}
void msc_cdc_log(const char *s){ cdc_puts(s); }
static void cdc_hex8(uint8_t v){
    static const char hex[] = "0123456789ABCDEF";
    char buf[2] = { hex[v >> 4], hex[v & 0x0Fu] };
    cdc_send(buf, 2);
}

static uint8_t flash_status(void); /* defined below */
static uint8_t flash_rdscur(void);
static int flash_wait_wip_clear(uint32_t timeout_ms);
static int flash_unlock_protection(const uint8_t id[3]);
/* v3.20 continuous-read probe. Defined below flash_read_cmd. */
static int spi_probe(uint8_t start_idx, int attempts, int log_raw,
                     uint8_t id_out[3], uint8_t *status_out);
static uint8_t spi_cap_index(uint8_t cap_mhz);
/* v3.15: chip mode reset. Hardware 2026-12-18 v3.14:
 * 'i' consistently read JEDEC 00 00 14, live re-read
 * sample 02 00 10 -- shifted-looking garbage vs the real
 * C2 20 1A, at every speed. A plain wiring/speed fault
 * gives FF (MISO pulled up) or random bytes; a consistent
 * shifted stream means the chip is answering a different
 * protocol than the one we think we sent: left in QPI
 * mode, 4-byte-address mode, continuous-read (XIP) mode,
 * or deep power-down by a previous run / interrupted
 * transfer, so 0x9F is consumed as address/dummy/mode
 * bits and the reply is offset. Recover with the standard
 * exit sequence, each command in its own CS frame:
 * 0xFF exit QPI, 0xE9 exit 4-byte mode, 0xAB release
 * deep power-down, then 0x66+0x99 software reset (JEDEC
 * reset; Macronix RSTEN/RST). Harmless on a chip already
 * in normal SPI mode. Call at boot before RDID and from
 * 'i' recovery; never mid-programming (reset during an
 * erase/program would abort it). */
static void flash_cmd1(uint8_t cmd){
    flash_cs(1);
    spi1_xfer(cmd);
    flash_cs(0);
    Delay_Us(50);
}
static int flash_chip_reset(void){
    uint8_t st;
    flash_cs(0);            /* ensure CS high, end any frame */
    Delay_Ms(1);
    /* v3.17: never reset a busy chip. Hardware 2026-12-18
     * v3.16: data verify error at 12MHz, recovery sent the
     * reset sequence and the chip then read ID 00 00 00
     * persistently. A reset issued during an erase/program
     * (whose WIP polling may have been fooled by a status
     * glitch reading 00) can abort the operation and leave
     * the part unresponsive. Wait for WIP to clear first
     * (debounced); if still busy after 3s, skip the reset
     * and let the caller keep waiting instead. Status FF
     * is ambiguous (busy vs no chip): proceed, the reset
     * sequence is harmless if nothing is there. */
    st = flash_status();
    if (st != 0xFF && (st & 0x01u) &&
        !flash_wait_wip_clear(3000)) {
        cdc_puts("[SPI] chip reset skipped: still busy, "
                 "status ");
        cdc_hex8(flash_status());
        cdc_puts("\r\n");
        return 0;
    }
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* 0xFF alone is Winbond/GigaDevice's QPI-exit opcode.
     * Macronix MX25L51245G / MX66L51235F exit QPI with
     * RSTQIO 0xF5, and a continuous-read (XIP) session
     * treats the next clocks as mode bits, not a command.
     * Two 0xFF bytes are 16 clocks of 1s: Macronix leaves
     * performance-enhance mode when the mode byte is not
     * 0xAX, and Spansion's continuous read wants those
     * 16 clocks. Repeat the frame so a half-consumed
     * XIP transfer cannot swallow the exit.
     * flash_cmd1(0xFF);
     * flash_cmd1(0xE9);
     * flash_cmd1(0xAB);
     * Delay_Ms(1);
     * flash_cmd1(0x66);
     * flash_cmd1(0x99);
     * Delay_Ms(5);
     */
    {
        int n;
        for (n = 0; n < 2; n++) {
            flash_cs(1);
            spi1_xfer(0xFF);
            spi1_xfer(0xFF);
            flash_cs(0);
            Delay_Us(50);
        }
    }
    flash_cmd1(0xFF);       /* Winbond/GigaDevice exit QPI */
    flash_cmd1(0xF5);       /* Macronix RSTQIO exit QPI */
    flash_cmd1(0xE9);       /* exit 4-byte address mode */
    flash_cmd1(0xAB);       /* release deep power-down */
    Delay_Ms(1);            /* tRES1 after 0xAB */
    flash_cmd1(0x66);       /* reset enable */
    flash_cmd1(0x99);       /* reset */
    /* MX25L51245G / MX66L51235F tRST is ~30us when idle,
     * 12ms when reset falls during program, and up to
     * 100ms during sector/block erase. 5ms returns while
     * the part still ignores RDID (reads 00 or FF). Wait
     * the program-case minimum, then poll the rest of the
     * erase-case window. A stuck MISO makes the poll hit
     * its bound instead of looking instantly idle. */
    Delay_Ms(40);
    (void)flash_wait_wip_clear(80);
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    return 1;
}
/* ---- SPI speed negotiation (v3.3) ---- */
static void spi_read_jedec(uint8_t id[3]){
    flash_cs(1);
    spi1_xfer(0x9F);
    id[0] = spi1_xfer(0xFF);
    id[1] = spi1_xfer(0xFF);
    id[2] = spi1_xfer(0xFF);
    flash_cs(0);
}
static int jedec_manufacturer_plausible(uint8_t m){
    switch (m) {
    case 0x01: /* Spansion/Cypress/Infineon */
    case 0x1C: /* Eon */
    case 0x1F: /* Atmel/Adesto */
    case 0x20: /* Micron/ST */
    case 0x37: /* AMIC */
    case 0x68: /* Boya */
    case 0x85: /* Puya */
    case 0x89: /* Intel */
    case 0x9D: /* ISSI */
    case 0xA1: /* Fudan */
    case 0xBF: /* SST/Microchip */
    case 0xC2: /* Macronix */
    case 0xC8: /* GigaDevice */
    case 0xEF: /* Winbond */
        return 1;
    default:
        return 0;
    }
}
/* Density byte is log2(bytes): 0x14=1MB, 0x15=2MB,
 * 0x16=4MB ... 0x1A=64MB ... 0x1D=512MB. 1MB and 2MB
 * were rejected (floor was 0x16). With the 4MiB FAT
 * margin the mounted volume stays above the FAT16
 * cluster minimum, so those chips are real targets. */
#define JEDEC_DENSITY_MIN 0x14u
#define JEDEC_DENSITY_MAX 0x1Du
static int jedec_density_ok(uint8_t density){
    return density >= JEDEC_DENSITY_MIN &&
           density <= JEDEC_DENSITY_MAX;
}
static int jedec_id_plausible(const uint8_t id[3]){
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* return jedec_manufacturer_plausible(id[0]) &&
     *        id[1] != 0x00 && id[1] != 0xFF &&
     *        id[2] >= 0x16 && id[2] <= 0x1D;
     */
    return jedec_manufacturer_plausible(id[0]) &&
           id[1] != 0x00 && id[1] != 0xFF &&
           jedec_density_ok(id[2]);
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
/* Unknown-manufacturer IDs are accepted only where the
 * caller allows it (6MHz and the slower ID fallbacks),
 * and never for an all-FF/all-00 MISO pattern. */
static int jedec_id_acceptable(const uint8_t id[3],
                               int allow_unknown){
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* return jedec_id_plausible(id) ||
     *        (allow_unknown && id[0] != 0x00 && id[0] != 0xFF &&
     *         id[1] != 0x00 && id[1] != 0xFF &&
     *         id[2] >= 0x16 && id[2] <= 0x1D);
     */
    return jedec_id_plausible(id) ||
           (allow_unknown && id[0] != 0x00 && id[0] != 0xFF &&
            id[1] != 0x00 && id[1] != 0xFF &&
            jedec_density_ok(id[2]));
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
/* Capacity from the JEDEC density byte (0x1A -> 64MB),
 * with the historical fallback/clamp for absent or
 * out-of-range IDs. *fallback reports that the returned
 * capacity is not a clean decode of the ID. */
static uint32_t jedec_capacity_bytes(const uint8_t id[3],
                                     int *fallback){
    *fallback = 0;
    if ((id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF) ||
        (id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00) ||
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* id[2] < 0x16) { */
        id[2] < JEDEC_DENSITY_MIN) {
        /* <1MB still uses the 64MB fallback. 1MB (0x14) and
         * 2MB (0x15) decode to their real size: vol =
         * chip + 4MiB margin stays a legal FAT16. */
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        *fallback = 1;
        return 64u * 1024u * 1024u;
    }
    if (id[2] > 0x1D) {
        *fallback = 1;
        return 512u * 1024u * 1024u;
    }
    return 1u << id[2];
}
/* Read JEDEC ID 8 times at the current clock. Returns 1 if
 * all 8 are identical (first read copied to id_out); the
 * first mismatching sample, if any, goes to bad_out. */
static int spi_jedec_stable8(uint8_t id_out[3],
                             uint8_t bad_out[3]){
    uint8_t first[3];
    int i;
    spi_read_jedec(first);
    if (id_out) memcpy(id_out, first, 3);
    if (bad_out) memcpy(bad_out, first, 3);
    for (i = 1; i < 8; i++) {
        uint8_t id[3];
        Delay_Us(50);
        spi_read_jedec(id);
        if (memcmp(id, first, 3)) {
            if (bad_out) memcpy(bad_out, id, 3);
            return 0;
        }
    }
    return 1;
}
static void spi_set_speed(uint8_t idx){
    if (idx >= SPI_SPEED_COUNT) idx = SPI_SPEED_LAST;
    spi_speed_idx = idx;
    spi_br = spi_br_table[idx];
    spi1_init();
    Delay_Ms(2);
}
static char *spi_mode_append(char *p, const char *s){
    while (*s) *p++ = *s++;
    return p;
}
static char *spi_mode_append_hex8(char *p, uint8_t v){
    static const char hex[] = "0123456789ABCDEF";
    *p++ = hex[v >> 4];
    *p++ = hex[v & 0x0Fu];
    return p;
}
static void spi_mode_update(const char *note){
    char *p = spi_mode_str;
    p = spi_mode_append(p, spi_mhz_table[spi_speed_idx]);
    p = spi_mode_append(p, " ID ");
    p = spi_mode_append_hex8(p, boot_jedec_id[0]);
    *p++ = ' ';
    p = spi_mode_append_hex8(p, boot_jedec_id[1]);
    *p++ = ' ';
    p = spi_mode_append_hex8(p, boot_jedec_id[2]);
    if (note) {
        p = spi_mode_append(p, " (");
        p = spi_mode_append(p, note);
        *p++ = ')';
    }
    *p = 0;
}
static void cdc_puts_jedec(const uint8_t id[3]){
    cdc_hex8(id[0]); cdc_puts(" ");
    cdc_hex8(id[1]); cdc_puts(" ");
    cdc_hex8(id[2]);
}
static void cdc_puts_u32(uint32_t v){
    char buf[11];
    int n = 0;
    if (!v) { cdc_puts("0"); return; }
    while (v) { buf[n++] = (char)('0' + v % 10u); v /= 10u; }
    while (n) cdc_send(&buf[--n], 1);
}
/* Boot negotiation: highest speed whose JEDEC ID reads
 * 8/8 identical and plausible AND whose 4096-byte
 * continuous read matches a 1.5MHz READ4B reference.
 * An unknown-manufacturer ID that is 8/8 stable with a
 * sane capacity byte is accepted only at 6MHz and the
 * slower ID fallbacks. If nothing is stable, remain at
 * 1.5MHz with boot_id_stable=0; capacity fallback in
 * main() then applies and programming will be refused
 * until a stable ID is seen. */
/* cap_mhz: CONFIG.INI spi_speed cap (0=auto). Negotiation
 * starts at the cap and only drops: a forced speed that
 * fails JEDEC or the 4KB burst check falls back, never
 * burns unstable. */
static uint8_t spi_cap_index(uint8_t cap_mhz){
    /* v3.15: auto starts at 24MHz, not 48. 48MHz only
     * when CONFIG.INI asks. */
    if (cap_mhz == 6) return (uint8_t)SPI_SPEED_PROG_FLOOR;
    if (cap_mhz == 12) return 2;
    if (cap_mhz == 48) return 0;
    return 1;
}
static void spi_negotiate_boot(uint8_t cap_mhz){
    uint8_t id[3] = {0xFF, 0xFF, 0xFF};
    uint8_t status = 0xFF;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* uint8_t idx = cap_mhz == 6 ? 3 : cap_mhz == 12 ? 2 :
     *               cap_mhz == 48 ? 0 : 1;
     * for (; idx < 4; idx++) {
     *     JEDEC 8/8 alone accepted the speed. A 3-byte
     *     RDID can pass at 24MHz over Dupont / SOIC clips
     *     while a 4096-byte continuous read bit-errors.
     * }
     * uint8_t idx = cap_mhz == 6 ? (uint8_t)SPI_SPEED_PROG_FLOOR :
     *               cap_mhz == 12 ? 2 :
     *               cap_mhz == 48 ? 0 : 1;
     * for (; idx < SPI_SPEED_COUNT; idx++) {
     *     ... spi_jedec_stable8 && jedec_id_acceptable ->
     *     memcpy(boot_jedec_id); boot_id_stable = 1; return;
     * }
     * boot_id_stable = 0;
     * spi_mode_update("ID unstable/no chip, conservative");
     */
    spi_speed_manual = 0;   /* config / boot owns the ceiling */
    if (!spi_probe(spi_cap_index(cap_mhz), 1, 0, id, &status)) {
        memcpy(boot_jedec_id, id, 3);
        boot_id_stable = 0;
        spi_mode_update("ID unstable/no chip, conservative");
    } else {
        memcpy(boot_jedec_id, id, 3);
        boot_id_stable = 1;
        flash_fast_read = (id[0] == 0xC2);
        spi_mode_update(jedec_id_plausible(id) ?
                        "8/8 stable, burst OK" :
                        "8/8 stable, unknown mfr, floor");
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
/* Called by msc.c before the first erase/program of a run.
 * Re-verify 8/8 JEDEC == boot ID at the current speed; on
 * mismatch drop one speed step and retry, down through
 * 3MHz and 1.5MHz. Returns 0 if even 1.5MHz mismatches.
 * A data-verify drop still stops at 6MHz. */
/* Wait until WIP clears before reading JEDEC: during an
 * erase/program the chip ignores RDID (MISO floats high,
 * ID reads FF FF FF), so an ID check issued while busy
 * looks like a dead chip. Status FF is ambiguous (busy
 * vs not responding); caller recovers and retries. */
/* Status 00 is ambiguous: a healthy idle NOR often reports
 * 0x00, and so does MISO stuck low. Confirm 0x00 with RDID
 * before treating it as idle. FF with WIP set is not idle. */
/* 1 = idle. Status 0x00 is idle only when RDID is a real
 * reply. id_out / why describe a failed 0x00 check so
 * recovery can log the RDID bytes instead of "WIP STUCK". */
static int flash_status_idle_check(uint8_t st, uint8_t id_out[3],
                                   const char **why){
    uint8_t id[3];
    if (why) *why = 0;
    if (st & 0x01u) {
        if (why) *why = (st == 0xFFu) ? "status FF" : "WIP=1";
        return 0;
    }
    if (st != 0x00u) return 1;
    spi_timeout = 0;
    spi_read_jedec(id);
    if (id_out) {
        id_out[0] = id[0];
        id_out[1] = id[1];
        id_out[2] = id[2];
    }
    if (spi_timeout) {
        if (why) *why = "spi_timeout";
        return 0;
    }
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* (st & 0x01) == 0 treated three 0x00 samples as idle,
     * which is exactly MISO stuck low. */
    if (id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00) {
        if (why) *why = "RDID 00 00 00";
        return 0;   /* MISO stuck low */
    }
    if (id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF) {
        if (why) *why = "RDID FF FF FF";
        return 0;   /* status glitch; chip ignored RDID */
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    return 1;
}
static int flash_status_means_idle(uint8_t st){
    return flash_status_idle_check(st, 0, 0);
}
static int flash_wait_wip_clear(uint32_t timeout_ms){
    /* v3.17: require 3 consecutive WIP=0 status reads 1ms
     * apart. v3.18: 0x00 alone is not proof of idle. */
    uint32_t waited = 0;
    int clear_streak = 0;
    for (;;) {
        uint8_t st = flash_status();
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* if ((st & 0x01u) == 0) { */
        if (flash_status_means_idle(st)) {
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
            if (++clear_streak >= 3) return 1;
        } else {
            clear_streak = 0;
        }
        if (waited >= timeout_ms) return 0;
        Delay_Ms(1);
        waited++;
    }
}
int prog_flash_prepare(void){
    for (;;) {
        uint8_t id[3], bad[3];
        int stable = 0, attempt;
        /* v3.9: up to 3 attempts per speed: wait WIP, check
         * 8/8, recover SPI between attempts. A transient
         * FF/busy reading must not refuse the whole run. */
        for (attempt = 0; attempt < 3 && !stable; attempt++) {
            if (attempt) { spi_recover(); Delay_Ms(50); }
            flash_wait_wip_clear(1000);
            stable = spi_jedec_stable8(id, bad);
            if (stable && boot_id_stable &&
                memcmp(id, boot_jedec_id, 3))
                stable = 0;   /* stable but wrong chip/ID */
            if (stable && !boot_id_stable &&
                !jedec_id_plausible(id))
                stable = 0;
        }
        if (stable && boot_id_stable) {
            cdc_puts("[SPI] pre-program ID OK ");
            cdc_puts_jedec(id);
            cdc_puts(" @");
            cdc_puts(spi_mhz_table[spi_speed_idx]);
            cdc_puts(" (8/8)\r\n");
            /* SMCPKG_SUPPORT>>>GrokBuildXXX */
            /* return 1; */
            if (!flash_unlock_protection(id)) {
                cdc_puts("[SPI] protection unlock failed -- "
                         "refusing to program\r\n");
                return 0;
            }
            return 1;
            /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        }
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* if (stable && !boot_id_stable && spi_speed_idx == 3) { */
        if (stable && !boot_id_stable &&
            spi_speed_idx >= SPI_SPEED_PROG_FLOOR) {
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
            /* Chip appeared / settled after an unstable boot:
             * accept only at 6MHz or a slower ID fallback.
             * Note the FAT volume was sized with the boot
             * fallback. */
            memcpy(boot_jedec_id, id, 3);
            boot_id_stable = 1;
            flash_fast_read = (id[0] == 0xC2);
            spi_mode_update("8/8 stable, late ID at floor");
            cdc_puts("[SPI] pre-program ID OK ");
            cdc_puts_jedec(id);
            cdc_puts(" @");
            cdc_puts(spi_mhz_table[spi_speed_idx]);
            cdc_puts(" (8/8, late ID)\r\n");
            /* SMCPKG_SUPPORT>>>GrokBuildXXX */
            /* return 1; */
            if (!flash_unlock_protection(id)) {
                cdc_puts("[SPI] protection unlock failed -- "
                         "refusing to program\r\n");
                return 0;
            }
            return 1;
            /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        }
        cdc_puts("[SPI] pre-program ID unstable @");
        cdc_puts(spi_mhz_table[spi_speed_idx]);
        cdc_puts(": first ");
        cdc_puts_jedec(id);
        cdc_puts(", sample ");
        cdc_puts_jedec(bad);
        cdc_puts(", want ");
        cdc_puts_jedec(boot_jedec_id);
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* if (spi_speed_idx >= 3) { */
        if (spi_speed_idx >= SPI_SPEED_LAST) {
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
            cdc_puts(" -- refusing to program\r\n");
            spi_mode_update("ID mismatch at floor");
            return 0;
        }
        cdc_puts(" -- dropping to ");
        cdc_puts(spi_mhz_table[spi_speed_idx + 1]);
        cdc_puts("\r\n");
        spi_set_speed((uint8_t)(spi_speed_idx + 1));
        if (boot_id_stable)
            spi_mode_update("dropped pre-program");
    }
}
/* v3.13: msc.c detected a data readback error (programmed
 * sector does not read back as written, or two reads of the
 * same sector disagree). JEDEC 8/8 stability at 24MHz does
 * not guarantee data integrity over a 64MB burn on Dupont
 * wiring (2026-12-18: ID stable, CRC mismatch twice), so
 * drop the SPI clock one step for the rest of the run.
 * The next boot / config re-negotiation may raise it again
 * only through the usual 8/8 JEDEC check. */
int prog_flash_speed_drop(void){
    /* Data-verify drops stop at 6MHz. 3MHz/1.5MHz exist so
     * a noisy wire can still read the JEDEC ID; they are not
     * extra burn speeds learned into CONFIG.INI. */
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* if (spi_speed_idx >= 3) return 0; */
    if (spi_speed_idx >= SPI_SPEED_PROG_FLOOR) return 0;
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    cdc_puts("[SPI] data verify error @");
    cdc_puts(spi_mhz_table[spi_speed_idx]);
    cdc_puts(" -- dropping to ");
    cdc_puts(spi_mhz_table[spi_speed_idx + 1]);
    cdc_puts("\r\n");
    spi_set_speed((uint8_t)(spi_speed_idx + 1));
    spi_mode_update("dropped: data verify error");
    /* v3.16: persist this speed as the cap for subsequent
     * runs/boots so the next 64MB drag does not re-hit the
     * same marginal speed. Deferred persist in msc_poll. */
    msc_learn_speed_cap(spi_speed_idx == 1 ? 24 :
                        spi_speed_idx == 2 ? 12 : 6);
    return 1;
}
/* v3.9: called by msc.c after an erase/program/read
 * timeout mid-run. Reinit SPI, wait for the chip to stop
 * being busy (a timed-out erase may still be running;
 * 64KB erase max ~2s), then require 8/8 JEDEC == boot ID
 * (3 attempts). 1 = chip responding, safe to retry the
 * sector; 0 = still dead, caller fails the run. */
int prog_flash_recover(void){
    int stage;
    uint32_t busy_budget = 3000u; /* genuine WIP only; not the
                                   * stuck-00 poll */

    /* v3.17 redesign. Hardware 2026-12-18 v3.16: error at
     * 24MHz -> drop 12MHz -> recovered; error at 12MHz
     * (offset 1048576) -> drop 6MHz -> recovery ID sample
     * 00 00 00 x3, FAILED, and ID stayed 00 00 00 after.
     * v3.16 recovery reset the chip on attempts 2/3 without
     * first proving WIP had cleared (its WIP wait accepted
     * a single status read, and a 00 glitch reads as "not
     * busy"). Resetting mid-erase/program can leave the
     * part unresponsive. New sequence, graceful to 6MHz:
     * 1. Drop straight to the 6MHz floor, reinit SPI.
     * 2. Poll status (logged samples) up to 5s for WIP to
     *    clear, debounced, WITHOUT chip reset.
     * 3. Only once WIP is clear, check JEDEC 8/8; if still
     *    bad, chip reset once and re-check. A second reset
     *    with longer settle is the last resort.
     * If WIP never clears, keep waiting in 5s rounds (max
     * 3) rather than resetting a busy chip. */
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* if (spi_speed_idx < 3) {
     *     spi_set_speed(3);
     * v3.17 then jumped straight to the 6MHz floor:
     * if (spi_speed_idx < SPI_SPEED_PROG_FLOOR) {
     *     spi_set_speed(SPI_SPEED_PROG_FLOOR);
     *     cdc_puts("[SPI] recovery: dropping to 6MHz\r\n");
     *     spi_mode_update("recovery at floor");
     * }
     * and polled 5s x 3 stages. status 00 that failed the
     * idle check (RDID 00/FF or spi_timeout) kept wip_clear
     * at 0, so `if (!wip_clear) continue` skipped
     * flash_chip_reset for every stage: 15s of "WIP STUCK"
     * with WIP clear in the status byte. USBSTOR can bus-
     * reset a copy blocked that long.
     */
    if (spi_speed_idx < SPI_SPEED_PROG_FLOOR) {
        spi_set_speed((uint8_t)(spi_speed_idx + 1u));
        cdc_puts("[SPI] recovery: dropping to ");
        cdc_puts(spi_mhz_table[spi_speed_idx]);
        cdc_puts("\r\n");
        spi_mode_update("recovery dropped one step");
    } else {
        cdc_puts("[SPI] recovery: staying at ");
        cdc_puts(spi_mhz_table[spi_speed_idx]);
        cdc_puts("\r\n");
        spi_mode_update("recovery in place");
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    spi_recover();
    for (stage = 0; stage < 3; stage++) {
        uint8_t id[3], bad[3], st = 0xFF, rdid[3];
        const char *why = 0;
        uint32_t waited = 0;
        int clear_streak = 0, wip_clear = 0, genuine_busy = 0;
        rdid[0] = rdid[1] = rdid[2] = 0;
        for (;;) {
            st = flash_status();
            /* Genuine WIP is bit0 set and the byte not FF.
             * FF is MISO high / no chip. 00 with a bad RDID
             * is a stuck bus, not a busy erase. */
            genuine_busy = (st != 0xFFu) && ((st & 0x01u) != 0);
            if (flash_status_idle_check(st, rdid, &why)) {
                why = 0;
                if (++clear_streak >= 3) { wip_clear = 1; break; }
            } else {
                clear_streak = 0;
                if (!genuine_busy) break;
            }
            if (waited >= 2000u || busy_budget < 10u) break;
            if (genuine_busy && waited && (waited % 500u) == 0) {
                cdc_puts("[SPI] recovery: waiting WIP, "
                         "status ");
                cdc_hex8(st);
                cdc_puts(" @");
                cdc_puts(spi_mhz_table[spi_speed_idx]);
                cdc_puts("\r\n");
            }
            Delay_Ms(10);
            waited += 10u;
            busy_budget -= 10u;
        }
        cdc_puts("[SPI] recovery stage ");
        cdc_puts_u32((uint32_t)stage + 1);
        cdc_puts(": status ");
        cdc_hex8(st);
        if (wip_clear) cdc_puts(" WIP clear");
        else if (genuine_busy) cdc_puts(" WIP=1");
        else cdc_puts(" bus stuck");
        cdc_puts(" after ");
        cdc_puts_u32(waited);
        cdc_puts("ms @");
        cdc_puts(spi_mhz_table[spi_speed_idx]);
        if (!wip_clear && !genuine_busy && st == 0x00u) {
            cdc_puts(", RDID ");
            cdc_puts_jedec(rdid);
            cdc_puts(" (");
            cdc_puts(why ? why : "not idle");
            cdc_puts(")");
        } else if (!wip_clear && !genuine_busy && why) {
            cdc_puts(" (");
            cdc_puts(why);
            cdc_puts(")");
        }
        cdc_puts("\r\n");
        if (genuine_busy && !wip_clear)
            continue;   /* never reset a chip reporting WIP */
        if (!wip_clear) {
            cdc_puts("[SPI] recovery: bus not busy, reset now\r\n");
            spi_recover();
            if (!flash_chip_reset()) spi_recover();
            Delay_Ms(20);
        }
        if (spi_jedec_stable8(id, bad) &&
            (!boot_id_stable || !memcmp(id, boot_jedec_id, 3))) {
            cdc_puts("[SPI] recovered, ID ");
            cdc_puts_jedec(id);
            cdc_puts(" @");
            cdc_puts(spi_mhz_table[spi_speed_idx]);
            cdc_puts("\r\n");
            spi_mode_update("recovered");
            return 1;
        }
        cdc_puts("[SPI] recovery stage ");
        cdc_puts_u32((uint32_t)stage + 1);
        cdc_puts(" ID sample ");
        cdc_puts_jedec(bad);
        cdc_puts(" status ");
        cdc_hex8(flash_status());
        cdc_puts(" @");
        cdc_puts(spi_mhz_table[spi_speed_idx]);
        cdc_puts("\r\n");
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* if (stage < 2) {
         * A stuck bus already reset above. Resetting again
         * on that path doubled the stall, and the old
         * condition ran even when WIP was not proven clear.
         */
        if (wip_clear && stage < 2) {
            /* WIP proven clear above: reset is safe now. */
            flash_chip_reset();
            Delay_Ms(stage == 0 ? 100u : 300u);
            spi_recover();
        }
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    }
    cdc_puts("[SPI] recovery FAILED, ID still unstable "
             "(last status ");
    cdc_hex8(flash_status());
    cdc_puts(")\r\n");
    spi_mode_update("ID mismatch at floor");
    return 0;
}

/* v3.11: CDC 'm' live JEDEC re-read. Boot negotiation can
 * end at FF FF FF (chip still powering up, busy, or swapped
 * after boot) while 'i' later reads a perfectly good ID;
 * 'm' used to keep showing that stale boot cache forever.
 * Re-read now (wait WIP, up to 3 attempts with SPI recover
 * between, 8/8 stable + plausible required) and adopt a
 * valid ID into the boot cache, SPI mode string and MSC
 * cached ID/capacity. A failed re-read keeps the previous
 * cache untouched. The mounted volume geometry is not
 * resized (msc_update_jedec reports the mismatch). */
static void spi_refresh_jedec_for_status(void){
    uint8_t old_id[3], id[3] = {0xFF, 0xFF, 0xFF};
    uint8_t bad[3] = {0xFF, 0xFF, 0xFF};
    int attempt;
    memcpy(old_id, boot_jedec_id, 3);
    for (attempt = 0; attempt < 3; attempt++) {
        uint8_t st;
        if (attempt == 1) { spi_recover(); Delay_Ms(50); }
        if (attempt == 2) flash_chip_reset();
        st = flash_status();
        /* WIP set (status FF included: busy, protection bits,
         * or no chip) -- wait a bounded time, then still try
         * RDID; the 8/8 plausibility check decides. A dead
         * chip costs ~0.3s per attempt on this diagnostic
         * command, a busy erase usually clears in time. */
        if (st & 0x01u) flash_wait_wip_clear(300);
        if (!spi_jedec_stable8(id, bad)) continue;
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* if (!jedec_id_acceptable(id, spi_speed_idx == 3)) { */
        if (!jedec_id_acceptable(id,
                spi_speed_idx >= SPI_SPEED_PROG_FLOOR)) {
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
            memcpy(bad, id, 3);
            continue;
        }
        {
            int fallback, adopted;
            int changed = memcmp(old_id, id, 3) ||
                          !boot_id_stable;
            uint32_t capacity =
                jedec_capacity_bytes(id, &fallback);
            adopted = msc_update_jedec(id, capacity, fallback);
            if (adopted < 0) {
                cdc_puts("[SPI] live JEDEC ");
                cdc_puts_jedec(id);
                cdc_puts(" not adopted while programming; "
                         "press m again when idle\r\n");
                return;
            }
            memcpy(boot_jedec_id, id, 3);
            boot_id_stable = 1;
            flash_fast_read = (id[0] == 0xC2);
            spi_mode_update(changed ? "8/8 stable, live re-read"
                                    : "8/8 stable");
            if (changed) {
                cdc_puts("[SPI] live JEDEC ");
                cdc_puts_jedec(id);
                cdc_puts(" adopted (was ");
                cdc_puts_jedec(old_id);
                cdc_puts("), chip ");
                cdc_puts_u32(capacity >> 20);
                cdc_puts("MB");
                if (!adopted)
                    cdc_puts("; volume sized at boot, "
                             "replug to resize");
                cdc_puts("\r\n");
            }
            return;
        }
    }
    cdc_puts("[SPI] live JEDEC re-read failed (sample ");
    cdc_puts_jedec(bad);
    cdc_puts("), keeping cached ");
    cdc_puts_jedec(old_id);
    cdc_puts("\r\n");
}

static void flash_read_cmd(uint32_t addr);
/* v3.15: 'i' must never just print FF FF FF at whatever
 * speed boot negotiation happened to leave behind (user
 * report 2026-12-18: v3.14 'i' read no ID at all while
 * v3.11/v3.12 read C2 20 1A; the 'i' path itself was
 * unchanged, so the bus state/speed it inherited was the
 * suspect). Try the current speed first; on an implausible
 * ID, wait WIP, recover SPI, drop one speed step and retry
 * down through 6/3/1.5MHz, logging the raw bytes when a
 * step fails. A stable acceptable ID at any speed —
 * including the speed already in use — is adopted: boot
 * cache, fast-read flag, mode string, and msc_update_jedec()
 * so 'm' and the programming bounds see the same chip. */
static void cmd_jedec_id(void){
    uint8_t id[3] = {0xFF, 0xFF, 0xFF};
    uint8_t status = 0xFF;
    uint8_t start;
    int ok;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* uint8_t bad[3] = {0xFF, 0xFF, 0xFF};
     * uint8_t idx = spi_speed_idx;
     * int ok = 0;
     * for (;;) {
     *     JEDEC 8/8 only. Pressing i after boot (or after s)
     *     could keep, or climb back to, 24MHz on a 3-byte
     *     RDID that a 4096-byte read cannot survive.
     *     for (attempt = 0; attempt < 3 && !ok; attempt++)
     *         stable = spi_jedec_stable8; ok = acceptable;
     *     if (ok || idx >= SPI_SPEED_LAST) break;
     *     idx++; spi_set_speed(idx);
     * }
     */
    /* `s` pins the ceiling at the speed it just selected,
     * so i (and then T) cannot climb back to 24MHz.
     * Without that pin, i still will not go faster than
     * the active speed or the CONFIG cap: boot already
     * picked the fastest burst-stable clock, and a later
     * data-verify drop must stick. The probe can only
     * step down. */
    if (spi_speed_manual) {
        start = spi_speed_idx;
    } else {
        uint8_t cap_idx = spi_cap_index(msc_config_effective_cap());
        start = spi_speed_idx > cap_idx ? spi_speed_idx : cap_idx;
    }
    ok = spi_probe(start, 3, 1, id, &status);
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    if (ok) {
        int fallback = 0, adopted;
        uint32_t capacity = jedec_capacity_bytes(id, &fallback);
        adopted = msc_update_jedec(id, capacity, fallback);
        if (adopted < 0) {
            cdc_puts("[SPI] ID ");
            cdc_puts_jedec(id);
            cdc_puts(" @");
            cdc_puts(spi_mhz_table[spi_speed_idx]);
            cdc_puts(" stable, not synced while programming\r\n");
        } else {
            /* SMCPKG_SUPPORT>>>GrokBuildXXX */
            /* if (idx != orig_idx) {
             *     memcpy(boot_jedec_id, id, 3);
             *     boot_id_stable = 1;
             *     flash_fast_read = (id[0] == 0xC2);
             *     spi_mode_update("8/8 stable, i fallback");
             * }
             */
            memcpy(boot_jedec_id, id, 3);
            boot_id_stable = 1;
            flash_fast_read = (id[0] == 0xC2);
            spi_mode_update(jedec_id_plausible(id) ?
                            "8/8 stable, i" :
                            "8/8 stable, unknown mfr, i");
            cdc_puts("[SPI] ID OK at ");
            cdc_puts(spi_mhz_table[spi_speed_idx]);
            cdc_puts(", 8/8 synced, burst OK");
            if (!adopted)
                cdc_puts("; volume sized at boot, replug to resize");
            cdc_puts("\r\n");
            /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        }
        status = flash_status();
    }
    cdc_puts("JEDEC ID: ");
    cdc_hex8(id[0]); cdc_puts(" ");
    cdc_hex8(id[1]); cdc_puts(" ");
    cdc_hex8(id[2]);
    cdc_puts("  Status: ");
    cdc_hex8(status);
    cdc_puts("  @");
    cdc_puts(spi_mhz_table[spi_speed_idx]);
    cdc_puts("\r\n");
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    if (id[0] == 0xC2) {
        uint8_t scur = flash_rdscur();
        cdc_puts("RDSCUR: ");
        cdc_hex8(scur);
        cdc_puts((scur & 0x80u) ? " WPSEL=1\r\n" : " WPSEL=0\r\n");
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    if (!ok && id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF)
        cdc_puts("FF FF FF at all speeds = no chip responding: check CS/SCK/MISO/MOSI, VCC 3.3V, WP#/HOLD# high, replug.\r\n");
    else if (!ok && id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00)
        cdc_puts("00 00 00 = MISO stuck low: check MISO wiring / shorts.\r\n");
}
static void cmd_read16(void){
    uint8_t i, data[16];
    flash_read_cmd(0);
    for (i = 0; i < 16; i++) data[i] = spi1_xfer(0xFF);
    flash_cs(0);
    cdc_puts("00000000: ");
    for (i = 0; i < 16; i++) {
        cdc_hex8(data[i]);
        cdc_puts(i == 15 ? "\r\n" : " ");
    }
}


/* ---- erase/write/verify test (t = warn, T = run) ---- */
#define TEST_ADDR 0x3FFF000u   /* last 4KB sector of 64MB chip */
static uint8_t test_armed = 0;
static uint8_t red_state = 0;
static void red_toggle(void){
    red_state ^= 1;
    if (red_state) GPIO_SetBits(LED_RED_PORT, LED_RED_PIN);
    else           GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
}
void msc_led_toggle(void){ red_toggle(); }
static void flash_cmd_addr(uint8_t cmd, uint32_t addr){
    flash_cs(1);
    spi1_xfer(cmd);
    spi1_xfer((uint8_t)(addr >> 24));
    spi1_xfer((uint8_t)(addr >> 16));
    spi1_xfer((uint8_t)(addr >> 8));
    spi1_xfer((uint8_t)addr);
}
/* Start a read: FASTREAD4B 0x0C + 8 dummy cycles when the
 * chip is Macronix (JEDEC C2, datasheet-supported), else
 * plain READ4B 0x13. Dual-output DREAD4B 0x3C exists on
 * this chip but CH32V307 SPI1 is single-line: dual would
 * need GPIO bit-bang (~10MHz clock x2 lines = ~2.4MB/s),
 * slower than 48MHz hardware SPI single-line (~6MB/s), so
 * fast-read single-line is the faster no-rewire option. */
static void flash_read_cmd(uint32_t addr){
    if (flash_fast_read) {
        flash_cmd_addr(0x0C, addr);   /* FASTREAD4B */
        spi1_xfer(0xFF);              /* dummy byte */
    } else {
        flash_cmd_addr(0x13, addr);   /* READ4B */
    }
}
static uint8_t flash_status(void){
    uint8_t st;
    flash_cs(1);
    spi1_xfer(0x05);
    st = spi1_xfer(0xFF);
    flash_cs(0);
    return st;
}
static uint8_t flash_rdscur(void){
    uint8_t v;
    flash_cs(1);
    spi1_xfer(0x2B);   /* RDSCUR */
    v = spi1_xfer(0xFF);
    flash_cs(0);
    return v;
}
/* BP0..BP3 sit in status bits 2..5 on Macronix and on
 * the usual NOR layout. WEL is bit 1. WPSEL is security
 * bit 7 (Macronix individual block lock, OTP). */
#define FLASH_SR_BP_MASK 0x3Cu
#define FLASH_SCUR_WPSEL 0x80u
static int flash_wren(void){
    int attempt;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_cs(1);
     * spi1_xfer(0x06);
     * flash_cs(0);
     * red_toggle();
     * No WEL check: SE4B/PP4B were issued even when the
     * chip ignored 0x06, and the test reported "erase done".
     */
    for (attempt = 0; attempt < 3; attempt++) {
        uint8_t st;
        flash_cs(1);
        spi1_xfer(0x06);
        flash_cs(0);
        red_toggle();
        st = flash_status();
        if (st & 0x02u) return 1;
        Delay_Us(50);
    }
    cdc_puts("[SPI] WEL failed to latch, status ");
    cdc_hex8(flash_status());
    cdc_puts("\r\n");
    return 0;
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
}
static int flash_unlock_protection(const uint8_t id[3]){
    uint8_t st = flash_status();
    cdc_puts("[SPI] protection status ");
    cdc_hex8(st);
    cdc_puts("\r\n");
    if (st != 0xFFu && (st & FLASH_SR_BP_MASK)) {
        uint8_t want = (uint8_t)(st & (uint8_t)~FLASH_SR_BP_MASK);
        uint8_t after;
        cdc_puts("[SPI] BP set, WRSR ");
        cdc_hex8(st);
        cdc_puts(" -> ");
        cdc_hex8(want);
        cdc_puts("\r\n");
        if (!flash_wren()) return 0;
        flash_cs(1);
        spi1_xfer(0x01);   /* WRSR */
        spi1_xfer(want);
        flash_cs(0);
        if (!flash_wait_wip_clear(500)) {
            cdc_puts("[SPI] WRSR WIP timeout, status ");
            cdc_hex8(flash_status());
            cdc_puts("\r\n");
            return 0;
        }
        after = flash_status();
        cdc_puts("[SPI] status after WRSR ");
        cdc_hex8(after);
        cdc_puts("\r\n");
        if (after & FLASH_SR_BP_MASK) {
            cdc_puts("[SPI] BP still set after WRSR\r\n");
            return 0;
        }
    }
    if (id && id[0] == 0xC2) {
        uint8_t scur = flash_rdscur();
        cdc_puts("[SPI] RDSCUR ");
        cdc_hex8(scur);
        cdc_puts((scur & FLASH_SCUR_WPSEL) ? " WPSEL=1\r\n"
                                           : " WPSEL=0\r\n");
        /* 0xFF is MISO high, not WPSEL. WPSEL stays set
         * (OTP); GBULK clears the power-up dynamic locks
         * that leave RDSR at 0x00 while every block is
         * locked. */
        if (scur != 0xFFu && (scur & FLASH_SCUR_WPSEL)) {
            cdc_puts("[SPI] individual block lock, "
                     "WREN+GBULK\r\n");
            if (!flash_wren()) return 0;
            flash_cmd1(0x98);   /* GBULK */
            if (!flash_wait_wip_clear(1000)) {
                cdc_puts("[SPI] GBULK WIP timeout, status ");
                cdc_hex8(flash_status());
                cdc_puts("\r\n");
                return 0;
            }
            cdc_puts("[SPI] GBULK done, status ");
            cdc_hex8(flash_status());
            cdc_puts(" RDSCUR ");
            cdc_hex8(flash_rdscur());
            cdc_puts("\r\n");
        }
    }
    return 1;
}
/* Poll WIP until clear. Page program typ 0.25ms: polling
 * every 1ms (v2) added ~0.5ms/page average = ~2min over a
 * 64MB image. Poll every ~20us instead. */
static int flash_wait_ready_us(uint32_t timeout_us){
    /* v3.17: 3 consecutive WIP=0 reads, 50us apart (see
     * flash_wait_wip_clear). One 00 glitch must not end an
     * erase/program wait early. */
    int clear_streak = 0;
    while (timeout_us >= 50u) {
        if ((flash_status() & 0x01u) == 0) {
            if (++clear_streak >= 3) return 1;
        } else {
            clear_streak = 0;
        }
        Delay_Us(50);
        timeout_us -= 50u;
    }
    return clear_streak >= 3;
}
static int flash_wait_ready(uint32_t timeout_ms){
    return flash_wait_ready_us(timeout_ms * 1000u);
}
static uint8_t pattern_byte(uint32_t addr, int invert){
    uint8_t v = (uint8_t)(addr ^ (addr >> 8) ^ 0xA5u);
    return invert ? (uint8_t)~v : v;
}
/* IEEE CRC32, one byte. Streaming so a 4KB check needs
 * no data buffer (RAM stays inside the 64KB link). */
static uint32_t crc32_feed(uint32_t crc, uint8_t data){
    int bit;
    crc ^= data;
    for (bit = 0; bit < 8; bit++) {
        if (crc & 1u)
            crc = (crc >> 1) ^ 0xEDB88320u;
        else
            crc >>= 1;
    }
    return crc;
}
/* Stream `len` bytes at `addr` into a CRC32. fast=0 forces
 * READ4B (0x13). fast=1 uses the active opcode (FASTREAD4B
 * on Macronix). Returns 0 on an SPI flag timeout. */
static int spi_read_crc(uint32_t addr, uint32_t len, int fast,
                        uint32_t *out){
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t n;
    uint8_t saved = flash_fast_read;
    spi_timeout = 0;
    if (!fast) flash_fast_read = 0;
    flash_read_cmd(addr);
    flash_fast_read = saved;
    for (n = 0; n < len; n++) {
        uint8_t b = spi1_xfer(0xFF);
        if (spi_timeout) break;
        crc = crc32_feed(crc, b);
    }
    flash_cs(0);
    if (spi_timeout) {
        spi_recover();
        return 0;
    }
    *out = crc ^ 0xFFFFFFFFu;
    return 1;
}
/* 4096 bytes at address 0, 1.5MHz, plain READ4B. Restores
 * the caller's speed and fast-read flag. ~25ms. */
static int spi_ref_crc32(uint32_t *out){
    uint8_t saved_idx = spi_speed_idx;
    uint8_t saved_fast = flash_fast_read;
    int ok;
    spi_set_speed(SPI_SPEED_LAST);
    ok = spi_read_crc(0, 4096, 0, out);
    flash_fast_read = saved_fast;
    spi_set_speed(saved_idx);
    return ok;
}
/* Two consecutive active-mode reads must match each other
 * and the 1.5MHz READ4B reference. */
static int spi_burst_pair_ok(uint32_t ref){
    uint32_t a, b;
    if (!spi_read_crc(0, 4096, 1, &a)) return 0;
    if (!spi_read_crc(0, 4096, 1, &b)) return 0;
    if (spi_timeout) return 0;
    return a == b && a == ref;
}
static void spi_log_burst_unstable(uint8_t idx){
    cdc_puts("[SPI] ");
    cdc_puts(spi_mhz_table[idx]);
    if (idx < SPI_SPEED_LAST)
        cdc_puts(" burst read unstable, stepping down\r\n");
    else
        cdc_puts(" burst read unstable\r\n");
}
/* v3.20: JEDEC 8/8 plus a 4KB continuous-read CRC against
 * the 1.5MHz READ4B reference. Walks from start_idx toward
 * 1.5MHz. attempts is the RDID tries per speed (1 at boot,
 * 3 for `i`, with recover/reset). log_raw prints the `i`
 * raw line when a speed's RDID never settles. Does not
 * commit boot_jedec_id / boot_id_stable; the caller does
 * that only when it accepts the chip. On success the bus
 * is left at the winning speed. Returns 1 on a clean
 * speed, 0 if even 1.5MHz fails. */
static int spi_probe(uint8_t start_idx, int attempts, int log_raw,
                     uint8_t id_out[3], uint8_t *status_out){
    uint8_t idx = start_idx;
    uint8_t saved_fast = flash_fast_read;
    uint8_t id[3] = {0xFF, 0xFF, 0xFF};
    uint8_t status = 0xFF;
    int have_ref = 0;
    uint32_t ref = 0;
    if (attempts < 1) attempts = 1;
    if (idx >= SPI_SPEED_COUNT) idx = SPI_SPEED_LAST;
    for (;;) {
        uint8_t bad[3] = {0xFF, 0xFF, 0xFF};
        int jedec_ok = 0;
        int attempt;
        spi_set_speed(idx);
        for (attempt = 0; attempt < attempts && !jedec_ok; attempt++) {
            int stable;
            if (attempts > 1 && attempt == 1) {
                spi_recover();
                Delay_Ms(20);
            }
            if (attempts > 1 && attempt == 2)
                flash_chip_reset();
            status = flash_status();
            if (attempts > 1) {
                if (status & 0x01u) flash_wait_wip_clear(300);
            } else if (status != 0xFF && (status & 0x01u)) {
                flash_wait_wip_clear(100);
            }
            stable = spi_jedec_stable8(id, bad);
            jedec_ok = stable &&
                jedec_id_acceptable(id,
                                    idx >= SPI_SPEED_PROG_FLOOR);
            if (!jedec_ok && log_raw && attempt == attempts - 1) {
                cdc_puts("[SPI] i raw @");
                cdc_puts(spi_mhz_table[idx]);
                cdc_puts(": ");
                cdc_puts_jedec(id);
                if (memcmp(id, bad, 3)) {
                    cdc_puts(" sample ");
                    cdc_puts_jedec(bad);
                }
                cdc_puts(" status ");
                cdc_hex8(status);
                cdc_puts("\r\n");
            }
        }
        if (jedec_ok) {
            int burst_ok = 1;
            /* Candidate reads use FASTREAD4B on Macronix.
             * The reference stays plain READ4B at 1.5MHz. */
            flash_fast_read = (id[0] == 0xC2);
            if (!have_ref) {
                if (!spi_ref_crc32(&ref)) burst_ok = 0;
                else have_ref = 1;
            }
            if (burst_ok && !spi_burst_pair_ok(ref)) burst_ok = 0;
            if (!burst_ok) {
                spi_log_burst_unstable(idx);
                jedec_ok = 0;
            }
        }
        if (id_out) memcpy(id_out, id, 3);
        if (status_out) *status_out = status;
        flash_fast_read = saved_fast;
        if (jedec_ok) return 1;
        if (idx >= SPI_SPEED_LAST) return 0;
        idx++;
    }
}
/* `s`/`S`: step 24 -> 12 -> 6 -> 3 -> 1.5 -> 24 and stay
 * there. 48MHz is CONFIG.INI-only. Burst FAIL does not
 * step down; T then runs at this speed. */
static uint8_t spi_speed_next(uint8_t idx){
    if (idx >= 1u && idx < SPI_SPEED_LAST)
        return (uint8_t)(idx + 1u);
    return 1u;
}
static void cmd_spi_speed(void){
    uint8_t next = spi_speed_next(spi_speed_idx);
    uint8_t id[3] = {0xFF, 0xFF, 0xFF};
    uint8_t bad[3] = {0xFF, 0xFF, 0xFF};
    uint8_t status;
    uint32_t ref = 0;
    int burst_ok = 0;
    spi_set_speed(next);
    spi_speed_manual = 1;
    spi_mode_update("manual");
    status = flash_status();
    if (status != 0xFF && (status & 0x01u)) {
        flash_wait_wip_clear(300);
        status = flash_status();
    }
    (void)spi_jedec_stable8(id, bad);
    cdc_puts("[SPI] speed ");
    cdc_puts(spi_mhz_table[spi_speed_idx]);
    cdc_puts(" (manual)\r\n");
    cdc_puts("JEDEC ID: ");
    cdc_hex8(id[0]); cdc_puts(" ");
    cdc_hex8(id[1]); cdc_puts(" ");
    cdc_hex8(id[2]);
    if (memcmp(id, bad, 3)) {
        cdc_puts(" sample ");
        cdc_puts_jedec(bad);
    }
    cdc_puts("  Status: ");
    cdc_hex8(status);
    cdc_puts("  @");
    cdc_puts(spi_mhz_table[spi_speed_idx]);
    cdc_puts("\r\n");
    if (spi_ref_crc32(&ref) && spi_burst_pair_ok(ref))
        burst_ok = 1;
    cdc_puts(burst_ok ? "[SPI] 4KB burst read OK\r\n"
                      : "[SPI] 4KB burst read FAIL\r\n");
}
/* Read len bytes at addr, compare to pattern (or 0xFF if erased=1).
 * Returns -1 on match, else first mismatch offset. */
static int verify_region(uint32_t addr, uint32_t len, int invert,
                         int erased){
    uint32_t i;
    flash_read_cmd(addr);
    for (i = 0; i < len; i++) {
        uint8_t got = spi1_xfer(0xFF);
        uint8_t want = erased ? 0xFFu
                              : pattern_byte(addr + i, invert);
        if (got != want) {
            uint8_t saved_idx = spi_speed_idx;
            uint8_t saved_fast = flash_fast_read;
            uint8_t slow[4];
            uint32_t nread, k;
            int slow_ok = 1;
            flash_cs(0);
            /* SMCPKG_SUPPORT>>>GrokBuildXXX */
            /* cdc_puts("  mismatch @+0x");
             * cdc_hex8((uint8_t)(i >> 8)); cdc_hex8((uint8_t)i);
             * cdc_puts(" got "); cdc_hex8(got);
             * cdc_puts(" want "); cdc_hex8(want);
             * cdc_puts("\r\n");
             * return (int)i;
             * A single high-speed byte cannot tell a wiring
             * glitch (FF->F8 / 00) from a sector that really
             * did not erase. Re-read 4 bytes at 1.5MHz READ4B.
             */
            spi_set_speed(SPI_SPEED_LAST);
            flash_fast_read = 0;
            nread = len - i;
            if (nread > 4u) nread = 4u;
            spi_timeout = 0;
            flash_read_cmd(addr + i);
            for (k = 0; k < nread; k++) {
                slow[k] = spi1_xfer(0xFF);
                if (spi_timeout) slow_ok = 0;
            }
            flash_cs(0);
            if (spi_timeout) spi_recover();
            flash_fast_read = saved_fast;
            spi_set_speed(saved_idx);
            cdc_puts("  mismatch @+0x");
            cdc_hex8((uint8_t)(i >> 8)); cdc_hex8((uint8_t)i);
            cdc_puts(" got "); cdc_hex8(got);
            cdc_puts(" want "); cdc_hex8(want);
            if (!slow_ok) {
                cdc_puts(" @1.5MHz re-read timeout");
            } else {
                cdc_puts(" @1.5MHz");
                for (k = 0; k < nread; k++) {
                    cdc_puts(" ");
                    cdc_hex8(slow[k]);
                }
                if (slow[0] == want)
                    cdc_puts(" (1.5MHz matches want: high-speed read glitch)");
                else
                    cdc_puts(" (1.5MHz still mismatches: flash content)");
            }
            cdc_puts("\r\n");
            /* SMCPKG_SUPPORT<<<GrokBuildYYY */
            return (int)i;
        }
    }
    flash_cs(0);
    red_toggle();
    return -1;
}
static int program_page(uint32_t addr, int invert){
    uint32_t i;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_wren(); */
    if (!flash_wren()) {
        cdc_puts("FAIL: WEL not set before PP4B\r\n");
        return 0;
    }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    flash_cmd_addr(0x12, addr);   /* PP4B */
    for (i = 0; i < 256; i++)
        spi1_xfer(pattern_byte(addr + i, invert));
    flash_cs(0);
    red_toggle();
    return 1;
}
static void cmd_test_run(void){
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* cdc_puts("TEST start: sector 0x3FFF000 (last 4KB of 64MB)\r\n"); */
    cdc_puts("TEST start: sector 0x3FFF000 (last 4KB of 64MB) @");
    cdc_puts(spi_mhz_table[spi_speed_idx]);
    cdc_puts("\r\n");
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_wren();
     * cdc_puts("1) WREN + SE4B erase...\r\n");
     * flash_cmd_addr(0x21, TEST_ADDR);
     * flash_cs(0);
     * red_toggle();
     * No Delay_Ms(10) and no WEL check: a protected sector
     * never set WIP, the wait returned immediately, and
     * verify reported "sector not erased" (got 00).
     */
    if (!flash_unlock_protection(boot_jedec_id)) {
        cdc_puts("FAIL: flash protection unlock\r\n");
        return;
    }
    if (!flash_wren()) {
        cdc_puts("FAIL: WEL not set before SE4B\r\n");
        return;
    }
    cdc_puts("1) WREN + SE4B erase...\r\n");
    cdc_puts("[SPI] status before SE4B ");
    cdc_hex8(flash_status());
    cdc_puts("\r\n");
    flash_cmd_addr(0x21, TEST_ADDR);  /* SE4B */
    flash_cs(0);
    red_toggle();
    Delay_Ms(10);   /* same minimum as prog_flash_erase4k */
    cdc_puts("[SPI] status after SE4B+10ms ");
    cdc_hex8(flash_status());
    cdc_puts("\r\n");
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    if (!flash_wait_ready(2000)) {
        cdc_puts("FAIL: erase WIP timeout (2s)\r\n");
        return;
    }
    cdc_puts("2) erase done, verify all FF (4KB)...\r\n");
    if (verify_region(TEST_ADDR, 4096, 0, 1) >= 0) {
        cdc_puts("FAIL: sector not erased\r\n");
        return;
    }
    cdc_puts("3) erased OK, program page0 pattern...\r\n");
    if (!program_page(TEST_ADDR, 0)) return;
    if (!flash_wait_ready(1000)) {
        cdc_puts("FAIL: program WIP timeout (1s)\r\n");
        return;
    }
    cdc_puts("4) verify page0...\r\n");
    if (verify_region(TEST_ADDR, 256, 0, 0) >= 0) {
        cdc_puts("FAIL: page0 verify\r\n");
        return;
    }
    cdc_puts("5) page0 OK, program page1 inverted @+0x100...\r\n");
    if (!program_page(TEST_ADDR + 0x100u, 1)) return;
    if (!flash_wait_ready(1000)) {
        cdc_puts("FAIL: program WIP timeout (1s)\r\n");
        return;
    }
    cdc_puts("6) verify page1...\r\n");
    if (verify_region(TEST_ADDR + 0x100u, 256, 1, 0) >= 0) {
        cdc_puts("FAIL: page1 verify\r\n");
        return;
    }
    cdc_puts("PASS: erase + program x2 + verify OK\r\n");
}
static void cmd_test(char c){
    if (c == 't') {
        test_armed = 1;
        cdc_puts("WARNING: test ERASES sector 0x3FFF000 "
                 "(last 4KB of 64MB chip) and writes patterns.\r\n"
                 "Press T (capital) to run, any other key cancels.\r\n");
    } else {  /* 'T' */
        if (!test_armed) {
            cdc_puts("Press t first to arm the test.\r\n");
            return;
        }
        test_armed = 0;
        cmd_test_run();
    }
}

/* ---- MSC streaming programmer flash callbacks ---- */
static int led_result = -1;   /* -1 none, 1 PASS, 0 FAIL */
void msc_led_result(int pass){ led_result = pass; }
int prog_flash_erase4k(uint32_t addr){
    int ok;
    spi_timeout = 0;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_wren(); */
    if (!flash_wren()) { spi_recover(); return 0; }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    flash_cmd_addr(0x21, addr);       /* SE4B */
    flash_cs(0);
    Delay_Ms(10);   /* v3.17: sector erase cannot finish
                     * faster; do not trust early status */
    ok = flash_wait_ready(2000) && !spi_timeout;
    if (!ok) spi_recover();   /* v3.9: unwedge SPI/CS */
    return ok;
}
int prog_flash_erase64k(uint32_t addr){
    int ok;
    spi_timeout = 0;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_wren(); */
    if (!flash_wren()) { spi_recover(); return 0; }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    flash_cmd_addr(0xDC, addr);       /* BE4B 64KB */
    flash_cs(0);
    Delay_Ms(100);  /* v3.17: 64KB erase typ 0.28s; a WIP
                     * clear before this is a status glitch */
    ok = flash_wait_ready(3000) && !spi_timeout; /* typ 0.28s */
    if (!ok) spi_recover();
    return ok;
}
int prog_flash_program(uint32_t addr, const uint8_t *buf,
                       uint32_t len){
    uint32_t i;
    int ok;
    spi_timeout = 0;
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* flash_wren(); */
    if (!flash_wren()) { spi_recover(); return 0; }
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    flash_cmd_addr(0x12, addr);       /* PP4B */
    for (i = 0; i < len; i++) spi1_xfer(buf[i]);
    flash_cs(0);
    Delay_Us(100);  /* v3.17: page program min busy time */
    /* typ 0.25ms, max a few ms; 500ms only trips when the
     * chip stops responding (status FF / WIP stuck). */
    ok = flash_wait_ready(500) && !spi_timeout;
    if (!ok) spi_recover();
    return ok;
}
int prog_flash_read(uint32_t addr, uint8_t *buf, uint32_t len){
    uint32_t i;
    spi_timeout = 0;
    flash_read_cmd(addr);
    for (i = 0; i < len; i++) buf[i] = spi1_xfer(0xFF);
    flash_cs(0);
    if (spi_timeout) spi_recover();
    return !spi_timeout;   /* 0 = SPI flag timeout */
}

/* ---- v3.7 CONFIG.INI persistence ----
 * Board 24C64 EEPROM pins are not documented in the pinmap,
 * so settings live in the MCU flash last 4KB page
 * (0x3F000; Link.ld FLASH length cut to 252K to reserve
 * it). One erase+program per actual change only (wear:
 * config edits are rare; ~10k cycles). Bad magic/checksum
 * -> defaults, never brick. */
/* v3.17: FPEC erase/program must use the 0x08000000 flash
 * alias. The 0x0003F000 shadow address reads back fine but
 * stores/erase targeting it do not reliably trigger the
 * FPEC (2026-12-18: learned cap persist FAILED on
 * hardware; persist had never been hardware-verified).
 * cfg_load reads through the same alias for consistency. */
#define CFG_PAGE_ADDR 0x0803F000u
#define CFG_MAGIC     0x31474643u   /* "CFG1" LE */
struct cfg_record { uint32_t magic; uint8_t verify;
                    uint8_t spi_speed; uint8_t drive_low;
                    uint8_t learned_cap;
                    uint32_t offset; uint32_t check; };
static uint32_t cfg_checksum(const struct cfg_record *r){
    return r->magic ^ r->offset ^ ((uint32_t)r->verify << 8) ^
           ((uint32_t)r->spi_speed << 16) ^
           ((uint32_t)r->drive_low << 24) ^
           ((uint32_t)r->learned_cap << 4) ^ 0xA5A5A5A5u;
}
/* Pre-v3.16 records have reserved=0xFFFF where drive_low/
 * learned_cap now sit and a checksum without those fields;
 * accept them with new-field defaults instead of wiping
 * the user's verify/spi_speed/offset on upgrade. */
static uint32_t cfg_checksum_legacy(const struct cfg_record *r){
    return r->magic ^ r->offset ^ ((uint32_t)r->verify << 8) ^
           ((uint32_t)r->spi_speed << 16) ^ 0xA5A5A5A5u;
}
static int cfg_speed_valid(uint8_t v){
    return v == 0 || v == 6 || v == 12 || v == 24 || v == 48;
}
static void cfg_load(struct msc_config *cfg){
    const struct cfg_record *r =
        (const struct cfg_record *)CFG_PAGE_ADDR;
    cfg->verify = 1; cfg->spi_speed = 0; cfg->drive_low = 1;
    cfg->learned_cap = 0; cfg->offset = 0;
    if (r->magic == CFG_MAGIC && r->verify <= 1 &&
        cfg_speed_valid(r->spi_speed) && !(r->offset & 4095u) &&
        r->check == cfg_checksum(r) &&
        r->drive_low <= 1 && cfg_speed_valid(r->learned_cap)) {
        cfg->verify = r->verify;
        cfg->spi_speed = r->spi_speed;
        cfg->drive_low = r->drive_low;
        cfg->learned_cap = r->learned_cap;
        cfg->offset = r->offset;
    } else if (r->magic == CFG_MAGIC && r->verify <= 1 &&
               cfg_speed_valid(r->spi_speed) &&
               !(r->offset & 4095u) &&
               r->drive_low == 0xFF && r->learned_cap == 0xFF &&
               r->check == cfg_checksum_legacy(r)) {
        cfg->verify = r->verify;
        cfg->spi_speed = r->spi_speed;
        cfg->offset = r->offset;
    }
}
static int flash_fpec_wait(void){
    uint32_t guard = 2000000u;
    while ((FLASH->STATR & FLASH_STATR_BSY) && --guard) { }
    return guard != 0;
}
/* Returns 1 ok, or a negative reason code (logged by
 * msc.c): -1 unlock failed (LOCK still set), -2 erase
 * timeout, -3 erase WRPRTERR, -4 program timeout,
 * -5 program WRPRTERR, -6 readback mismatch. */
int cfg_persist(const struct msc_config *cfg){
    struct cfg_record rec;
    const uint16_t *src;
    volatile uint16_t *dst;
    uint32_t i;
    int err = 0;
    rec.magic = CFG_MAGIC;
    rec.verify = cfg->verify;
    rec.spi_speed = cfg->spi_speed;
    rec.drive_low = cfg->drive_low;
    rec.learned_cap = cfg->learned_cap;
    rec.offset = cfg->offset;
    rec.check = cfg_checksum(&rec);
    if (!memcmp((const void *)CFG_PAGE_ADDR, &rec, sizeof(rec)))
        return 1;   /* unchanged: no erase (wear) */
    __disable_irq();
    FLASH->KEYR = FLASH_KEYR_KEY1;
    FLASH->KEYR = FLASH_KEYR_KEY2;
    if (FLASH->CTLR & FLASH_CTLR_LOCK) err = -1;
    if (!err && !flash_fpec_wait()) err = -2;
    /* Clear stale EOP/WRPRTERR (write-1-to-clear) so an
     * error from an earlier attempt cannot fail this one
     * or mask a real error below. */
    FLASH->STATR = FLASH_STATR_EOP | FLASH_STATR_WRPRTERR;
    if (!err) {   /* erase 4KB sector */
        FLASH->CTLR |= FLASH_CTLR_PER;
        FLASH->ADDR = CFG_PAGE_ADDR;
        FLASH->CTLR |= FLASH_CTLR_STRT;
        if (!flash_fpec_wait()) err = -2;
        else if (FLASH->STATR & FLASH_STATR_WRPRTERR) err = -3;
        FLASH->CTLR &= ~FLASH_CTLR_PER;
        FLASH->STATR = FLASH_STATR_EOP | FLASH_STATR_WRPRTERR;
    }
    if (!err) {   /* program halfwords */
        FLASH->CTLR |= FLASH_CTLR_PG;
        src = (const uint16_t *)&rec;
        dst = (volatile uint16_t *)CFG_PAGE_ADDR;
        for (i = 0; i < sizeof(rec) / 2; i++) {
            dst[i] = src[i];
            if (!flash_fpec_wait()) { err = -4; break; }
            if (FLASH->STATR & FLASH_STATR_WRPRTERR) {
                err = -5; break;
            }
            FLASH->STATR = FLASH_STATR_EOP;
        }
        FLASH->CTLR &= ~FLASH_CTLR_PG;
    }
    FLASH->CTLR |= FLASH_CTLR_LOCK;
    __enable_irq();
    if (!err && memcmp((const void *)CFG_PAGE_ADDR, &rec,
                       sizeof(rec)))
        err = -6;
    return err ? err : 1;
}

void cfg_apply_drive(uint8_t drive_low){
    spi_drive_low = drive_low;
    spi1_init();   /* re-apply GPIO slew; CS idles high */
    cdc_puts("[SPI] drive=");
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* cdc_puts(drive_low ? "low (10MHz slew)" : "high (50MHz slew)"); */
    cdc_puts(drive_low ? "low (slew follows SCK)" : "high (50MHz slew)");
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
    cdc_puts("\r\n");
}
void cfg_apply_spi_speed(uint8_t cap_mhz){
    spi_negotiate_boot(cap_mhz);
    flash_fast_read = (boot_jedec_id[0] == 0xC2);
    cdc_puts("[SPI] "); cdc_puts(spi_mode_str);
    cdc_puts(" (config cap applied)\r\n");
}

static const char banner[] =
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* "\r\nCH32V307 v3.19 SPEED single-cable: CDC + MSC drive "
     * "both on this HS port. Drag Flash.rom/Flash.bin "
     * "to FLASH PROG, eject to verify. "
     * "i=JEDEC, r=read 16B, m=status, f=finalize, c=config, "
     * "C=reset config, t/T=test, ?=help.\r\n";
     */
    "\r\nCH32V307 v3.20 SPEED single-cable: CDC + MSC drive "
    "both on this HS port. Drag Flash.rom/Flash.bin "
    "to FLASH PROG, eject to verify. "
    "i=JEDEC, r=read 16B, s=SPI speed, m=status, f=finalize, c=config, "
    "C=reset config, t/T=test, ?=help.\r\n";
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */
static const char prompt[] =
    /* "ready: i/r/m/f/c/t/? >\r\n"; */
    "ready: i/r/s/m/f/c/t/? >\r\n";
static const char help[] =
    /* SMCPKG_SUPPORT>>>GrokBuildXXX */
    /* "i=JEDEC ID+status, r=read 16B @0 (READ4B), m=MSC status, "
     * "t=arm test (warn), T=run erase+write+verify @0x3FFF000, "
     * "f=finalize+CRC verify, c=show CONFIG.INI settings, "
     * "C=reset config defaults, other keys echo. Drag Flash.rom "
     * "to stream-program, eject to verify.\r\n";
     */
    "i=JEDEC ID+status (burst-checked), s=step SPI speed "
    "(24/12/6/3/1.5), r=read 16B @0, m=MSC status, "
    "t=arm test (warn), T=run erase+write+verify @0x3FFF000 "
    "at the active speed, "
    "f=finalize+CRC verify, c=show CONFIG.INI settings, "
    "C=reset config defaults, other keys echo. Drag Flash.rom "
    "to stream-program, eject to verify.\r\n";
    /* SMCPKG_SUPPORT<<<GrokBuildYYY */

int main(void){
    uint32_t tick = 0, prompt_ms = 0;
    uint8_t blue = 0, red = 0, banner_sent = 0, seen_rx = 0;
    SystemCoreClockUpdate();
    systick_init();
    led_init();
    spi1_init();
    {
        /* Size the virtual FAT16 volume from JEDEC capacity
         * byte (0x1A -> 2^26 = 64MB). Fallback 64MB if the
         * ID looks absent/implausible; clamp above 512MB
         * (FAT16 cluster/FAT-RAM limits of v1). */
        uint8_t id[3];
        uint32_t capacity;
        int fallback = 0;
        struct msc_config boot_cfg;
        int retry;
        /* v3.11: give the flash its power-up time (tPUW and
         * supply ramp through Dupont wiring) before the
         * first RDID; 10ms proved too short on hardware --
         * boot negotiation ended FF FF FF while 'i' seconds
         * later read the ID fine. */
        Delay_Ms(100);
        /* SMCPKG_SUPPORT>>>GrokBuildXXX */
        /* spi_set_speed(3); */ /* reset used to run at 6MHz */
        spi_set_speed(SPI_SPEED_LAST); /* reset at 1.5MHz */
        /* SMCPKG_SUPPORT<<<GrokBuildYYY */
        flash_chip_reset();     /* exit QPI/4B/XIP/DPD modes */
        cfg_load(&boot_cfg);
        msc_config_init(&boot_cfg);
        spi_drive_low = boot_cfg.drive_low;
        spi1_init();
        /* v3.3: negotiate 48/24/12/6MHz, 8/8 identical and
         * plausible JEDEC ID required (see spi_negotiate_boot).
         * id[] for volume sizing is the negotiated boot ID.
         * v3.11: if no speed was stable, retry the whole
         * negotiation a few times with settling delays
         * (chip still powering up / busy from a previous
         * erase when the MCU reset). Worst case adds well
         * under a second before USB enumeration. */
        spi_negotiate_boot(msc_config_effective_cap());
        for (retry = 0; !boot_id_stable && retry < 3; retry++) {
            Delay_Ms(100);
            spi_recover();
            spi_negotiate_boot(msc_config_effective_cap());
        }
        memcpy(id, boot_jedec_id, 3);
        capacity = jedec_capacity_bytes(id, &fallback);
        if (!boot_id_stable) fallback = 1;
        flash_fast_read = (id[0] == 0xC2); /* Macronix FASTREAD4B */
        msc_init(capacity, id, fallback);
    }
    /* Single cable: USBHS composite CDC+MSC only.
     * USBFS port unused (fallback = v2.3 hex on FS port). */
    USBHS_RCC_Init();
    USBHS_Device_Init();
    for(;;){
        msc_poll();
        /* RX: blue toggles per packet (diag11 pattern), echo every
         * char, then run command for i/r/? */
        if (cdc_rx_tail != cdc_rx_head && USBHS_DevConfig) {
            uint8_t epoch = cdc_rx_epoch;
            uint8_t len = cdc_rx_len[cdc_rx_tail];
            uint8_t i;
            seen_rx = 1;
            blue ^= 1;
            if (blue) GPIO_SetBits(LED_BLUE_PORT, LED_BLUE_PIN);
            else      GPIO_ResetBits(LED_BLUE_PORT, LED_BLUE_PIN);
            for (i = 0; i < len; i++) {
                char c = (char)cdc_rx_buf[cdc_rx_tail][i];
                if (c == '\r' || c == '\n') continue;
                cdc_send(&c, 1);
                cdc_puts("\r\n");
                if (c == 't' || c == 'T') {
                    red_toggle();
                    cmd_test(c);
                }
                else if (c == 'i' || c == 'I' || c == 'r' || c == 'R') {
                    test_armed = 0;
                    red ^= 1;
                    if (red) GPIO_SetBits(LED_RED_PORT, LED_RED_PIN);
                    else     GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
                    if (c == 'i' || c == 'I') cmd_jedec_id();
                    else                      cmd_read16();
                }
                else if (c == 'm' || c == 'M') {
                    test_armed = 0;
                    cdc_puts(USBHS_DevConfig ?
                        (USBHS_SpeedHigh ?
                         "[HS] configured, HIGH speed\r\n" :
                         "[HS] configured, full speed\r\n") :
                        "[HS] not configured\r\n");
                    /* v3.11: live re-read first so [SPI] and
                     * [MSC] JEDEC lines never show a stale
                     * boot-time FF after the chip settled or
                     * was swapped. */
                    spi_refresh_jedec_for_status();
                    cdc_puts("[SPI] "); cdc_puts(spi_mode_str);
                    cdc_puts("\r\n");
                    msc_print_status();
                }
                else if (c == 's' || c == 'S') {
                    test_armed = 0;
                    cmd_spi_speed();
                }
                else if (c == 'c') {
                    test_armed = 0;
                    msc_config_print();
                }
                else if (c == 'C') {
                    test_armed = 0;
                    msc_config_reset();
                }
                else if (c == 'f' || c == 'F') {
                    test_armed = 0;
                    msc_finalize();
                }
                else if (c == '?') { test_armed = 0; cdc_puts(help); }
                else test_armed = 0;
            }
            /* v3.6: if a bus reset/SET_CONFIGURATION reset
             * head/tail to 0 while this entry was being
             * processed (cdc_send waits, cmd_test), do not
             * advance tail past the reset state: that would
             * replay stale ring entries as fresh commands. */
            if (epoch == cdc_rx_epoch)
                cdc_rx_tail = (uint8_t)((cdc_rx_tail + 1) &
                                        (CDC_ECHO_PACKETS - 1));
            usbhs_cdc_rx_pump(); /* feed held EP4 remainder */
        }
        delay_reg(24000u);            /* ~1ms tick @96MHz */
        if (++tick >= 500) {          /* ~0.5s */
            tick = 0;
            if (USBHS_DevConfig) {
                if (led_result == 0) {   /* FAIL: red blink */
                    red ^= 1;
                    if (red) GPIO_SetBits(LED_RED_PORT, LED_RED_PIN);
                    else GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
                } else if (led_result == 1) { /* PASS: blue solid */
                    GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
                    blue = 1;
                    GPIO_SetBits(LED_BLUE_PORT, LED_BLUE_PIN);
                }
                if (!banner_sent) {
                    /* Chunked via cdc_puts, no DTR dependency */
                    cdc_puts(banner);
                    cdc_puts("[SPI] ");
                    cdc_puts(spi_mode_str);
                    cdc_puts(flash_fast_read ?
                        ", FASTREAD4B on\r\n" :
                        ", READ4B (non-Macronix)\r\n");
                    banner_sent = 1;
                }
                if (cdc_rx_tail == cdc_rx_head && blue == 0) {
                    /* keep blue solid when idle-configured; RX
                     * toggle above may have turned it off */
                    blue = 1;
                    GPIO_SetBits(LED_BLUE_PORT, LED_BLUE_PIN);
                }
            } else {
                banner_sent = 0;
                GPIO_ResetBits(LED_BLUE_PORT, LED_BLUE_PIN);
                blue = 0;
                red ^= 1;
                if (red) GPIO_SetBits(LED_RED_PORT, LED_RED_PIN);
                else     GPIO_ResetBits(LED_RED_PORT, LED_RED_PIN);
            }
        }
        /* Prompt every ~5s until first RX */
        if (USBHS_DevConfig && banner_sent && !seen_rx) {
            if (++prompt_ms >= 5000) {
                prompt_ms = 0;
                cdc_puts(prompt);
            }
        } else {
            prompt_ms = 0;
        }
    }
}
