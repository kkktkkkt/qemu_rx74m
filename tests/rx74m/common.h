/*
 * RX74M Protect Zone test firmware: common part
 *
 * Root runs the tests. enter() starts a snippet in another world; it returns
 * at the next event which arrives in Root, described by "ev".
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>

#define UNUSED  __attribute__((unused))

#define R8(a)   (*(volatile uint8_t *)(uintptr_t)(a))
#define R16(a)  (*(volatile uint16_t *)(uintptr_t)(a))
#define R32(a)  (*(volatile uint32_t *)(uintptr_t)(a))

#define SCI12       0x87458C00
#define PRCR_S      0x870193FA
#define SCKDIVCR    0x87019020
#define RSTSR1      0x870190C0
#define PRTZCR      0x87018620
#define ICU0SAR0    0x870180A0
#define ICUSARB     0x87018044
#define SRAMSABAR0  0x87018400
#define SRAMSABAR1  0x87018404
#define PSARE       0x87804010
#define PSARF       0x87804040
#define IR(n)       (0x87006000 + (n))
#define IER(n)      (0x87006200 + (n) / 8)
#define IPR(n)      (0x87006300 + (n))
#define SWINTR      0x870062E0
#define FIR         0x870062F0
#define NMISR       0x87006580
#define NMIER       0x87006584
#define NMICLR      0x87006588
#define SLIR144     0x87006920
#define PIR0        0x87006800
#define CMT0        0x87826000
#define CMTW0       0x87826100
#define GPT0        0x8742C000
#define WDT         0x87802600
#define IWDT        0x87802200
#define BUSERR_OA   0x8701E810
#define SAU         0x81000400
#define MBWERRSTAT  0x8701EB00
#define MBWERRCLR   0x8701EB08

#define PSW_I       0x00010000
#define PSW_U       0x00020000
#define PSW_PM      0x00100000
#define PSW_IPL(n)  ((uint32_t)(n) << 24)

enum { ROOT, SECURE, NONSECURE };
enum {
    EV_SECURE = 2, EV_WNMI = 6, EV_PRIV = 20, EV_ACCESS = 21, EV_UNDEF = 23,
    EV_FPU = 25, EV_NMI = 30, EV_WINT = 32, EV_TRCALL = 40, EV_IRQ = 64,
};

struct ctx {
    uint32_t world, pc, psw, isp, usp;
};

struct event {
    uint32_t n, r[16], pc, psw;
    uint32_t cur_psw, wid, ivc, isp;
};

struct world_rec {
    uint32_t psw, pc, saved_psw, isp, wid, ivc;
};

extern void enter(const struct ctx *c);
extern char root_extb[], root_wintb[], root_trctb[], root_intb[];
extern char s_handler[], s_loop[], s_trcall[], s_int[], s_undef[];
extern char s_fetch_ns[];
extern char ns_handler[], ns_loop[], ns_trcall[], ns_read_s[], ns_call_s[];
extern char ns_undef[], ns_ipl[], ns_int[], ns_int_reg[], ns_regs[];
extern char fast_handler[], ns_push[], s_ok[];
extern char ns_wait[], ns_priv[], ns_bad_stack[], ns_ok[];

uint32_t main_sp;
volatile struct event ev;
volatile uint32_t fast_count, boot_magic, passed, failed;
uint32_t s_vectors[256];

#define NSDATA __attribute__((section(".nsdata")))
NSDATA volatile struct world_rec world_rec;
NSDATA uint32_t ns_vectors[256];
NSDATA uint32_t ns_exc_vectors[32];
NSDATA volatile uint32_t ns_buf[16];

#define ISP_S   0x82038000u
#define ISP_NS  0x02060000u
#define USP_ANY 0x02070000u

#define GET_CR(cr) \
    ({ uint32_t v_; __asm__ volatile("mvfc " #cr ", %0" : "=r"(v_)); v_; })
#define SET_CR(cr, v) \
    __asm__ volatile("mvtc %0, " #cr : : "r"((uint32_t)(v)))
#define TR_GET(cr) \
    ({ uint32_t v_; __asm__ volatile("trmvfc " #cr ", %0" : "=r"(v_)); v_; })
#define TR_SET(cr, v) \
    __asm__ volatile("trmvtc %0, " #cr : : "r"((uint32_t)(v)))

static UNUSED void putch(char c)
{
    while (!(R32(SCI12 + 0x48) & (1u << 29))) {
    }
    R8(SCI12 + 4) = c;
}

/* xxCKCR: stop the clock (SREQ, SRDY), change the source, start it again */
static UNUSED void select_clock(uint32_t ckcr, uint8_t source)
{
    R8(ckcr) |= 0x40;
    while (!(R8(ckcr) & 0x80)) {
    }
    R8(ckcr) = 0x40 | source;
    R8(ckcr) = source;
    while (R8(ckcr) & 0x80) {
    }
}

/*
 * What the tests need on the EK-RX74M, and on QEMU. The CPU and PCLKx stay
 * at 8 MHz from the MOCO, which may be wrong by 10 %. SCICLK is the 24 MHz
 * crystal, so that the bit rate is exact: 24 MHz / 8 / 3 = 1 Mbps
 */
static UNUSED void init(void)
{
    R16(PRCR_S) = 0xa513;
    R32(0x87803004) &= ~(1u << 31 | 1);             /* MSTPCRB: RSCI0, 12 */
    R32(0x87803010) &= ~(1u << 31);                 /* MSTPCRE: GPT */
    R32(0x87803014) &= ~0xf000;                     /* MSTPCRF: CMT, CMTW */
    if (R8(0x87019032)) {                           /* MOSCCR */
        R8(0x870190a2) = 9;                         /* MOSCWTCR */
        R8(0x87019032) = 0;
    }
    while (!(R8(0x8701903c) & 8)) {                 /* OSCSF.MOSCSF */
    }
    select_clock(0x87019055, 3);

    R8(0x87c00d14) = 0;                             /* PWPR_S */
    R8(0x87c00d14) = 0x40;
    R32(0x87c00878) = 0x0a010000;                   /* P114: TXD012 */
    R32(0x87c0087c) = 0x0a010000;                   /* P115: RXD012 */

    R32(SCI12 + 0x08) = 0;
    R32(SCI12 + 0x14) = 1 << 15 | 1 << 12 | 2 << 8; /* 8 bits, LSB first */
    R32(SCI12 + 0x10) = 2 << 8 | 1 << 4 | 1 << 5 | 4;
    R32(SCI12 + 0x0c) = 3 << 4;                     /* TXD is high if TE = 0 */
    R32(SCI12 + 0x08) = 0x10;
}

static UNUSED void puts_(const char *s)
{
    while (*s) {
        putch(*s++);
    }
}

static UNUSED void puthex(uint32_t v)
{
    for (int i = 28; i >= 0; i -= 4) {
        putch("0123456789abcdef"[(v >> i) & 15]);
    }
}

static UNUSED void check(const char *name, uint32_t got, uint32_t want)
{
    if (got == want) {
        passed++;
        return;
    }
    failed++;
    puts_("FAIL ");
    puts_(name);
    puts_(": got ");
    puthex(got);
    puts_(" want ");
    puthex(want);
    puts_("\n");
}

static UNUSED void flush(void)
{
    while (!(R32(SCI12 + 0x48) & (1u << 30))) {
    }
}

static UNUSED __attribute__((noreturn)) void done(void)
{
    puts_("DONE pass=");
    puthex(passed);
    puts_(" fail=");
    puthex(failed);
    puts_("\n");
    for (;;) {
    }
}

static UNUSED void range(const char *name, uint32_t got, uint32_t min, uint32_t max)
{
    check(name, got >= min && got <= max ? min : got, min);
}

void root_event(uint32_t n, uint32_t *frame)
{
    ev.n = n;
    for (int i = 0; i < 15; i++) {
        ev.r[i + 1] = frame[i];
    }
    ev.pc = frame[16];
    ev.psw = frame[17];
    ev.isp = (uint32_t)&frame[16];
    ev.cur_psw = GET_CR(psw);
    ev.wid = GET_CR(wid);
    ev.ivc = GET_CR(ivc);
}

static UNUSED void run(uint32_t world, const char *pc, uint32_t psw)
{
    struct ctx c = {
        world, (uint32_t)pc, psw,
        world == SECURE ? ISP_S : ISP_NS, USP_ANY,
    };

    ev.n = 0xffffffff;
    world_rec = (struct world_rec){ };
    enter(&c);
    SET_CR(psw, 0);
}

/* The control registers of another world */
static UNUSED void select_world(uint32_t world)
{
    SET_CR(wid, world << 8);
}

/* The IPR register of a vector (manual table 15.6) */
static UNUSED int vec_ipr(int vec)
{
    return vec >= 16 && vec <= 18 ? vec - 16 :
           vec == 26 ? 8 : vec >= 27 && vec < 32 ? vec - 24 : vec;
}

static UNUSED void irq_setup(int vec, int ipr, int world)
{
    volatile uint32_t *sar = &R32(ICU0SAR0 + vec / 32 * 4);

    /* Configure it as a Secure interrupt, then give it away. */
    *sar &= ~(1u << (vec % 32));
    R8(IR(vec)) = 0;
    R8(IPR(vec_ipr(vec))) = ipr;
    R8(IER(vec)) |= 1 << (vec % 8);
    if (world == NONSECURE) {
        *sar |= 1u << (vec % 32);
    }
}

static UNUSED void irq_disable(int vec)
{
    R32(ICU0SAR0 + vec / 32 * 4) &= ~(1u << (vec % 32));
    R8(IER(vec)) &= ~(1 << (vec % 8));
    R8(IR(vec)) = 0;
}

static UNUSED void putdec(uint32_t v)
{
    if (v >= 10) {
        putdec(v / 10);
    }
    putch('0' + v % 10);
}

static UNUSED void set_vectors(uint32_t s, uint32_t ns)
{
    for (int i = 0; i < 256; i++) {
        s_vectors[i] = s;
        ns_vectors[i] = ns;
    }
}

static UNUSED void setup(void)
{
    R32(SRAMSABAR0) = 0x40000;
    R32(SRAMSABAR1) = 0;
    R32(PRTZCR) = 1;
    check("SRAMSABAR0", R32(SRAMSABAR0), 0x40000);
    SET_CR(extb, root_extb);
    SET_CR(intb, root_intb);
    TR_SET(trctb, root_trctb);
    TR_SET(wintb, root_wintb);
    set_vectors((uint32_t)s_handler, (uint32_t)ns_handler);
    for (int i = 0; i < 32; i++) {
        ns_exc_vectors[i] = (uint32_t)ns_handler;
    }
    select_world(SECURE);
    TR_SET(intb, s_vectors);
    TR_SET(extb, s_vectors);
    select_world(NONSECURE);
    TR_SET(intb, ns_vectors);
    TR_SET(extb, ns_exc_vectors);
    select_world(ROOT);
    R32(SAU) = 1;
    R32(SAU) = 0;
    check("AAS.NS stays set", R32(SAU), 1);
}

static UNUSED void request_irq(int vec, int world)
{
    uint32_t alias = world == NONSECURE ? 0x80000000 : 0;

    switch (vec) {
    case 26:
        R8(SWINTR + 1 - alias) = 1;
        break;
    case 27:
        R8(SWINTR - alias) = 1;
        break;
    case 28:
        R16(CMT0 + 2) = 0x40;
        R16(CMT0 + 6) = 99;
        R16(CMT0) = 1;
        break;
    case 30:
        R16(CMTW0 + 4) = 1 << 3;
        R16(CMTW0 + 8) = 0x8000;
        R32(CMTW0 + 0x10) = 0;
        R32(CMTW0 + 0x14) = 99;
        R16(CMTW0) = 1;
        break;
    case 144:
        R32(0x8742BF10) = 1;
        R32(GPT0) = 0xa500;
        R32(GPT0 + 0x64) = 799;
        R32(GPT0 + 0x38) = 0x40;
        R32(GPT0 + 0x30) = 1;
        R32(GPT0 + 0x2c) = 1;
        break;
    }
}

static UNUSED void stop_timers(void)
{
    R16(CMT0) = 0;
    R16(CMTW0) = 0;
    R32(GPT0) = 0xa500;
    R32(GPT0 + 0x2c) = 0;
    R32(0x8742BF10) = 0;
}
