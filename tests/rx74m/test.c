/*
 * RX74M Protect Zone test firmware
 *
 * Root runs the tests. enter() starts a snippet of start.S in another world;
 * it returns at the next event which arrives in Root, described by "ev".
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <stdint.h>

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

static void putch(char c)
{
    while (!(R32(SCI12 + 0x48) & (1u << 29))) {
    }
    R8(SCI12 + 4) = c;
}

static void puts_(const char *s)
{
    while (*s) {
        putch(*s++);
    }
}

static void puthex(uint32_t v)
{
    for (int i = 28; i >= 0; i -= 4) {
        putch("0123456789abcdef"[(v >> i) & 15]);
    }
}

static void check(const char *name, uint32_t got, uint32_t want)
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

static void range(const char *name, uint32_t got, uint32_t min, uint32_t max)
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

static void run(uint32_t world, const char *pc, uint32_t psw)
{
    struct ctx c = {
        world, (uint32_t)pc, psw,
        world == SECURE ? ISP_S : ISP_NS, USP_ANY,
    };

    ev.n = 0xffffffff;
    enter(&c);
    SET_CR(psw, 0);
}

/* The control registers of another world */
static void select_world(uint32_t world)
{
    SET_CR(wid, world << 8);
}

static void irq_setup(int vec, int ipr, int world)
{
    volatile uint32_t *sar = &R32(ICU0SAR0 + vec / 32 * 4);

    /* Configure it as a Secure interrupt, then give it away. */
    *sar &= ~(1u << (vec % 32));
    R8(IR(vec)) = 0;
    R8(IPR(vec == 26 ? 8 : vec >= 27 && vec < 32 ? vec - 24 : vec)) = ipr;
    R8(IER(vec)) |= 1 << (vec % 8);
    if (world == NONSECURE) {
        *sar |= 1u << (vec % 32);
    }
}

static void irq_disable(int vec)
{
    R32(ICU0SAR0 + vec / 32 * 4) &= ~(1u << (vec % 32));
    R8(IER(vec)) &= ~(1 << (vec % 8));
    R8(IR(vec)) = 0;
}

static void test_reset_values(void)
{
    check("WID", GET_CR(wid), 0);
    check("WPRI", GET_CR(wpri), 0);
    check("IVC", GET_CR(ivc), 0);
    check("EXTB_TR", GET_CR(extb), 0xffffff80);
    check("FPSW", GET_CR(fpsw), 0x100);
    check("TRCTB", TR_GET(trctb), 0x80000000);
    check("WINTB", TR_GET(wintb), 0x80000000);
    select_world(SECURE);
    check("EXTB_S", TR_GET(extb), 0xffffff80);
    select_world(NONSECURE);
    check("EXTB_NS", TR_GET(extb), 0x7fffff80);
    TR_SET(bpsw, 0xffffffff);
    check("BPSW_NS b28", TR_GET(bpsw) >> 28 & 1, 0);
    select_world(ROOT);
    SET_CR(wid, 0x80030301);
    check("WID: BWID = 3 is refused", GET_CR(wid), 0);
}

static void set_vectors(uint32_t s, uint32_t ns)
{
    for (int i = 0; i < 256; i++) {
        s_vectors[i] = s;
        ns_vectors[i] = ns;
    }
}

static void setup(void)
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

/* Flat mode (PRTZC = 0): the fast interrupt, while another one waits */
static void test_fast_interrupt(void)
{
    fast_count = 0;
    SET_CR(fintv, fast_handler);
    irq_setup(26, 1, SECURE);
    irq_setup(27, 1, SECURE);
    R16(FIR) = 0x8000 | 27;
    R8(SWINTR + 1) = 1;
    R8(SWINTR) = 1;
    SET_CR(psw, PSW_I | PSW_IPL(15));
    __asm__ volatile("nop\n\tnop");
    check("fast interrupt", fast_count, 1);
    check("... IR27", R8(IR(27)), 0);
    check("... IR26 still waits", R8(IR(26)), 1);
    check("... RTFI restores PSW", GET_CR(psw) & 0x1f010000,
          PSW_I | PSW_IPL(15));
    SET_CR(psw, 0);
    R16(FIR) = 0;
    irq_disable(26);
    irq_disable(27);
}

static void test_trcall(void)
{
    run(NONSECURE, ns_trcall, PSW_I | PSW_IPL(3) | 3);
    check("TRCALL vector", ev.n, EV_TRCALL + 1);
    check("TRCALL WID", ev.wid, 0x80000200);        /* BWI = I, BWID = NS */
    check("TRCALL saved PC", ev.pc, (uint32_t)ns_trcall + 4);
    check("TRCALL saved PSW", ev.psw, PSW_I | PSW_IPL(3) | 3);
    check("TRCALL PSW", ev.cur_psw & 0x1f130000, PSW_IPL(3));
    check("TRCALL ISP_TR", ev.isp, main_sp - 8);
    check("R1 survives", ev.r[1], 0x11111111);
    check("R15 survives", ev.r[15], 0xffffffff);

    run(SECURE, s_trcall, 0);
    check("TRCALL from Secure", ev.wid, 0x00000100);

    run(NONSECURE, ns_priv, PSW_PM | PSW_U);
    check("TRCALL in user mode", ev.n, EV_TRCALL + 2);
    check("... privileged instruction", world_rec.pc, (uint32_t)ns_priv);
    check("... saved PSW", world_rec.saved_psw, PSW_PM | PSW_U);
    check("... handler stack", world_rec.isp, ISP_NS - 16);
}

static void test_isolation(void)
{
    R32(SAU + 8) = 1;
    run(NONSECURE, ns_read_s, 0);
    check("NS data access to S", ev.n, EV_SECURE);
    check("... SESTS", R32(SAU + 4), 2);
    check("... SEA", R32(SAU + 12), 0x82000000);
    check("... IPL is kept", ev.cur_psw >> 24, 0);
    check("... BWID", ev.wid, 0x200);
    R32(SAU + 8) = 1;
    check("SECLR", R32(SAU + 4), 0);

    run(NONSECURE, ns_call_s, 0);
    check("NS jump to S", ev.n, EV_SECURE);
    check("... SESTS", R32(SAU + 4), 1);
    check("... PC", ev.pc, 0xfff80000);
    R32(SAU + 8) = 1;

    run(SECURE, s_fetch_ns, 0);
    check("S jump to NS", ev.n, EV_SECURE);
    check("... SESTS", R32(SAU + 4), 1);
    R32(SAU + 8) = 1;

    run(NONSECURE, ns_undef, 0);
    check("TRRTE outside Root", world_rec.pc, (uint32_t)ns_undef);
    run(SECURE, s_undef, 0);
    check("TRMVFC outside Root", world_rec.pc, (uint32_t)s_undef);

    run(NONSECURE, ns_ipl, 0);
    check("NS MVTIPL #31", ev.r[1] >> 24, 15);
    check("NS WPRI", ev.r[2], 0);
    check("NS BPSW", ev.r[3], 0x0f000000);
    check("NS WID", ev.r[4], 2);

    run(NONSECURE, ns_push, 0);
    check("refused PUSH", ev.n, EV_SECURE);
    select_world(NONSECURE);
    check("... keeps ISP", TR_GET(isp), 0x82001000);
    select_world(ROOT);
    R32(SAU + 8) = 1;

    /* The stack of an event in memory the world cannot use */
    run(NONSECURE, ns_bad_stack, 0);
    check("event with a bad stack", ev.n, EV_SECURE);
    check("... IVC_TR.EXCSE", ev.ivc >> 28 & 1, 1);
    check("... SEA", R32(SAU + 12), 0x82000ffc);
    R32(SAU + 8) = 1;
    SET_CR(ivc, 0);
}

static void test_int(void)
{
    run(NONSECURE, ns_int, PSW_I | PSW_IPL(2));
    check("INT stays in the world", world_rec.saved_psw, PSW_I | PSW_IPL(2));
    check("... PC", world_rec.pc, (uint32_t)ns_int + 3);
    check("... PSW", world_rec.psw & 0x1f130000, PSW_IPL(2));
    run(SECURE, s_int, 0);
    check("INT in Secure", world_rec.pc, (uint32_t)s_int + 3);
    check("... WID", world_rec.wid, 1);

    /* IVC.UIR = 01b: only INT #0 to #15 in user mode */
    select_world(NONSECURE);
    TR_SET(ivc, 0x00010000);
    select_world(ROOT);
    run(NONSECURE, ns_int, PSW_PM);
    check("UIR: INT #5", world_rec.pc, (uint32_t)ns_int + 3);
    run(NONSECURE, ns_int_reg, PSW_PM);
    check("UIR: INT Rs", world_rec.pc, (uint32_t)ns_int_reg + 2);
    run(NONSECURE, ns_int_reg, 0);
    check("UIR: INT Rs as supervisor", world_rec.pc,
          (uint32_t)ns_int_reg + 6);
    select_world(NONSECURE);
    TR_SET(ivc, 0);
    select_world(ROOT);
}

static void test_interrupts(void)
{
    /* To the other world: Root arbitrates */
    irq_setup(27, 6, SECURE);
    R8(SWINTR) = 1;
    check("SWINT IR", R8(IR(27)), 1);
    run(NONSECURE, ns_loop, PSW_I);
    check("NS -> S vector", ev.n, EV_WINT + SECURE);
    check("... WID", ev.wid, 0x00010200);           /* BITW = S, BWID = NS */
    check("... BWINM_TR", ev.ivc & 0xff, 27);
    select_world(SECURE);
    check("... BWINM_S", TR_GET(ivc) & 0xff, 27);
    select_world(ROOT);
    check("... IPL", ev.cur_psw & 0x1f130000, PSW_IPL(6));
    check("... saved PSW", ev.psw, PSW_I);
    check("... saved PC", ev.pc, (uint32_t)ns_loop);
    check("... R2 survives", ev.r[2], 0x22222222);
    check("... IR is cleared", R8(IR(27)), 0);

    /* In the same world: like a normal interrupt */
    R8(SWINTR) = 1;
    run(SECURE, s_loop, PSW_I | PSW_IPL(5));
    check("S -> S", ev.n, EV_TRCALL + 2);
    check("... PSW", world_rec.psw & 0x1f130000, PSW_IPL(6));
    check("... saved PSW", world_rec.saved_psw, PSW_I | PSW_IPL(5));
    check("... ISP_S", world_rec.isp, ISP_S - 16);

    irq_setup(27, 7, NONSECURE);
    R8(0x070062E0) = 1;
    run(SECURE, s_loop, PSW_I);
    check("S -> NS", ev.n, EV_WINT + NONSECURE);
    check("... WID", ev.wid, 0x00020100);

    R8(0x070062E0) = 1;
    run(NONSECURE, ns_loop, PSW_I);
    check("NS -> NS", world_rec.psw >> 24, 7);

    /* WAIT is left by the interrupt; the saved PC is the next instruction. */
    irq_setup(28, 7, NONSECURE);
    R16(CMT0 + 2) = 0x40;
    R16(CMT0 + 6) = 999;
    R16(CMT0) = 1;
    run(NONSECURE, ns_wait, PSW_I);
    R16(CMT0) = 0;
    check("WAIT", world_rec.pc, (uint32_t)ns_wait + 2);
    irq_disable(28);

    /* Masked by IPL and by I */
    R8(0x070062E0) = 1;
    run(NONSECURE, ns_ok, PSW_I | PSW_IPL(7));
    check("masked by IPL", ev.n, EV_TRCALL + 3);
    run(NONSECURE, ns_ok, 0);
    check("masked by I", ev.n, EV_TRCALL + 3);
    /* and by WPRI.WIPL */
    SET_CR(wpri, 0x07000000);
    run(NONSECURE, ns_ok, PSW_I);
    check("masked by WIPL", ev.n, EV_TRCALL + 3);
    SET_CR(wpri, 0);

    /* IVC_TR.NSIC: a level above 15 cannot be masked by Non-secure. */
    irq_setup(27, 16, SECURE);
    R8(SWINTR) = 1;
    run(NONSECURE, ns_ok, PSW_IPL(15));
    check("NSIC = 0", ev.n, EV_TRCALL + 3);
    SET_CR(ivc, 0x01000000);
    run(NONSECURE, ns_loop, PSW_IPL(15));
    check("NSIC = 1", ev.n, EV_WINT + SECURE);
    SET_CR(ivc, 0);

    /* The registers of an interrupt belong to one world. */
    irq_setup(27, 3, SECURE);
    R8(0x070062E0) = 1;
    check("SWINTR of the other world", R8(IR(27)), 0);
    check("IPR of the other world", R8(0x07006303), 0);
    irq_disable(27);
}

static void putdec(uint32_t v)
{
    if (v >= 10) {
        putdec(v / 10);
    }
    putch('0' + v % 10);
}

/* The condition of acceptance for a Secure interrupt which is pending */
static void test_nsic(void)
{
    static const uint8_t iprs[] = { 1, 15, 16, 31 };

    puts_("Secure interrupt pending: running world, NSIC, PSW.I, IPR\n");
    for (int i = 0; i < 2 * 2 * 2 * 4; i++) {
        uint32_t world = i & 16 ? SECURE : NONSECURE;
        uint32_t nsic = i >> 3 & 1, psw_i = i >> 2 & 1, ipr = iprs[i & 3];
        uint32_t want = psw_i || (world == NONSECURE && nsic && ipr >= 16);
        uint32_t got;

        SET_CR(ivc, nsic << 24);
        irq_setup(27, ipr, SECURE);
        R8(SWINTR) = 1;
        run(world, world == SECURE ? s_ok : ns_ok, psw_i ? PSW_I : 0);
        /* The snippet ends with TRCALL #3 if nothing interrupts it. */
        got = ev.n == (world == SECURE ? EV_TRCALL + 2 : EV_WINT + SECURE);
        puts_(world == SECURE ? "  S  NSIC=" : "  NS NSIC=");
        putdec(nsic);
        puts_(" I=");
        putdec(psw_i);
        puts_(" IPR=");
        putdec(ipr);
        puts_(got ? " accepted\n" : " held\n");
        check("acceptance", got, want);
        check("... or the program goes on", ev.n == EV_TRCALL + 3, !want);
        check("... IR is kept while held", R8(IR(27)), !want);
    }

    /* With NSIC = 1, PSW.IPL cannot hold it either, but WPRI.WIPL can. */
    SET_CR(ivc, 1 << 24);
    irq_setup(27, 16, SECURE);
    R8(SWINTR) = 1;
    SET_CR(wpri, PSW_IPL(16));
    run(NONSECURE, ns_ok, PSW_IPL(15));
    check("NSIC = 1, WIPL = 16", ev.n, EV_TRCALL + 3);
    SET_CR(wpri, PSW_IPL(15));
    run(NONSECURE, ns_ok, PSW_IPL(15));
    check("NSIC = 1, WIPL = 15", ev.n, EV_WINT + SECURE);
    check("... saved PSW", ev.psw, PSW_IPL(15));
    check("... IPL", ev.cur_psw >> 24, 16);
    SET_CR(wpri, 0);

    /* In user mode, and by a timer while the program runs */
    R8(SWINTR) = 1;
    run(NONSECURE, ns_ok, PSW_PM | PSW_U);
    check("NSIC = 1, user mode", ev.n, EV_WINT + SECURE);
    irq_disable(27);
    irq_setup(28, 16, SECURE);
    R16(CMT0 + 2) = 0x40;
    R16(CMT0 + 6) = 99;
    R16(CMT0) = 1;
    run(NONSECURE, ns_loop, PSW_IPL(15));
    R16(CMT0) = 0;
    check("NSIC = 1, CMT0", ev.n, EV_WINT + SECURE);
    check("... BWINM", ev.ivc & 0xff, 28);
    irq_disable(28);
    SET_CR(ivc, 0);
}

static void request_irq(int vec, int world)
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

static void stop_timers(void)
{
    R16(CMT0) = 0;
    R16(CMTW0) = 0;
    R32(GPT0) = 0xa500;
    R32(GPT0 + 0x2c) = 0;
    R32(0x8742BF10) = 0;
}

/* Is the handler of exactly this world and vector the one which ran? */
static uint32_t handler_ran(uint32_t world)
{
    return ev.n == EV_TRCALL + 2 && (world_rec.wid & 3) == world;
}

/* Every source can be given to either world, whichever world is running. */
static void test_destinations(void)
{
    static const uint8_t vecs[] = { 26, 27, 28, 30, 144 };

    /* Any other vector would end in TRCALL #1. */
    set_vectors((uint32_t)s_trcall, (uint32_t)ns_trcall);
    R16(SLIR144) = 0x107;

    puts_("Destination of the interrupts: vector, running world\n");
    for (int i = 0; i < 5 * 4; i++) {
        int vec = vecs[i / 4];
        uint32_t dest = i & 2 ? NONSECURE : SECURE;
        uint32_t running = i & 1 ? NONSECURE : SECURE;

        s_vectors[vec] = (uint32_t)s_handler;
        ns_vectors[vec] = (uint32_t)ns_handler;
        world_rec.wid = 0;
        irq_setup(vec, 9, dest);
        request_irq(vec, dest);
        run(running, running == SECURE ? s_loop : ns_loop, PSW_I);
        stop_timers();

        puts_("  ");
        putdec(vec);
        puts_(running == SECURE ? " in S  -> " : " in NS -> ");
        if (running != dest) {
            /* Root arbitrates, and passes it on as a hypervisor does. */
            check("arbitration by Root", ev.n, EV_WINT + dest);
            check("... WID", ev.wid, dest << 16 | running << 8);
            check("... BWINM", ev.ivc & 0xff, vec);
            puts_("Root -> ");
            run(dest, (char *)(dest == SECURE ? s_vectors : ns_vectors)
                              [ev.ivc & 0xff], PSW_IPL(9));
        } else {
            check("saved PC", world_rec.pc - (uint32_t)(running == SECURE ?
                  s_loop : ns_loop) < 4, 1);
        }
        check("handler of the destination", handler_ran(dest), 1);
        puts_(!handler_ran(dest) ? "FAIL\n" :
              dest == SECURE ? "S handler\n" : "NS handler\n");
        irq_disable(vec);
        s_vectors[vec] = (uint32_t)s_trcall;
        ns_vectors[vec] = (uint32_t)ns_trcall;
    }

    /* One for each world at the same time: the higher level goes first. */
    s_vectors[26] = (uint32_t)s_handler;
    ns_vectors[27] = (uint32_t)ns_handler;
    irq_setup(26, 20, SECURE);
    irq_setup(27, 10, NONSECURE);
    request_irq(27, NONSECURE);
    request_irq(26, SECURE);
    run(NONSECURE, ns_loop, PSW_I);
    check("both pending: Secure first", ev.n, EV_WINT + SECURE);
    check("... BWINM", ev.ivc & 0xff, 26);
    run(NONSECURE, ns_loop, PSW_I);
    check("... then Non-secure", handler_ran(NONSECURE), 1);
    irq_disable(26);
    irq_disable(27);
    set_vectors((uint32_t)s_handler, (uint32_t)ns_handler);
}

/* Count the periods of an interrupt in "ticks" of a free running CMTW. */
static uint32_t wait_ir(int vec)
{
    uint32_t t;

    R8(IR(vec)) = 0;
    while (!R8(IR(vec))) {
    }
    t = R32(CMTW0 + 0x10);
    R8(IR(vec)) = 0;
    while (!R8(IR(vec))) {
    }
    return R32(CMTW0 + 0x10) - t;
}

static void test_timers(void)
{
    /* CMTW0 is the reference: free running at PCLKB / 8 */
    R16(CMTW0 + 4) = 1 << 13;
    R16(CMTW0) = 1;

    R16(CMT0 + 2) = 0x40;                           /* / 8, CMIE */
    R16(CMT0 + 6) = 999;
    R16(CMT0) = 1;
    range("CMT0 period", wait_ir(28), 980, 1020);
    check("CMCR b7", R16(CMT0 + 2), 0xc0);
    R16(CMT0 + 2) = 0x41;                           /* / 32 */
    range("CMT0 period / 32", wait_ir(28), 3980, 4020);
    R16(CMT0) = 0;
    check("CMT0 stops", R16(CMT0 + 4), R16(CMT0 + 4));

    /* GPT0 through the software selectable interrupt 144 */
    R16(SLIR144) = 0x107;
    R32(GPT0) = 0xa500;
    R32(GPT0 + 0x64) = 7999;
    R32(GPT0 + 0x38) = 0x40;
    R32(GPT0 + 0x30) = 1;
    R32(GPT0 + 0x2c) = 1;
    /* GTCLKCR.BPEN = 0: GPTCLK, here HOCO (48 MHz) */
    R8(0x8701905D) = 0;
    range("GPT0 on GPTCLK", wait_ir(144), 160, 175);
    R32(0x8742BF10) = 1;
    /* PCLKD = PCLKB here, and the reference runs at PCLKB / 8. */
    range("GPT0 period", wait_ir(144), 980, 1020);
    check("PIR", R8(PIR0 + 0x107 / 8) >> 7, 1);
    check("GTST.TCFPO", R32(GPT0 + 0x3c) >> 6 & 1, 1);
    R32(GPT0 + 0x30) = 0;                           /* down */
    R32(GPT0 + 0x38) = 0x80;
    R16(SLIR144) = 0x108;
    range("GPT0 underflow", wait_ir(144), 980, 1020);
    R32(GPT0) = 0xa501;
    R32(GPT0 + 0x2c) = 0;
    check("GTWP", R32(GPT0 + 0x2c), 1);
    R32(GPT0) = 0xa500;
    R8(GPT0 + 0x65) = 0;
    check("GPT byte access", R32(GPT0 + 0x64) << 16 | R8(GPT0 + 0x64),
          0x003f003f);
    R32(GPT0 + 0x2c) = 0;

    /* CMTW0: compare match interrupt, cleared by CMWCOR */
    R16(CMTW0) = 0;
    R16(CMTW0 + 4) = 1 << 3;
    R16(CMTW0 + 8) = 0x8000;
    R32(CMTW0 + 0x10) = 0;
    R32(CMTW0 + 0x14) = 499;
    R8(IR(30)) = 0;
    R16(CMTW0) = 1;
    while (!R8(IR(30))) {
    }
    range("CMTW0 is cleared", R32(CMTW0 + 0x10), 0, 100);
    R16(CMTW0) = 0;
    irq_disable(144);
}

/* 8 MHz (MOCO) / 8 / 10 = 100 kbps, so a character takes 100 us. */
static void test_sci(void)
{
    uint32_t t;

    while (!(R32(SCI12 + 0x48) & (1u << 30))) {
    }
    R16(CMTW0 + 4) = 1 << 13;                       /* 1 us */
    R16(CMTW0 + 8) = 0;
    R32(CMTW0 + 0x10) = 0;
    R16(CMTW0) = 1;
    t = R32(CMTW0 + 0x10);
    R8(SCI12 + 4) = '.';
    check("SCI: TDRE with one character", R32(SCI12 + 0x48) >> 29 & 3, 1);
    R8(SCI12 + 4) = '\n';
    check("SCI: TDRE with two characters", R32(SCI12 + 0x48) >> 29 & 3, 0);
    while (!(R32(SCI12 + 0x48) & (1u << 30))) {
    }
    range("SCI: time of two characters", R32(CMTW0 + 0x10) - t, 195, 210);
    R16(CMTW0) = 0;
}

static void test_bus(void)
{
    /* CMT0 becomes Non-secure: only one alias answers */
    R32(BUSERR_OA + 4) = 0xff;
    R32(PSARF) = 0x8000;
    R16(0x07826006) = 0x1234;
    check("Non-secure CMT0", R16(0x07826006), 0x1234);
    check("no bus error", R32(BUSERR_OA), 0);
    check("wrong alias reads 0", R16(0x87826006), 0);
    check("SLERRSTAT", R32(BUSERR_OA), 1);
    R32(BUSERR_OA + 4) = 1;
    check("BUSERRCLR", R32(BUSERR_OA), 0);
    R32(PSARF) = 0;

    ns_buf[0] = 0x55aa55aa;
    check("RAM at the wrong alias", R32((uint32_t)ns_buf | 0x80000000), 0);
    check("SLERRSTAT (RAM)", R32(BUSERR_OA), 1);
    R32(BUSERR_OA + 4) = 0xff;
    (void)R32(0x90000000);
    check("ILERRSTAT", R32(BUSERR_OA), 0x10);
    R32(BUSERR_OA + 4) = 0xff;

    irq_setup(16, 0, SECURE);
    R8(IPR(0)) = 5;
    R32(BUSERR_OA + 8) = 1;
    (void)R32(0x90000000);
    run(NONSECURE, ns_loop, PSW_I);
    check("BUSERR interrupt", ev.wid, 0x00010200);
    check("... is a level", R8(IR(16)), 1);
    R32(BUSERR_OA + 4) = 0xff;
    check("... BUSERRCLR", R8(IR(16)), 0);
    R32(BUSERR_OA + 8) = 0;
    irq_disable(16);

    R16(PRCR_S) = 0xa500;
    R32(PSARF) = 0x8000;
    check("PRC4 protects PSARF", R32(PSARF), 0);
    R16(PRCR_S) = 0xa510;
}

static uint64_t acc_result(void)
{
    uint32_t hi, lo;

    __asm__ volatile("mvfachi #0, a1, %0\n\tmvfaclo #0, a1, %1"
                     : "=r"(hi), "=r"(lo));
    return (uint64_t)hi << 32 | lo;
}

static void test_instructions(void)
{
    uint32_t a = 0x12345678, b = 0xffffffff, c = 0, d;
    uint64_t acc;

    __asm__ volatile("bfmov #8, #16, #8, %1, %0" : "+r"(b) : "r"(a));
    check("BFMOV", b, 0xff56ffff);
    __asm__ volatile("bfmovz #8, #4, #12, %1, %0" : "+r"(b) : "r"(a));
    check("BFMOVZ", b, 0x4560);
    __asm__ volatile("xor %1, %2, %0" : "=r"(d) : "r"(a), "r"(0xffff));
    check("XOR 3 operands", d, 0x1234a987);

    b = 0x10000;
    __asm__ volatile("emula %0, %1, a1\n\temaca %0, %1, a1"
                     : : "r"(a), "r"(b));
    acc = acc_result();
    check("EMULA/EMACA high", acc >> 32, 0x2468);
    check("EMULA/EMACA low", acc, 0xacf00000);
    __asm__ volatile("emsba %0, %1, a1" : : "r"(a), "r"(b));
    acc = acc_result();
    check("EMSBA", acc >> 32, 0x1234);
    /* The guard bits: -1 * 1 */
    __asm__ volatile("emula %1, %2, a1\n\tmvfacgu #0, a1, %0"
                     : "=r"(d) : "r"(-1), "r"(1));
    check("MVFACGU", d, 0xffffffff);
    __asm__ volatile("mvtachi %0, a1\n\tmvtaclo %1, a1\n\tmvtacgu %2, a1\n\t"
                     "racw #1, a1" : : "r"(0x00001234), "r"(0x60000000),
                     "r"(0));
    acc = acc_result();
    check("RACW #1", acc >> 32, 0x2469);
    __asm__ volatile("mvtachi %0, a1\n\tracw #1, a1" : : "r"(0x00004000));
    acc = acc_result();
    check("RACW saturates", acc >> 32, 0x7fff);

    ns_buf[0] = 0x0003fffe;                         /* -2, 3 */
    ns_buf[1] = 0x00050004;                         /* 4, 5 */
    __asm__ volatile("mov %1, r1\n\tmov %2, r2\n\tmov #2, r3\n\t"
                     "mov #0, r4\n\tmov #0, r5\n\tmov #0, r6\n\t"
                     "rmpa.w\n\tmov r4, %0"
                     : "=r"(d) : "r"(&ns_buf[0]), "r"(&ns_buf[1])
                     : "r1", "r2", "r3", "r4", "r5", "r6", "cc");
    check("RMPA.W", d, 7);

    ns_buf[2] = 5;
    a = 6;
    __asm__ volatile("movli [%2], %1\n\tmovco %0, [%2]"
                     : "+r"(a), "=r"(c) : "r"(&ns_buf[2]) : "memory");
    check("MOVLI", c, 5);
    check("MOVCO succeeds", a, 0);
    check("MOVCO stores", ns_buf[2], 6);
    a = 7;
    __asm__ volatile("movco %0, [%1]" : "+r"(a) : "r"(&ns_buf[2]) : "memory");
    check("MOVCO without MOVLI", a, 1);
    check("... does not store", ns_buf[2], 6);

    run(NONSECURE, ns_regs, 0);
    check("SAVE/RSTR", ev.r[1], 0xaaaa5555);

    {
        volatile float f = 9.0f;
        float r;

        __asm__ volatile("fsqrt %1, %0" : "=r"(r) : "r"(f));
        check("FSQRT", r == 3.0f, 1);
        check("utof", (float)(volatile uint32_t){ 0x80000000u }
              == 2147483648.0f, 1);
    }
}

static void test_dfpu(void)
{
    volatile double x = 1.5, y = 0.25;
    volatile double zero = 0.0;
    volatile uint32_t t;

    check("dadd", x + y == 1.75, 1);
    check("dsub", x - y == 1.25, 1);
    check("dmul", x * y == 0.375, 1);
    check("ddiv", x / y == 6.0, 1);
    check("dcmp <", y < x, 1);
    check("dcmp >=", y >= x, 0);
    check("dtoi", (int32_t)-x, (uint32_t)-1);
    t = 0xffffffff;
    check("utod", (double)t == 4294967295.0, 1);
    check("ftod", (double)(volatile float){ 0.5f } == 0.5, 1);

    /* Divide by zero with DEZ = 1 goes to group IL0, or here to the NMI. */
    irq_setup(17, 4, SECURE);
    R32(0x87006570) = 1;                            /* GENIL0_S */
    __asm__ volatile("mvtdc %0, dpsw" : : "r"(0x1100));
    check("dfpu: no request", R8(IR(17)), 0);
    x = x / zero;
    check("dfpu exception", R8(IR(17)), 1);
    check("NMISR.DPFPUST", R32(NMISR), 0x10000);
    R32(NMICLR) = 0x10000;
    check("... is not cleared by NMICLR", R32(NMISR), 0x10000);
    __asm__ volatile("mvfdc decnt, %0" : "=r"(t));
    check("DECNT.EHS", t, 0x10001);
    __asm__ volatile("mvtdc %0, decnt" : : "r"(1));
    check("EHS is cleared", R8(IR(17)), 0);
    check("... and DPFPUST", R32(NMISR), 0);
    __asm__ volatile("mvtdc %0, dpsw" : : "r"(0x100));
    irq_disable(17);
}

static void test_watchdog(void)
{
    /* IWDT and WDT: interrupt instead of reset */
    R16(WDT + 2) = 0x3310;                          /* 1024, / 4 */
    R8(WDT + 6) = 0;
    R32(ICUSARB) = 0;                               /* NMI to Secure */
    R32(NMIER) = 2;
    R8(WDT) = 0;
    R8(WDT) = 0xff;
    run(NONSECURE, ns_loop, PSW_IPL(15));
    check("WDT NMI NS -> S", ev.n, EV_WNMI);
    check("... WID", ev.wid, 0x00010200);
    check("... IPL", ev.cur_psw >> 24, 31);
    check("NMISR", R32(NMISR), 2);
    check("WDTSR.UNDFF", R16(WDT + 4), 0x4000);
    R16(WDT + 4) = 0;
    R32(NMICLR) = 2;
    check("NMICLR", R32(NMISR), 0);

    /* The same world, and a refresh error outside of the window */
    R16(WDT + 2) = 0;
    check("WDTCR is locked", R16(WDT + 2), 0x3310);
    R8(WDT) = 0;
    R8(WDT) = 0xff;
    run(SECURE, s_loop, PSW_IPL(31));
    check("WDT NMI S -> S", world_rec.psw >> 24, 31);
    R32(NMICLR) = 2;
}

int main(void)
{
    R32(SCI12 + 0x10) = 9 << 8 | 1 << 4 | 1 << 5 | 4;
    R32(SCI12 + 8) = 0x10;
    R16(PRCR_S) = 0xa510;

    if (boot_magic == 0x574a11ed && R16(RSTSR1) == 1) {
        /* Second boot, by the IWDT. The next one is by software. */
        R16(0x870190B0) = 0xa501;
        for (;;) {
        }
    }
    if (boot_magic == 0x574a11ed) {
        boot_magic = 0;
        check("IWDT reset: SRAMSABAR0", R32(SRAMSABAR0), 0x1fe000);
        check("IWDT reset: WID", GET_CR(wid), 0);
        check("IWDT reset: UNDFF", R16(IWDT + 4), 0x4000);
        R16(IWDT + 4) = 0;
        check("SWRR: RSTSR1", R16(RSTSR1), 5);
        R16(RSTSR1) = 0;
        check("RSTSR1 is cleared", R16(RSTSR1), 0);
        puts_("DONE pass=");
        puthex(passed);
        puts_(" fail=");
        puthex(failed);
        puts_("\n");
        for (;;) {
        }
    }
    passed = failed = 0;
    puts_("RX74M Protect Zone tests\n");
    test_reset_values();
    test_fast_interrupt();
    setup();
    test_trcall();
    test_isolation();
    test_int();
    test_interrupts();
    test_nsic();
    test_destinations();
    test_timers();
    test_sci();
    test_bus();
    test_instructions();
    test_dfpu();
    test_watchdog();

    boot_magic = 0x574a11ed;
    R16(IWDT + 2) = 0x3300;                         /* 128 / 16384 Hz */
    R8(IWDT) = 0;
    R8(IWDT) = 0xff;
    for (;;) {
    }
}
