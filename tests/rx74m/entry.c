/*
 * RX74M Protect Zone test firmware
 *
 * Every event from every world and mode: which vector runs, what is saved,
 * and what the registers show. "R:", "S:" and "N:" name the running world.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "common.h"

extern uint32_t s_vtab[], ns_vtab[];
/* The vector which ran in the Secure or Non-secure world; EXTB from 256 */
NSDATA volatile uint32_t vecno;
NSDATA uint32_t ns_tab[288];
uint32_t s_tab[288];

#define DECL(n) extern char sx_##n[], rx_##n[], nsx_##n[]
DECL(fill); DECL(undef); DECL(wait); DECL(fdiv); DECL(addr); DECL(brk);
DECL(int5); DECL(int15); DECL(int16); DECL(int255); DECL(seti); DECL(seti2);
DECL(ipl); DECL(ipl2); DECL(cr); DECL(movli); DECL(movco); DECL(rstr);
DECL(smovf); DECL(smovf2); DECL(trrte); DECL(rte); DECL(popc); DECL(popc2); DECL(save);
DECL(sau); DECL(wpri); DECL(wpri2); DECL(psw);
extern char rx_u[], ns_pushw[];
#define PC3(n) { rx_##n, sx_##n, nsx_##n }

#define ISP_R 0x82030000u
static const uint32_t isps[] = { ISP_R, ISP_S, ISP_NS };
static uint32_t usp_val = USP_ANY;

static void run3(uint32_t w, const char *pc, uint32_t psw)
{
    struct ctx c = { w, (uint32_t)pc, psw, isps[w], usp_val };

    ev.n = vecno = 0xffffffff;
    world_rec.pc = world_rec.saved_psw = world_rec.isp = 0xffffffff;
    enter(&c);
    SET_CR(psw, 0);
}

static void c3(const char *n, uint32_t w, uint32_t got, uint32_t want)
{
    char b[64], *p = b;

    *p++ = "RSN"[w];
    *p++ = ':';
    while (*n) {
        *p++ = *n++;
    }
    *p = 0;
    check(b, got, want);
}

static void group(const char *s)
{
    puts_("== ");
    puts_(s);
    puts_("\n");
}

/* An event which stays in world w: vector (256 + n for EXTB), PC, PSW, stack */
static void local(const char *n, uint32_t w, uint32_t vec, const char *pc,
                  uint32_t psw, uint32_t ipl)
{
    if (w == ROOT) {
        c3(n, w, ev.n, vec >= 256 ? vec - 256 : EV_IRQ + vec);
        c3("...PC", w, ev.pc, (uint32_t)pc);
        c3("...PSW", w, ev.psw, psw);
        c3("...ISP", w, ev.isp, ISP_R - 8);
        c3("...new PSW", w, ev.cur_psw & 0x1f130000, PSW_IPL(ipl));
        c3("...WID", w, ev.wid, 0);
        return;
    }
    c3(n, w, vecno, vec);
    c3("...no transition", w, ev.n, EV_TRCALL + 2);
    c3("...PC", w, world_rec.pc, (uint32_t)pc);
    c3("...PSW", w, world_rec.saved_psw, psw);
    c3("...ISP", w, world_rec.isp, isps[w] - 16);
    c3("...new PSW", w, world_rec.psw & 0x1f130000, PSW_IPL(ipl));
    c3("...WID", w, world_rec.wid, w);
}

/* An event which goes to Root */
static void trans(const char *n, uint32_t w, uint32_t vec, uint32_t wid,
                  uint32_t pc, uint32_t psw, uint32_t ipl)
{
    c3(n, w, ev.n, vec);
    c3("...WID", w, ev.wid, wid);
    c3("...PC", w, ev.pc, pc);
    c3("...PSW", w, ev.psw, psw);
    c3("...new PSW", w, ev.cur_psw & 0x1f130000, PSW_IPL(ipl));
    c3("...ISP_TR", w, ev.isp, w == ROOT ? ISP_R - 8 : main_sp - 8);
}

static const char *loops[] = { (char *)0, s_loop, ns_loop };

static void test_root_mask(void)
{
    group("Root running: S/NS interrupts are held (table 5.1)");
    for (int d = SECURE; d <= NONSECURE; d++) {
        for (int nsic = 0; nsic < 2; nsic++) {
            irq_setup(27, d == SECURE ? 31 : 15, d);
            R8(SWINTR - (d == NONSECURE ? 0x80000000u : 0)) = 1;
            SET_CR(ivc, nsic << 24);
            run3(ROOT, rx_fill, PSW_I);
            c3("held in Root", d, ev.n, EV_TRCALL + 3);
            c3("...TRCALL from Root: WID", d, ev.wid, 0x80000000);
            SET_CR(ivc, 0);
            irq_disable(27);
        }
    }
}

static void test_flat(void)
{
    static const char *pc[] = PC3(fill);

    group("PRTZC = 0: destination Root");
    R32(PRTZCR) = 0;
    irq_setup(27, 9, SECURE);
    for (int w = 0; w < 3; w++) {
        SET_CR(ivc, 0);
        select_world(NONSECURE);
        TR_SET(ivc, 0);
        select_world(SECURE);
        TR_SET(ivc, 0);
        select_world(ROOT);
        R8(SWINTR) = 1;
        run3(w, pc[w], PSW_I | PSW_IPL(8));
        if (w == ROOT) {
            local("IRQ to Root", w, 27, pc[w], PSW_I | PSW_IPL(8), 9);
            c3("...BWINM is not used", w, ev.ivc, 0);
        } else {
            trans("IRQ to Root", w, EV_WINT, w << 8, (uint32_t)pc[w],
                  PSW_I | PSW_IPL(8), 9);
            c3("...BWINM_TR", w, ev.ivc, 27);
            select_world(SECURE);
            c3("...BWINM_S", w, TR_GET(ivc), 0);
            select_world(NONSECURE);
            c3("...BWINM_NS", w, TR_GET(ivc), 0);
            select_world(ROOT);
        }
        R8(SWINTR) = 1;
        run3(w, pc[w], PSW_I | PSW_IPL(9));
        c3("IPL = IPR holds", w, ev.n, EV_TRCALL + 3);
    }
    irq_disable(27);
    SET_CR(ivc, 0);
    R32(PRTZCR) = 1;
}

static void test_fast(void)
{
    group("fast interrupt (15.2.4, 15.9)");
    R32(PRTZCR) = 0;
    fast_count = 0;
    SET_CR(fintv, fast_handler);
    irq_setup(27, 0, SECURE);
    R16(FIR) = 0x8000 | 27;
    R8(SWINTR) = 1;
    run3(ROOT, rx_fill, PSW_I | PSW_IPL(31));
    check("IPL 31 holds it", fast_count, 0);
    run3(ROOT, rx_fill, PSW_I | PSW_IPL(30));
    check("IPR = 0 is accepted", fast_count, 1);
    check("RTFI restores PSW", ev.psw, PSW_I | PSW_IPL(30));
    check("BPSW_TR", GET_CR(bpsw), PSW_I | PSW_IPL(30));
    R16(FIR) = 0;
    irq_disable(27);
    R32(PRTZCR) = 1;
}

static void test_irq(void)
{
    group("S: IPL and WIPL limits; tie; entry state");
    irq_setup(27, 31, SECURE);
    R8(SWINTR) = 1;
    run3(SECURE, sx_fill, PSW_I | PSW_IPL(31));
    check("S IPL 31 holds 31", ev.n, EV_TRCALL + 3);
    SET_CR(wpri, PSW_IPL(31));
    run3(SECURE, sx_fill, PSW_I);
    check("S WIPL 31 holds 31", ev.n, EV_TRCALL + 3);
    SET_CR(wpri, PSW_IPL(30));
    run3(SECURE, sx_fill, PSW_I | PSW_IPL(30));
    local("S IPL/WIPL 30", SECURE, 27, sx_fill, PSW_I | PSW_IPL(30), 31);
    SET_CR(wpri, 0);

    /* from user mode: the frame goes to ISP, not USP */
    for (int w = SECURE; w <= NONSECURE; w++) {
        const char *pc = w == SECURE ? sx_fill : nsx_fill;
        irq_setup(27, 5, w);
        R8(SWINTR - (w == NONSECURE ? 0x80000000u : 0)) = 1;
        run3(w, pc, PSW_I | PSW_PM | PSW_U);
        local("IRQ in user mode", w, 27, pc, PSW_I | PSW_PM | PSW_U, 5);
        irq_setup(27, 5, 3 - w);
        R8(SWINTR - (w == SECURE ? 0x80000000u : 0)) = 1;
        run3(w, pc, PSW_I | PSW_PM | PSW_U | 0xf);
        trans("cross IRQ in user mode", w, EV_WINT + 3 - w,
              (3 - w) << 16 | w << 8, (uint32_t)pc,
              PSW_I | PSW_PM | PSW_U | 0xf, 5);
        select_world(3 - w);
        c3("...BWINM of destination", w, TR_GET(ivc) & 0xff, 27);
        TR_SET(ivc, 0);
        select_world(ROOT);
        for (int r = 1; r < 4; r++) {
            c3("...R1-R3", w, ev.r[r], 0x11111111 * r);
        }
    }
    irq_disable(27);

    irq_setup(26, 5, SECURE);
    irq_setup(27, 5, SECURE);
    R8(SWINTR) = 1;
    R8(SWINTR + 1) = 1;
    run3(SECURE, s_loop, PSW_I);
    check("same IPR: lower vector", vecno, 26);
    irq_disable(26);
    irq_disable(27);

    /* The Secure alias cannot be interrupted by a lower NS one, etc. */
    irq_setup(26, 20, SECURE);
    R8(SWINTR + 1) = 1;
    SET_CR(ivc, 1 << 24);
    run3(NONSECURE, nsx_fill, PSW_IPL(15) | PSW_PM | PSW_U);
    trans("NSIC from user mode", NONSECURE, EV_WINT + SECURE, 0x10200,
          (uint32_t)nsx_fill, PSW_IPL(15) | PSW_PM | PSW_U, 20);
    SET_CR(ivc, 0);
    irq_disable(26);
}

static void test_nmi(void)
{
    group("NMI: every world and destination; I = 0, IPL and WIPL at max");
    R16(WDT + 2) = 0x3310;
    R8(WDT + 6) = 0;
    R32(NMIER) = 2;
    for (int flat = 0; flat < 2; flat++) {
        R32(PRTZCR) = !flat;
        for (int k = 0; k < 6; k++) {
            int w = k % 3;
            for (int d = flat ? 0 : 1; d < (flat ? 1 : 3); d++) {
                uint32_t psw = PSW_IPL(w == NONSECURE ? 15 : 31) |
                               (k >= 3 ? PSW_PM | PSW_U : 0);

                SET_CR(ivc, 0x55);
                SET_CR(wpri, PSW_IPL(31));
                /* pend it in user-independent way: Root spins with NMI
                 * accepted at once, so request it from the world itself. */
                R32(ICUSARB) = 0;
                R32(NMICLR) = 0xff;
                R32(ICUSARB) = d == NONSECURE ? 2 : 0;
                R16(WDT + 4) = 0;
                R8(WDT) = 0;
                R8(WDT) = 0xff;
                run3(w, w == ROOT ? rx_seti2 : loops[w], psw);
                if (w == d) {
                    local("NMI", w, 256 + 30, w == ROOT ? rx_seti2 : loops[w],
                          psw, w == NONSECURE ? 15 : 31);
                    c3("...BWINM", w, GET_CR(ivc) & 0xff, 0x55);
                } else {
                    trans("NMI", w, 6, d << 16 | w << 8,
                          w == ROOT ? (uint32_t)rx_seti2 : (uint32_t)loops[w],
                          psw, 31);
                    c3("...BWINM", w, ev.ivc & 0xff, 0x55);
                }
            }
        }
    }
    R32(PRTZCR) = 1;
    SET_CR(wpri, 0);
    SET_CR(ivc, 0);
    /* WAIT is left by the NMI */
    R32(ICUSARB) = 0;
    R32(NMICLR) = 0xff;
    R16(WDT + 4) = 0;
    R8(WDT) = 0;
    R8(WDT) = 0xff;
    run3(NONSECURE, nsx_wait, PSW_IPL(15));
    trans("WAIT and NMI", NONSECURE, 6, 0x10200, (uint32_t)nsx_wait + 2,
          PSW_IPL(15) | PSW_I, 31);
    R32(NMICLR) = 0xff;
}

static void test_exceptions(void)
{
    static const char *undef[] = PC3(undef), *trrte[] = PC3(trrte);
    static const char *wait[] = PC3(wait), *fdiv[] = PC3(fdiv);
    static const char *addr[] = PC3(addr), *brk[] = PC3(brk);
    static const char *i5[] = PC3(int5), *i15[] = PC3(int15);
    static const char *i16[] = PC3(int16), *i255[] = PC3(int255);
    static const char *sau[] = PC3(sau);

    for (int w = 0; w < 3; w++) {
        for (int user = 0; user < 2; user++) {
            uint32_t m = user ? PSW_PM | PSW_U : 0;
            uint32_t psw = PSW_IPL(6) | PSW_I | m;

            group(user ? "exceptions, user" : "exceptions, supervisor");
            run3(w, undef[w], psw);
            local("undefined", w, 256 + 23, undef[w], psw, 6);
            if (w != ROOT || user) {
                run3(w, trrte[w], psw);
                local("TRRTE", w, 256 + (w == ROOT ? 20 : 23), trrte[w], psw,
                      6);
            }
            if (user) {
                run3(w, wait[w], psw);
                local("WAIT", w, 256 + 20, wait[w], psw, 6);
            }
            run3(w, addr[w], psw);
            local("address", w, 256 + 24, addr[w] + 6, psw, 6);
            run3(w, brk[w], psw);
            local("BRK", w, 0, brk[w] + 1, psw, 6);
            run3(w, i5[w], psw);
            local("INT #5", w, 5, i5[w] + 3, psw, 6);
            if (w != ROOT) {
                run3(w, i255[w], psw);
                local("INT #255", w, 255, i255[w] + 3, psw, 6);
            }
            select_world(w);
            TR_SET(ivc, 0x10000);
            select_world(ROOT);
            run3(w, i15[w], psw);
            local("UIR INT #15", w, 15, i15[w] + 3, psw, 6);
            run3(w, i16[w], psw);
            if (user) {
                local("UIR INT #16", w, 256 + 20, i16[w], psw, 6);
            } else {
                local("UIR INT #16", w, 16, i16[w] + 3, psw, 6);
            }
            select_world(w);
            TR_SET(ivc, 0);
            select_world(ROOT);
            /* fdiv is after mvtc/mov/mov/setpsw/setpsw; Z = S = 1 */
            run3(w, fdiv[w], psw);
            c3("FDIV by zero", w, w == ROOT ? ev.n : vecno - 256, 25);
            c3("...saved PSW: S, Z unchanged (03_instructions.md)", w,
               w == ROOT ? ev.psw : world_rec.saved_psw, psw | 6);
            SET_CR(fpsw, 0x100);
            if (user && w != NONSECURE) {
                run3(w, sau[w], psw);
                c3("SAU in user mode: access exc.", w,
                   w == ROOT ? ev.n : vecno - 256, 21);
            }
        }
    }
}

static void test_secure_exc(void)
{
    group("secure exceptions");
    for (int user = 0; user < 2; user++) {
        uint32_t psw = PSW_IPL(4) | PSW_I | (user ? PSW_PM | PSW_U : 0) | 5;

        R32(SAU + 8) = 1;
        run3(NONSECURE, ns_pushw, psw);
        trans("NS write to S", NONSECURE, 2, 0x200, (uint32_t)ns_pushw + 6,
              psw, 4);
        check("...EXCSE", ev.ivc, 0);
        check("...SEA", R32(SAU + 12), 0x82000010);
        R32(SAU + 8) = 1;
        run3(NONSECURE, ns_call_s, psw);
        trans("NS fetch of S", NONSECURE, 2, 0x200, 0xfff80000, psw, 4);
        check("...SEA is kept", R32(SAU + 12), 0x82000010);
        R32(SAU + 8) = 1;
        run3(SECURE, s_fetch_ns, psw);
        trans("S fetch of NS", SECURE, 2, 0x100, (uint32_t)ns_trcall, psw, 4);
        R32(SAU + 8) = 1;
        run3(ROOT, s_fetch_ns, psw);
        trans("R fetch of NS", ROOT, 2, 0, (uint32_t)ns_trcall, psw, 4);
        R32(SAU + 8) = 1;
    }
    run3(NONSECURE, nsx_sau, 0);
    check("NS access to SAU", ev.n, 2);
    R32(SAU + 8) = 1;

    /* interrupt entry with a bad stack: IR and EXCSE */
    irq_setup(27, 6, NONSECURE);
    R8(SWINTR - 0x80000000u) = 1;
    {
        struct ctx c = { NONSECURE, (uint32_t)ns_loop, PSW_I, 0x82001000,
                         USP_ANY };
        ev.n = -1;
        enter(&c);
        SET_CR(psw, 0);
    }
    check("IRQ entry, bad stack", ev.n, 2);
    check("...EXCSE", ev.ivc >> 28, 1);
    SET_CR(ivc, 0);
    R32(SAU + 8) = 1;
    irq_disable(27);
}

static void test_trap(void)
{
    group("TRCALL/TRRTE");
    run3(SECURE, s_trcall, PSW_I | PSW_IPL(18) | 0xf);
    trans("TRCALL S", SECURE, EV_TRCALL + 1, 0x80000100,
          (uint32_t)s_trcall + 4, PSW_I | PSW_IPL(18) | 0xf, 18);
    run3(NONSECURE, ns_trcall, PSW_I | PSW_IPL(18) | PSW_U);
    trans("TRCALL NS (IPL 18 -> 2, U)", NONSECURE, EV_TRCALL + 1, 0x80000200,
          (uint32_t)ns_trcall + 4, PSW_I | PSW_IPL(2) | PSW_U, 2);
    run3(SECURE, sx_wait, PSW_PM);
    check("PM = 1 forces U = 1", world_rec.saved_psw, PSW_PM | PSW_U);
    run3(ROOT, rx_u, 0);
    check("TRRTE from USP", ev.n, EV_TRCALL + 3);
    check("...world", ev.wid, 0x100);
    check("...PSW", ev.psw, PSW_IPL(5));
    check("...PC", ev.pc, (uint32_t)sx_fill + 6);

    ns_buf[0] = 1;
    run3(NONSECURE, nsx_movli, 0);
    check("MOVLI", ev.pc, (uint32_t)nsx_movco);
}

/* Root sets LI, and the return instructions have to clear it. */
static void test_li(void)
{
    uint32_t r;

    group("LI flag");
    ns_buf[0] = 1;
    __asm__ volatile(
        "mov.l %1, r5\n\tmov.l #7, r4\n\tmovli [r5], r3\n\t"
        "mvtc #0, wid\n\t"
        "mov.l #0, r3\n\tpush.l r3\n\tmov.l #1f, r3\n\tpush.l r3\n\ttrrte\n"
        "1:\n\tmovco r4, [r5]\n\tmov.l r4, %0"
        : "=r"(r) : "r"(&ns_buf[0]) : "r3", "r4", "r5", "memory", "cc");
    check("TRRTE clears LI: MOVCO fails", r, 1);
    __asm__ volatile(
        "mov.l %1, r5\n\tmov.l #7, r4\n\tmovli [r5], r3\n\t"
        "mov.l #0, r3\n\tpush.l r3\n\tmov.l #1f, r3\n\tpush.l r3\n\trte\n"
        "1:\n\tmovco r4, [r5]\n\tmov.l r4, %0"
        : "=r"(r) : "r"(&ns_buf[0]) : "r3", "r4", "r5", "memory", "cc");
    check("RTE clears LI: MOVCO fails", r, 1);
    check("...nothing is stored", ns_buf[0], 1);
}

static void test_cr(void)
{
    static const char *cr[] = PC3(cr), *psw[] = PC3(psw), *rte[] = PC3(rte);

    group("control register access (table 1.1)");
    for (int w = SECURE; w <= NONSECURE; w++) {
        uint32_t *t = w == SECURE ? s_tab : ns_tab;

        for (int user = 1; user >= 0; user--) {
            SET_CR(wpri, 0);
            SET_CR(fintv, 0xcafe);
            SET_CR(ivc, 1 << 24);
            run3(w, cr[w], user ? PSW_PM | PSW_U : 0);
            /* INTB is changed in supervisor mode: INT #6 then goes wild, so
             * the registers are read from the trap only in user mode. */
            if (user) {
                c3("INT #6 arrives", w, vecno, 6);
                c3("user WPRI", w, ev.r[1], 0);
                c3("user IVC: UIR, NSIC", w, ev.r[2] >> 8, 0);
                c3("user FINTV", w, ev.r[3], 0);
                c3("user WID", w, ev.r[4], w);
                c3("user EXTB", w, ev.r[5], (uint32_t)(t + 256));
                c3("user INTB", w, ev.r[6], (uint32_t)t);
                c3("user ISP readable", w, ev.r[8], isps[w]);
                c3("user USP writable", w, ev.r[9], 0x4c);
                c3("FINTV unchanged", w, GET_CR(fintv), 0xcafe);
                c3("IVC_TR unchanged", w, GET_CR(ivc), 1 << 24);
            }
            SET_CR(ivc, 0);
            select_world(w);
            TR_SET(intb, t);
            TR_SET(extb, t + 256);
            select_world(ROOT);
            SET_CR(wpri, 0);
            R32(SAU + 8) = 1;
        }
        run3(w, psw[w], PSW_PM | PSW_U | PSW_IPL(3));
        c3("user PSW write", w, ev.r[1] & 0x1f130000,
           PSW_PM | PSW_U | PSW_IPL(3));
        c3("user ISP write", w, ev.r[2], isps[w]);
        run3(w, rte[w], 0);
        c3("RTE IPL 31", w, ev.r[1] >> 24, w == SECURE ? 31 : 15);
        c3("POPC PSW IPL 31", w, ev.r[2] >> 24, w == SECURE ? 31 : 15);
        c3("POPC BPSW", w, ev.r[3] >> 24, w == SECURE ? 31 : 15);
        c3("RTFI IPL 31", w, ev.r[4] >> 24, w == SECURE ? 31 : 15);
    }
}

static void test_unmask(void)
{
    static const char *a[] = PC3(seti), *a2[] = PC3(seti2);
    static const char *b[] = PC3(ipl), *b2[] = PC3(ipl2);
    static const char *c[] = PC3(popc), *c2[] = PC3(popc2);

    group("a pending interrupt is taken right after it is unmasked");
    for (int w = SECURE; w <= NONSECURE; w++) {
        irq_setup(27, 5, w);
#define PEND R8(SWINTR - (w == NONSECURE ? 0x80000000u : 0)) = 1
        PEND;
        run3(w, a[w], 0);
        local("SETPSW I", w, 27, a2[w], PSW_I, 5);
        PEND;
        run3(w, b[w], PSW_I | PSW_IPL(5));
        local("MVTIPL", w, 27, b2[w], PSW_I | PSW_IPL(3), 5);
        PEND;
        run3(w, c[w], PSW_IPL(5));
        local("POPC PSW", w, 27, c2[w], PSW_I, 5);
        irq_disable(27);
    }
    irq_setup(27, 5, SECURE);
    R8(SWINTR) = 1;
    SET_CR(wpri, PSW_IPL(5));
    run3(SECURE, sx_wpri, PSW_I);
    local("MVTC WPRI", SECURE, 27, sx_wpri2, PSW_I, 5);

    group("WAIT");
    for (int w = SECURE; w <= NONSECURE; w++) {
        const char *pc = w == SECURE ? sx_wait : nsx_wait;
        irq_setup(28, 7, SECURE);
        request_irq(28, SECURE);
        run3(w, pc, PSW_IPL(6));        /* I = 0: WAIT sets it */
        stop_timers();
        if (w == SECURE) {
            local("WAIT sets I", w, 28, pc + 2, PSW_I | PSW_IPL(6), 7);
        } else {
            trans("WAIT, cross-world", w, EV_WINT + SECURE, 0x10200,
                  (uint32_t)pc + 2, PSW_I | PSW_IPL(6), 7);
        }
    }
    irq_disable(28);
}

static void test_banks(void)
{
    static const char *sv[] = PC3(save), *rs[] = PC3(rstr);
    static const uint32_t val[] = { 0x1000, 0x2000, 0x3000 };

    group("SAVE/RSTR: one set of banks for each world");
    for (int w = 0; w < 3; w++) {
        /* enter() loads R1 = 11111111h; use a different USP as the marker */
        usp_val = val[w];
        run3(w, sv[w], 0);
    }
    usp_val = USP_ANY;
    /* the snippet stores R1 in USP and ACC1; make the banks differ with SAVE
     * executed directly: Root overwrites its own bank only. */
    run3(ROOT, rx_fill, 0);
    __asm__ volatile("pushm r1-r15\n\tmov.l #0x5a5a, r1\n\tsave #3\n\tpopm r1-r15");
    for (int w = 0; w < 3; w++) {
        run3(w, rs[w], 0);
        c3("RSTR R1", w, ev.r[1], w == ROOT ? 0x5a5a : val[w]);
        if (w != ROOT) {
            c3("RSTR USP", w, ev.r[2], val[w]);
            c3("RSTR ACC1", w, ev.r[3], val[w]);
            c3("RSTR FPSW", w, ev.r[5], 0x101);
        }
    }
    SET_CR(fpsw, 0x100);
    for (int w = 0; w < 3; w++) {
        run3(w, sv[w], PSW_PM | PSW_U);
        c3("SAVE in user mode", w, w == ROOT ? ev.n : vecno - 256, 20);
    }
    SET_CR(fpsw, 0x100);
}

static void test_string(void)
{
    group("string instruction: interrupted in the middle (table 5.3)");
    irq_setup(28, 7, NONSECURE);
    R16(CMT0 + 2) = 0x40;
    R16(CMT0 + 4) = 0;
    R16(CMT0 + 6) = 1;                  /* 2 us: SMOVF takes longer */
    R16(CMT0) = 1;
    run3(NONSECURE, nsx_smovf, PSW_I);
    stop_timers();
    check("...vector", vecno, 28);
    check("SMOVF: saved PC is the SMOVF", world_rec.pc,
          (uint32_t)nsx_smovf2);
    check("...something is left in R3", ev.r[3] > 0 && ev.r[3] < 0x8000, 1);
    irq_disable(28);
}

static void test_icum(void)
{
    group("ICUM: access from the wrong alias (15.2.1-15.2.7)");
    irq_setup(27, 3, SECURE);
#define PZ(name, stmt, want) do { \
        R32(BUSERR_OA + 4) = 0xff; stmt; \
        check(name, R32(BUSERR_OA) & 1, want); \
    } while (0)
    PZ("IR27 from NS: error", (void)R8(0x0700601b), 1);
    PZ("IPR3 from NS: error", (void)R8(0x07006303), 1);
    R8(0x070062E0) = 1;
    check("SWINTR from NS: write error", R32(0x8701EB00), 1);
    R32(0x8701EB08) = 1;
    PZ("DTCER27 from NS: error", (void)R8(0x0700611b), 1);
    PZ("IER3 from NS: no error", (void)R8(0x07006203), 0);
    PZ("NMISR from NS: error", (void)R32(0x07006580), 1);
    PZ("PIR0 from NS: error", (void)R8(0x07006800), 1);
    irq_disable(27);
    R32(BUSERR_OA + 4) = 0xff;

    group("PRC4 and the NS alias protect ICU0SAR and PRTZCR");
    R32(0x07018620) = 0;
    check("NS write to PRTZCR", R32(PRTZCR), 1);
    R32(0x070180a0) = 0xffffffff;
    check("NS write to ICU0SAR0", R32(ICU0SAR0), 0);
    check("...no error", R32(BUSERR_OA) & 1, 0);
    R16(PRCR_S) = 0xa500;
    R32(PRTZCR) = 0;
    check("PRC4: PRTZCR", R32(PRTZCR), 1);
    R32(ICU0SAR0) = 0xffffffff;
    check("PRC4: ICU0SAR0", R32(ICU0SAR0), 0);
    R16(PRCR_S) = 0xa513;

    group("group interrupt IL0 (DPFPU) to S (17) and NS (18)");
    for (int d = SECURE; d <= NONSECURE; d++) {
        int vec = d == SECURE ? 17 : 18;

        R32(0x8701804c) = d == NONSECURE;
        irq_setup(vec, 4, d);
        R32(d == SECURE ? 0x87006570 : 0x07006560) = 1;
        __asm__ volatile("mvtdc %0, dpsw\n\tdmov.d #0x3ff00000, drh1\n\t"
                         "dmov.l #0, drl1\n\tdmov.d #0, drh2\n\t"
                         "dmov.l #0, drl2\n\t"
                         "ddiv dr2, dr1, dr3" : : "r"(0x1100));
        run3(SECURE, s_loop, PSW_I);
        if (d == SECURE) {
            local("GROUPIL0_S", SECURE, 17, s_loop, PSW_I, 4);
        } else {
            trans("GROUPIL0_NS", SECURE, EV_WINT + 2, 0x20100,
                  (uint32_t)s_loop, PSW_I, 4);
            check("...BWINM", ev.ivc & 0xff, 18);
        }
        __asm__ volatile("mvtdc %0, decnt\n\tmvtdc %1, dpsw"
                         : : "r"(1), "r"(0x100));
        irq_disable(vec);
    }
    R32(0x8701804c) = 0;
}

static void test_fpu(void)
{
    uint32_t hi, lo;

    group("FPU: destination on an exception (tables 1.4, 1.6, 1.11, 1.13)");
    __asm__ volatile("mvtdc %2, dpsw\n\t"
                     "dmov.d #0x3ff00000, drh1\n\tdmov.d #0, drh2\n\t"
                     "dmov.d #0x40080000, drh3\n\t"
                     "ddiv dr2, dr1, dr3\n\tdmov.l drh3, %0\n\tdmov.l drl3, %1"
                     : "=r"(hi), "=r"(lo) : "r"(0x1100));
    check("DDIV x/0, DEZ = 1: dest unchanged", hi, 0x40080000);
    __asm__ volatile("mvtdc %0, decnt\n\tmvtdc %1, dpsw"
                     : : "r"(1), "r"(0x100));
    __asm__ volatile("dmov.d #0, drh1\n\tdmov.d #0, drh2\n\t"
                     "ddiv dr2, dr1, dr3\n\tdmov.l drh3, %0\n\tdmov.l drl3, %1"
                     : "=r"(hi), "=r"(lo));
    check("DDIV 0/0: QNaN high", hi, 0x7fffffff);
    check("DDIV 0/0: QNaN low", lo, 0xffffffff);
    __asm__ volatile("mvtdc %1, dpsw\n\tdmov.d #0, drh1\n\t"
                     "dmov.l #1, drl1\n\tdmov.d #0x3ff00000, drh2\n\t"
                     "dmov.d #0x40080000, drh3\n\t"
                     "dmul dr2, dr1, dr3\n\tdmov.l drh3, %0"
                     : "=r"(hi) : "r"(0));
    check("DMUL denormal, DDN = 0: dest unchanged", hi, 0x40080000);
    __asm__ volatile("mvfdc dpsw, %0" : "=r"(lo));
    check("...DPSW.DCE", lo >> 7 & 1, 1);
    __asm__ volatile("mvfdc decnt, %0" : "=r"(lo));
    check("...DECNT.EHS (1.11.3, 1.11.3.6)", lo, 0x10001);
    __asm__ volatile("mvtdc %0, decnt\n\tmvtdc %1, dpsw"
                     : : "r"(1), "r"(0x100));
    __asm__ volatile("mov.l #0, %0\n\tfdiv #0, %0" : "=r"(hi));
    check("FDIV 0/0: 7FFFFFFFh", hi, 0x7fffffff);
}

static void test_timers(void)
{
    group("CMT1");
    irq_setup(29, 6, SECURE);
    R16(CMT0 + 8) = 0x40;
    R16(CMT0 + 0xc) = 99;
    R16(CMT0) = 2;
    run3(SECURE, s_loop, PSW_I);
    R16(CMT0) = 0;
    check("CMT1", vecno, 29);
    irq_disable(29);
}

int main(void)
{
    init();
    puts_("RX74M Protect Zone tests: entry\n");
    setup();
    for (int i = 0; i < 288; i++) {
        s_tab[i] = s_vtab[i];
        ns_tab[i] = ns_vtab[i];
    }
    select_world(SECURE);
    TR_SET(intb, s_tab);
    TR_SET(extb, s_tab + 256);
    select_world(NONSECURE);
    TR_SET(intb, ns_tab);
    TR_SET(extb, ns_tab + 256);
    select_world(ROOT);
    test_root_mask();
    test_flat();
    test_fast();
    test_irq();
    test_exceptions();
    test_secure_exc();
    test_trap();
    test_li();
    test_unmask();
    test_banks();
    test_string();
    test_icum();
    test_fpu();
    test_timers();
    test_nmi();
    test_cr();
    done();
}
