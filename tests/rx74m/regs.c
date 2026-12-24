/*
 * RX74M Protect Zone test firmware
 *
 * Registers: attributes, protection, reset. Arithmetic: flags and results of
 * the string, DSP and FPU instructions.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "common.h"

#define NS(a)       ((a) - 0x80000000u)
#define SYSC        0x87019000
#define SWRR        (SYSC + 0x0b0)
#define RSTSR2      (SYSC + 0xa44)
#define SYRSTMSK0   (SYSC + 0xad0)
#define BKR0        (SYSC + 0xd00)
#define BUSOAD      0x8701E000
#define CMTW1       0x87826140
#define SCI0        0x87458000

/* The bus errors of a statement; what the MCU does, not what is in 16.8 */
#define BUSERR(name, want, stmt) do {                                   \
        R32(BUSERR_OA + 4) = 0xff;                                      \
        stmt;                                                           \
        check(name, R32(BUSERR_OA), want);                              \
        R32(BUSERR_OA + 4) = 0xff;                                      \
    } while (0)
static void delay(void)
{
    for (volatile int i = 0; i < 100; i++) {
    }
}

static void test_attributes(void)
{
    uint32_t t;

    /* PSARE31 is for all the GPT channels. */
    R32(PSARE) = 0x8000800e;
    BUSERR("GPT0 is Non-secure", 0, (void)R32(NS(GPT0 + 0x64)));
    BUSERR("GPT15 is Non-secure", 0, (void)R32(NS(GPT0 + 0xf64)));
    BUSERR("GPT1 is not Secure", 1, (void)R32(GPT0 + 0x164));
    R32(PSARE) = 0;

    R32(ICU0SAR0) = 0;
    BUSERR("IPR64", 1, (void)R8(NS(IPR(64))));
    BUSERR("SWINTR", 1, R8(NS(SWINTR)) = 1);
    BUSERR("SLIR144", 1, R16(NS(SLIR144)) = 1);
    BUSERR("IER3: no error", 0, R8(NS(IER(27))) = 0xff);

    /* PRCR_S is only Secure, and protects the clocks. */
    BUSERR("PRCR_S", 1, R16(NS(PRCR_S)) = 0xa500);
    check("... is not changed", R16(PRCR_S), 0x13);
    BUSERR("PRCR_NS", 1, R16(SYSC + 0x3fe) = 0xa500);
    R16(PRCR_S) = 0xa510;
    t = R32(SCKDIVCR);
    R32(SCKDIVCR) = 0x11111111;
    check("PRC0 protects SCKDIVCR", R32(SCKDIVCR), t);
    R16(PRCR_S) = 0xa513;

    /* The bus error registers: BUSSARB */
    (void)R32(0x90000000);
    R32(NS(BUSERR_OA + 4)) = 0xff;
    check("BUSERRCLR is Secure", R32(BUSERR_OA), 1);
    BUSERR("illegal write", 1, R32(0x90000000) = 0);
    BUSERR("reserved peripheral area", 1, (void)R32(0x87100000));

    /* Only a refused write to a RAM is a "bufferable write error". */
    R32(MBWERRCLR) = 1;
    ns_buf[0] = 1;
    BUSERR("RAM write by the wrong alias", 0,
           R32((uint32_t)ns_buf | 0x80000000) = 2);
    check("... MBWERRSTAT", R32(MBWERRSTAT), 1);
    check("... is refused", ns_buf[0], 1);
    R32(MBWERRCLR) = 1;
    check("MBWERRCLR", R32(MBWERRSTAT), 0);

    /* Option setting memory */
    BUSERR("extra MRAM without a function", 1, (void)R32(0x86b00000));
    BUSERR("option setting memory", 0, t = R32(0x86c9f020));
    check("... is blank", t, 0xffffffff);
    check("MRAMSABR: 512 KB, 24 KB", R32(0x86c9f050), 0xecffc21f);
}

static void test_reset_registers(void)
{
    check("PLLCCR", R32(SYSC + 0x0ac), 0x2700);
    check("PLLCCR2", R16(SYSC + 0x04c), 0x0555);
    check("CMWOCR0", R32(CMTW0 + 0x20), 0xffffffff);
    check("FCR", R32(SCI0 + 0x24), 0x1f1f0000);
    check("TDR", R32(SCI0 + 4), 0xffffffff);
}

static void test_group(void)
{
    flush();
    R32(0x870067c4) = 0;                            /* GENAL1_S */
    R32(SCI12 + 8) = 0x10 | 1 << 21;                /* TEIE */
    check("GRPAL1_S, not enabled", R32(0x87006744), 0);
    R32(0x870067c4) = 1 << 6;
    check("GRPAL1_S, enabled", R32(0x87006744), 1 << 6);
    check("IR105", R8(IR(105)), 1);
    R32(0x870067c4) = 0;
    R32(SCI12 + 8) = 0x10;
}

static void test_sci(void)
{
    R32(SCI0 + 0x10) = 0xff04;
    R32(SCI0 + 0x14) = 0x1203 | 1 << 20;            /* FIFO mode */
    R32(SCI0 + 0x24) = 0x001f0000;
    R32(SCI0 + 8) = 0x10;
    check("SISSR.ITEF", R8(SCI0 + 0x1c), 0x10);
    for (int i = 0; i < 25; i++) {
        R8(SCI0 + 4) = 0;
    }
    check("the FIFO has 16 stages", R32(SCI0 + 0x54), 16);
    R32(SCI0 + 8) = 0;

    R16(SLIR144) = 0x289;                           /* TXI of RSCI0 */
    R8(IR(144)) = 0;
    R32(SCI0 + 0x14) = 0x1203;
    R32(SCI0 + 8) = 0x10;
    R32(SCI0 + 8) = 0x10 | 1 << 20;
    check("no TXI by TIE after TE", R8(IR(144)), 0);
    R32(SCI0 + 8) = 0;
    R32(SCI0 + 8) = 0x10 | 1 << 20;
    for (int i = 0; i < 1000 && !R8(IR(144)); i++) {
    }
    check("TXI by TE and TIE", R8(IR(144)), 1);
    R32(SCI0 + 8) = 0;
    R8(IR(144)) = 0;
}

static void start_reference(void)
{
    R16(CMTW0) = 0;
    R16(CMTW0 + 4) = 1 << 13;                       /* PCLKB / 8 */
    R32(CMTW0 + 0x10) = 0;
    R16(CMTW0) = 1;
}

static void test_timers(void)
{
    uint32_t next = 100, n = 0, a, b;

    /* A compare register written while counting must not cost time. */
    R16(CMTW1 + 4) = 1 << 13 | 1 << 6;
    R16(CMTW1 + 8) = 1 << 12;
    R16(CMTW1) = 1;
    start_reference();
    a = R32(CMTW1 + 0x10) - R32(CMTW0 + 0x10);
    do {
        b = R32(CMTW1 + 0x10);
        if (b >= next) {
            next += 100;
            R32(CMTW1 + 0x20) = next;
        }
    } while (b < 50000);
    b = R32(CMTW1 + 0x10) - R32(CMTW0 + 0x10);
    check("CMWOCR0 writes: no drift", b - a + 1 <= 2, 1);
    R16(CMTW1) = 0;

    /* The same with the register which sets the period */
    R16(CMT0 + 2) = 0x40;
    R16(CMT0 + 6) = 99;
    R16(CMT0) = 1;
    start_reference();
    R8(IR(28)) = 0;
    while (R32(CMTW0 + 0x10) < 10000) {
        R16(CMT0 + 6) = 99;
        if (R8(IR(28))) {
            R8(IR(28)) = 0;
            n++;
        }
    }
    R16(CMT0) = 0;
    range("CMCOR writes: no lost interrupt", n, 98, 102);

    /* 16-bit mode with CMWCOR at its reset value */
    R32(CMTW1 + 0x14) = 0xffffffff;
    R16(CMTW1 + 4) = 1 << 9 | 1 << 3;
    R16(CMTW1 + 8) = 0x8000;
    R32(CMTW1 + 0x10) = 0xfff0;
    R8(IR(31)) = 0;
    R16(CMTW1) = 1;
    start_reference();
    while (R32(CMTW0 + 0x10) < 100) {
    }
    range("CMTW in 16-bit mode", R32(CMTW1 + 0x10), 50, 150);
    check("... interrupt", R8(IR(31)), 1);
    R16(CMTW1) = 0;

    /* The buffer of the GPT period */
    R32(0x8742BF10) = 1;
    R32(GPT0) = 0xa500;
    R32(GPT0 + 0x30) = 1;
    R32(GPT0 + 0x64) = 799;
    R32(GPT0 + 0x68) = 1599;
    R32(GPT0 + 0x40) = 1 << 20 | 1 << 1;
    R32(GPT0 + 0x3c) = 0;
    R32(GPT0 + 0x2c) = 1;
    while (!(R32(GPT0 + 0x3c) & 0x40)) {
    }
    check("GTBER.BD[1] = 1: GTPR is kept", R32(GPT0 + 0x64), 799);
    R32(GPT0 + 0x40) = 1 << 20;
    R32(GPT0 + 0x18) = 1u << 31;
    R32(GPT0 + 0x0c) = 1;
    check("GTCLR loads GTPR", R32(GPT0 + 0x64), 1599);
    R32(GPT0 + 0x2c) = 0;

    /* Window start 25 %, end 75 %: the end becomes 0 % */
    R16(WDT + 2) = 0x0010;
    R8(WDT + 6) = 0;
    R8(WDT) = 0;
    R8(WDT) = 0xff;
    while ((R16(WDT + 4) & 0x3fff) > 200) {
    }
    R8(WDT) = 0;
    R8(WDT) = 0xff;
    check("WDT refresh in the window", R16(WDT + 4) & 0x8000, 0);
    check("WDTRR reads FFh", R8(WDT), 0xff);
}

/* insn with R1, R2 and R3; returns O, S, Z and C */
#define STRING(insn, p, v, n, psw) ({                                   \
        uint32_t f_;                                                    \
        __asm__ volatile("mov %1, r1\n\tmov %2, r2\n\tmov %3, r3\n\t"   \
                         "mvtc %4, psw\n\t" insn "\n\tmvfc psw, %0"     \
                         : "=&r"(f_)                                    \
                         : "r"(p), "r"(v), "r"(n), "r"(psw)             \
                         : "r1", "r2", "r3", "cc", "memory");           \
        f_ & 15; })

static uint32_t rmpa_psw, rmpa_acc[3];

/* R6:R5:R4 = hi:mid:lo; RMPA.L with one element, then SATR */
static void rmpa(uint32_t hi, uint32_t mid, uint32_t lo, uint32_t a,
                 uint32_t b)
{
    static volatile uint32_t m[2];

    m[0] = a;
    m[1] = b;
    rmpa_acc[0] = lo;
    rmpa_acc[1] = mid;
    rmpa_acc[2] = hi;
    __asm__ volatile("mov %1, r1\n\tmov %2, r2\n\tmov #1, r3\n\t"
                     "mov.l %3, r14\n\tmov.l [r14], r4\n\t"
                     "mov.l 4[r14], r5\n\tmov.l 8[r14], r6\n\t"
                     "rmpa.l\n\tmvfc psw, %0\n\tsatr\n\t"
                     "mov.l r4, [r14]\n\tmov.l r5, 4[r14]\n\t"
                     "mov.l r6, 8[r14]"
                     : "=&r"(rmpa_psw)
                     : "r"(&m[0]), "r"(&m[1]), "r"(rmpa_acc)
                     : "r1", "r2", "r3", "r4", "r5", "r6", "r14", "memory",
                       "cc");
    rmpa_psw &= 12;
}

static void check_rmpa(const char *name, uint32_t psw, uint32_t hi,
                       uint32_t mid, uint32_t lo)
{
    check(name, rmpa_psw, psw);
    check("... SATR R6", rmpa_acc[2], hi);
    check("... SATR R5", rmpa_acc[1], mid);
    check("... SATR R4", rmpa_acc[0], lo);
}

static void test_strings(void)
{
    static volatile uint32_t ones[20];
    static volatile uint8_t src[40], dst[40];

    for (int i = 0; i < 20; i++) {
        ones[i] = 1;
    }
    check("SUNTIL keeps S and O", STRING("suntil.l", ones, 1, 2, 12), 15);
    check("SUNTIL without a match", STRING("suntil.l", ones, 2, 20, 0), 0);
    check("SWHILE keeps S and O", STRING("swhile.l", ones, 1, 20, 12), 15);
    for (int i = 0; i < 40; i++) {
        src[i] = i + 1;
        dst[i] = 0;
    }
    STRING("smovf", dst, src, 37, 0);
    check("SMOVF: last", dst[36], 37);
    check("SMOVF: end", dst[37], 0);
    src[30] = 0;
    STRING("smovu", dst, src, 40, 0);
    check("SMOVU stops at 0", dst[30] << 8 | dst[31], 32);
    check("SCMPU", STRING("scmpu", dst, src, 40, 0), 3);
    STRING("sstr.b", dst, 0x55, 9, 0);
    check("SSTR", dst[8] << 8 | dst[9], 0x5500 | 10);

    rmpa(0, 0x7fffffff, 0xffffffff, 1, 1);
    check_rmpa("RMPA 2^63", 8, 0, 0x7fffffff, 0xffffffff);
    rmpa(0xffffffff, 0x80000000, 0, 1, 0xffffffff);
    check_rmpa("RMPA -2^63 - 1", 12, 0xffffffff, 0x80000000, 0);
    rmpa(0, 5, 0, 2, 3);
    check_rmpa("RMPA in range", 0, 0, 5, 6);
}

static uint32_t fpsw;

/* insn src, dest with FPSW = fp */
#define FOP(insn, dest, src, fp) ({                                     \
        uint32_t d_ = (dest);                                           \
        SET_CR(fpsw, fp);                                               \
        __asm__ volatile(insn " %1, %0" : "+r"(d_)                      \
                         : "r"((uint32_t)(src)) : "cc");                \
        fpsw = GET_CR(fpsw);                                            \
        d_; })

static void test_fpu(void)
{
    check("FTOI -QNaN", FOP("ftoi", 0, 0xffc00000, 0x100), 0x80000000);
    check("FTOI +QNaN", FOP("ftoi", 0, 0x7fc00000, 0x100), 0x7fffffff);
    check("FTOU -QNaN", FOP("ftou", 0, 0xffc00000, 0x100), 0);
    check("FTOU -1.0", FOP("ftou", 0, 0xbf800000, 0x100), 0);
    check("ROUND -SNaN", FOP("round", 0, 0xff800001, 0x100), 0x80000000);
    check("FMUL 0 * inf", FOP("fmul", 0, 0x7f800000, 0x100), 0x7fffffff);
    check("FMUL underflow", FOP("fmul", 0x00800000, 0x00800000, 0x100), 0);
    check("... FPSW: CU, FU", fpsw, 0xa0000120);
    check("FMUL overflow", FOP("fmul", 0x7f000000, 0x7f000000, 0x100),
          0x7f800000);
    check("... FPSW: CO, CX, FO, FX", fpsw, 0xc8000148);
    check("FADD QNaN + SNaN", FOP("fadd", 0x7fc12345, 0x7f800001, 0x100),
          0x7fc00001);
    check("FADD QNaN + QNaN", FOP("fadd", 0x7fc00001, 0x7fc12345, 0x100),
          0x7fc00001);
    __asm__ volatile("fcmp %0, %1" : : "r"(0x7fc00000), "r"(0) : "cc");
    check("FCMP with QNaN is not invalid", GET_CR(fpsw) & 4, 0);
    SET_CR(fpsw, 0x100);
}

enum { DADD, DMUL, DDIV, DTOI, DTOU, DROUND, DCMPLT };
static uint32_t dpsw, decnt;
static const uint64_t UNCHANGED = 0xdeadbeefdeadbeefull;

/*
 * The operands are not arguments of the function: GCC 14.2.0.202607 reads
 * arguments on the stack 4 bytes too low when it also saves DCMR.
 */
static struct {
    uint64_t src2, src;
    uint32_t dpsw;
} dop_in;

#define dop(op, a, b, dp) ({                                            \
        dop_in.src2 = (a);                                              \
        dop_in.src = (b);                                               \
        dop_in.dpsw = (dp);                                             \
        do_dop(op); })

static uint64_t __attribute__((noinline)) do_dop(int op)
{
    uint64_t src2 = dop_in.src2, src = dop_in.src;
    uint32_t dp = dop_in.dpsw;
    uint32_t lo, hi;

    __asm__ volatile("mvtdc %0, decnt\n\tmvtdc %1, dpsw\n\tmvtdc %2, dpsw"
                     : : "r"(1), "r"(0x100), "r"(dp));
    __asm__ volatile("dmov.l %0, drh1\n\tdmov.l %1, drl1\n\t"
                     "dmov.l %2, drh2\n\tdmov.l %3, drl2\n\t"
                     "dmov.l %4, drh3\n\tdmov.l %4, drl3"
                     : : "r"((uint32_t)(src2 >> 32)), "r"((uint32_t)src2),
                         "r"((uint32_t)(src >> 32)), "r"((uint32_t)src),
                         "r"(0xdeadbeef)
                     : "dr1", "dr2", "dr3");
    switch (op) {
    case DADD:
        __asm__ volatile("dadd dr2, dr1, dr3" : : : "dr3");
        break;
    case DMUL:
        __asm__ volatile("dmul dr2, dr1, dr3" : : : "dr3");
        break;
    case DDIV:
        __asm__ volatile("ddiv dr2, dr1, dr3" : : : "dr3");
        break;
    case DTOI:
        __asm__ volatile("dtoi dr2, dr3" : : : "dr3");
        break;
    case DTOU:
        __asm__ volatile("dtou dr2, dr3" : : : "dr3");
        break;
    case DROUND:
        __asm__ volatile("dround dr2, dr3" : : : "dr3");
        break;
    case DCMPLT:
        __asm__ volatile("dcmplt dr2, dr1");
        break;
    }
    __asm__ volatile("dmov.l drh3, %0\n\tdmov.l drl3, %1\n\t"
                     "mvfdc dpsw, %2\n\tmvfdc decnt, %3"
                     : "=&r"(hi), "=&r"(lo), "=&r"(dpsw), "=&r"(decnt));
    __asm__ volatile("mvtdc %0, decnt" : : "r"(1));
    return (uint64_t)hi << 32 | lo;
}

static void check64(const char *name, uint64_t got, uint64_t want)
{
    check(name, got >> 32, want >> 32);
    check("... low", got, want);
}

static void test_dfpu(void)
{
    const uint64_t one = 0x3ff0000000000000ull, min = 0x0010000000000000ull;
    const uint64_t max = 0x7fe0000000000000ull, nan = 0x7ff8000000000001ull;

    check64("DDIV 1/0, DEZ = 1", dop(DDIV, one, 0, 0x1100), UNCHANGED);
    check("... DPSW: DCZ", dpsw, 0x1110);
    check("... DECNT.EHS", decnt, 0x10001);
    check64("DDIV 1/0", dop(DDIV, one, 0, 0x100), 0x7ff0000000000000ull);
    check64("DDIV 0/0", dop(DDIV, 0, 0, 0x100), 0x7fffffffffffffffull);
    check("... DPSW: DCV, DFV", dpsw, 0x84000104);
    check64("DMUL underflow", dop(DMUL, min, min, 0x100), 0);
    check("... DPSW: DCU, DFU", dpsw, 0xa0000120);
    check64("DMUL underflow, DEU = 1", dop(DMUL, min, min, 0x2100), UNCHANGED);
    check("... DECNT.EHS", decnt, 0x10001);
    check64("DMUL overflow, DEO = 1", dop(DMUL, max, max, 0x900), UNCHANGED);
    check("... DPSW: only DCO", dpsw, 0x908);
    check64("DADD denormal, DDN = 0", dop(DADD, 1, one, 0), UNCHANGED);
    check("... DPSW: DCE", dpsw, 0x80);
    /*
     * The manual only says that this exception cannot be disabled; that it
     * sets EHS is concluded from it.
     */
    check("... DECNT.EHS", decnt, 0x10001);
    check("DTOI -QNaN", dop(DTOI, 0, 0xfff8000000000000ull, 0x100),
          0x80000000);
    check("DTOU -QNaN", dop(DTOU, 0, 0xfff8000000000000ull, 0x100), 0);
    check("DROUND 2.5", dop(DROUND, 0, 0x4004000000000000ull, 0x100), 2);
    check64("DADD QNaN + SNaN", dop(DADD, nan + 4, 0x7ff0000000000001ull,
                                    0x100), nan);
    check64("DADD QNaN + QNaN", dop(DADD, nan, nan + 4, 0x100), nan);
    dop(DCMPLT, nan, one, 0x100);
    check("DCMPLT with QNaN is not invalid", dpsw, 0x100);
    __asm__ volatile("mvtdc %0, dpsw" : : "r"(0x100));
}

/* insn src, src2, a1 with a start value; checks the guard, high, low bits */
#define DSP(name, insn, a, b, gu0, hi0, lo0, gu, hi, lo) do {           \
        uint32_t g_, h_, l_;                                            \
        __asm__ volatile("mvtachi %5, a1\n\tmvtaclo %6, a1\n\t"         \
                         "mvtacgu %7, a1\n\t" insn "\n\t"               \
                         "mvfacgu #0, a1, %0\n\tmvfachi #0, a1, %1\n\t" \
                         "mvfaclo #0, a1, %2"                           \
                         : "=&r"(g_), "=&r"(h_), "=&r"(l_)              \
                         : "r"(a), "r"(b), "r"(hi0), "r"(lo0),          \
                           "r"(gu0));                                   \
        check(name, h_, hi);                                            \
        check("... low", l_, lo);                                       \
        check("... guard", g_, gu);                                     \
    } while (0)

static void test_dsp(void)
{
    const uint32_t a = 0x00020003, b = 0xfffb0007;

    DSP("MULHI", "mulhi %3, %4, a1", a, b, 9, 9, 9, -1u, -1u, 0xfff60000);
    DSP("MULLO", "mullo %3, %4, a1", a, b, 9, 9, 9, 0, 0, 0x150000);
    DSP("MULLH", "mullh %3, %4, a1", a, b, 9, 9, 9, -1u, -1u, 0xfff10000);
    DSP("MACLH", "maclh %3, %4, a1", a, b, 0, 0, 0, -1u, -1u, 0xfff10000);
    DSP("MSBHI", "msbhi %3, %4, a1", a, b, 0, 0, 0, 0, 0, 0xa0000);
    DSP("MSBLO", "msblo %3, %4, a1", a, b, 0, 0, 0, -1u, -1u, 0xffeb0000);
    DSP("MSBLH", "msblh %3, %4, a1", a, b, 0, 0, 0, 0, 0, 0xf0000);
    DSP("MACLO to the guard", "maclo %3, %4, a1", a, b, 0, 0x7fffffff, -1u,
        0, 0x80000000, 0x14ffff);
    DSP("RACL #1", "racl #1, a1", 0, 0, 0, 0x3fffffff, 0x80000000, 0,
        0x7fffffff, 0);
    DSP("RDACL #1", "rdacl #1, a1", 0, 0, 0, 0, -1u, 0, 1, 0);
    DSP("RDACW #1", "rdacw #1, a1", 0, 0, 0xff, 0xffffbfff, 0, -1u,
        0xffff8000, 0);
}

/* The resets; the main memory keeps the state. */
static void next_reset(uint32_t magic)
{
    flush();
    boot_magic = magic;
}

int main(void)
{
    uint32_t boot = boot_magic;

    init();
    boot_magic = 0;
    switch (boot) {
    case 0x1111:
        check("SYRSTMSK0.SWMASK", 1, 0);
        break;
    case 0x2222:
        check("PRC1 protects SWRR", 1, 0);
        break;
    case 0x3333:
        check("BWERROAD is only for RAM writes", 1, 0);
        break;
    case 0x4444:
        check("reset by a bus error", R16(RSTSR1), 1 << 10);
        check("... keeps BUSERRSTAT", R32(BUSERR_OA), 1);
        check("... keeps CWSF", R8(RSTSR2), 1);
        check("... keeps BKR0", R8(BKR0), 0x5a);
        check("... restores CMWCOR", R32(CMTW0 + 0x14), 0xffffffff);
        done();
    default:
        passed = failed = 0;
        puts_("RX74M Protect Zone tests: registers and arithmetic\n");
        test_reset_registers();
        setup();
        test_attributes();
        test_group();
        test_sci();
        test_timers();
        test_strings();
        test_fpu();
        test_dfpu();
        test_dsp();

        next_reset(0x1111);
        R16(PRCR_S) = 0xa533;
        R8(SYRSTMSK0) = 4;
        R16(SWRR) = 0xa501;
        delay();
        check("SYRSTMSK0: no flag", R16(RSTSR1), 0);
        R8(SYRSTMSK0) = 0;
        break;
    }
    next_reset(0x2222);
    R16(PRCR_S) = 0xa511;
    R16(SWRR) = 0xa501;
    delay();
    R16(PRCR_S) = 0xa513;

    next_reset(0x3333);
    R16(BUSOAD) = 4;
    R32(0x90000000) = 0;
    delay();
    R32(BUSERR_OA + 4) = 0xff;

    R8(RSTSR2) = 1;
    R8(BKR0) = 0x5a;
    next_reset(0x4444);
    R16(BUSOAD) = 2;                    /* does not need BUSINTEN */
    (void)R32(0x90000000);
    delay();
    boot_magic = 0;
    check("SLERROAD = 1 is a reset", 0, 1);
    done();
}
