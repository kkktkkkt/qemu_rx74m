/*
 * Renesas RX74M MCU (R7F574M, RXv3E core with Protect Zone)
 *
 * Reference: RX74M Group User's Manual: Hardware (R01UH1055).
 *
 * Bit 31 of an address selects the Secure (1) or Non-secure (0) alias. The
 * security attribution unit in the CPU (target/rx) decides which alias a
 * world may use. This file decides which alias a memory or a peripheral
 * answers to. An access through the wrong alias is ignored and recorded as
 * a bus error, like on the MCU.
 *
 * shortcut: peripherals without a model are plain storage and are not
 * checked against PSAR/MSTPCR; the MPU registers are storage only. Model them
 * when a guest depends on them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "cpu.h"
#include "elf.h"
#include "exec/cputlb.h"
#include "hw/char/renesas_sci_b.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/intc/rx_icum.h"
#include "hw/timer/rx74m_timer.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"

#define ALIAS_S             0x80000000

#define LRAM_BASE           0x00000000
#define LRAM_SIZE           (128 * KiB)     /* each of LRAM0, LRAM1 */
#define SRAM_BASE           0x02000000
#define SRAM0_SIZE          (1 * MiB)
#define SRAM1_SIZE          (512 * KiB)
#define DMRAM_BASE          0x06900000
#define DMRAM_SIZE          (48 * KiB)
#define CMRAM_BASE          0x7ff00000
#define CMRAM_SIZE          (1 * MiB)

#define CPU_REGS_BASE       0x01000000
#define CPU_REGS_SIZE       0x11000
#define A_SAU               0x00400
#define A_CACHE_IFCAFCT     0x10004
#define A_CACHE_OACAFCT     0x10044

#define PERIPH_BASE         0x07000000
#define PERIPH_SIZE         0x01000000

/* Offsets from PERIPH_BASE */
#define A_ICUM              0x006000
#define A_CPSCU             0x018000
#define   A_ICUSARB         (A_CPSCU + 0x044)
#define   A_ICUSARD         (A_CPSCU + 0x04c)
#define   A_ICU0SAR         (A_CPSCU + 0x0a0)
#define   A_SRAMSABAR0      (A_CPSCU + 0x400)
#define   A_SRAMSABAR1      (A_CPSCU + 0x404)
#define   A_LRMSABAR0       (A_CPSCU + 0x508)
#define   A_LRMSABAR1       (A_CPSCU + 0x50c)
#define   A_BUSSARB         (A_CPSCU + 0x104)
#define   A_ICUNSACR        (A_CPSCU + 0x604)
#define   A_PRTZCR          (A_CPSCU + 0x620)
#define   CPSCU_SIZE        0x1000
#define A_SYSTEM            0x019000
#define   A_SCKDIVCR        (A_SYSTEM + 0x020)
#define   A_SCKSCR          (A_SYSTEM + 0x026)
#define   A_PLLCR           (A_SYSTEM + 0x02a)
#define   A_MOSCCR          (A_SYSTEM + 0x032)
#define   A_HOCOCR          (A_SYSTEM + 0x036)
#define   A_OSCSF           (A_SYSTEM + 0x03c)
#define   A_SCICKDIVCR      (A_SYSTEM + 0x054)
#define   A_SCICKCR         (A_SYSTEM + 0x055)
#define   A_GPTCKDIVCR      (A_SYSTEM + 0x05c)
#define   A_GPTCKCR         (A_SYSTEM + 0x05d)
#define   A_PLL2CR          (A_SYSTEM + 0x04a)
#define   A_PLLCCR2         (A_SYSTEM + 0x04c)
#define   A_PLL2CCR2        (A_SYSTEM + 0x04e)
#define   A_PLLCCR          (A_SYSTEM + 0x0ac)
#define   A_SWRR            (A_SYSTEM + 0x0b0)
#define   A_RSTSR1          (A_SYSTEM + 0x0c0)
#define   A_PLL2CCR         (A_SYSTEM + 0x0c8)
#define   A_PDCTRESWM       (A_SYSTEM + 0x118)
#define   A_RSTSAR          (A_SYSTEM + 0x3c4)
#define   A_PRCR_S          (A_SYSTEM + 0x3fa)
#define   A_PRCR_NS         (A_SYSTEM + 0x3fe)
#define   A_RSTSR0          (A_SYSTEM + 0xa40)
#define   A_RSTSR2          (A_SYSTEM + 0xa44)
#define   A_SYRSTMSK0       (A_SYSTEM + 0xad0)
#define   A_BKR             (A_SYSTEM + 0xd00)
#define   BKR_SIZE          0x80
#define A_BUS               0x01d000
#define   A_BUSOAD          (A_BUS + 0x1000)
#define   A_BUSERR          (A_BUS + 0x1800)
#define   A_BUSERR_END      (A_BUSERR + 13 * 0x10)
#define   A_MBWERRSTAT      (A_BUS + 0x1b00)
#define   A_MBWERRCLR       (A_BUS + 0x1b08)
#define A_MRAM              0x09c000
#define   A_MRCFREQ         (A_MRAM + 0x004)
#define   A_MREFREQ         (A_MRAM + 0x008)
#define A_GPT               0x42c000
#define A_GPT_GTCLK         0x42bf10
#define A_SCI_B             0x458000
#define A_RTC               0x802000
#define   A_RTC_RCR2        (A_RTC + 0x024)
#define A_IWDT              0x802200
#define A_WDT               0x802600
#define A_MSTP              0x803000
#define A_PSCU              0x804000
#define   A_PSARB           (A_PSCU + 0x004)
#define   A_PSARE           (A_PSCU + 0x010)
#define   A_PSARF           (A_PSCU + 0x040)
#define   PSCU_SIZE         0x100
#define   A_CMSAMON         (A_PSCU + 0x030)
#define   A_DMSAMON         (A_PSCU + 0x034)
#define   A_DLMMON          (A_PSCU + 0x038)
#define A_CMT               0x826000
#define A_CMTW              0x826100

/* The option setting memory and the rest of the extra MRAM */
#define EMRAM_BASE          0x06b00000
#define EMRAM_SIZE          0x00500000
#define A_MRAMSABR          0x0019f050      /* from EMRAM_BASE */

/* BUSERRb index; every access of the CPU is recorded as an operand access */
#define BUS_MASTER_CPU0OA   1
#define BUSERR_SLERR        BIT(0)
#define BUSOAD_SLERROAD     BIT(1)
#define BUSOAD_BWERROAD     BIT(2)

#define RSTSR1_IWDTRF       BIT(0)
#define RSTSR1_WDT0RF       BIT(1)
#define RSTSR1_SWRF         BIT(2)
#define RSTSR1_BUSRF        BIT(10)

#define VEC_CMI0            28
#define VEC_CMWI0           30
#define VEC_IWUNI           95
#define VEC_WUNI            96
#define EVENT_CMI2          0x080
#define EVENT_CMTW0_OCI0    0x090
#define EVENT_GPT0_OVF      0x107
#define EVENT_RSCI0_RXI     0x288

#define NR_SCI              13
#define SCI_CONSOLE         12

/* EK-RX74M: a 24 MHz crystal and a 32.768 kHz one */
#define XTAL_HZ             24000000
/* The HOCO frequency of blank option setting memory (OFS1.HOCOFRQ0 = 111b) */
#define HOCO_HZ             48000000
#define MOCO_HZ             8000000
#define LOCO_HZ             32768
#define SOSC_HZ             32768

#define TYPE_RX74M_MACHINE MACHINE_TYPE_NAME("rx74m")
OBJECT_DECLARE_SIMPLE_TYPE(RX74MMachineState, RX74M_MACHINE)

/* A memory of which one part answers to each alias */
typedef struct SplitMemory {
    MemoryRegion mem;
    MemoryRegion part[2][2];    /* bank, [0] Secure or [1] Non-secure */
} SplitMemory;

typedef struct AliasView {
    RX74MMachineState *s;
    bool ns;
    MemoryRegion background;
    MemoryRegion cpu_regs;
    MemoryRegion periph;
} AliasView;

struct RX74MMachineState {
    MachineState parent_obj;

    RXCPU cpu;
    RXICUMState icum;
    RX74MTimerState timer;
    RenesasSCIBState sci[NR_SCI];

    SplitMemory cmram, dmram, sram, lram;
    MemoryRegion emram;
    MemoryRegion emram_window[13];
    AliasView view[2];          /* [0] Secure, [1] Non-secure */

    /* The peripherals, addressed by the offset from PERIPH_BASE */
    MemoryRegion periph_bus;
    MemoryRegion storage;
    AddressSpace periph_as;
    uint8_t *periph_regs;
    uint8_t cpu_regs[CPU_REGS_SIZE];

    uint16_t rstsr1;            /* survives a reset */
    uint16_t reset_cause;       /* flag of the reset which is requested */
    bool booted;                /* the power-on reset is over */
    uint32_t sabar[4];          /* what the memory map shows now */

    uint8_t cms;
    uint8_t dms;
};

static uint32_t reg32(RX74MMachineState *s, uint32_t off)
{
    return ldl_le_p(&s->periph_regs[off]);
}

static uint16_t reg16(RX74MMachineState *s, uint32_t off)
{
    return lduw_le_p(&s->periph_regs[off]);
}

/* cause is the flag in RSTSR1 */
static void rx74m_reset_request(RX74MMachineState *s, uint16_t cause)
{
    /* SYRSTMSK0 has the same bits, but the bus error is b7. */
    uint8_t mask = cause == RSTSR1_BUSRF ? BIT(7) : cause;

    if (s->periph_regs[A_SYRSTMSK0] & mask) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m: reset masked by SYRSTMSK0\n");
        return;
    }
    s->rstsr1 |= cause;
    s->reset_cause = cause;
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

/* Bus error monitor (manual 16.8) */

static void buserr_update(RX74MMachineState *s)
{
    bool level = reg32(s, A_MBWERRSTAT);

    for (uint32_t off = A_BUSERR; off < A_BUSERR_END; off += 0x10) {
        level |= s->periph_regs[off] && (s->periph_regs[off + 8] & 1);
    }
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->icum), 16), level);
    qemu_set_irq(qdev_get_gpio_in_named(DEVICE(&s->icum), "nmi",
                                        RX_ICUM_NMI_BUS), level);
}

/*
 * The RX74M records the errors of the CPU as SLERRSTAT, illegal addresses
 * included; only a refused write to a RAM goes to MBWERRSTAT. A reset by
 * BUSOAD does not depend on BUSINTEN. (Tested on the MCU; the manual allows
 * other combinations.)
 */
static void buserr_record(RX74MMachineState *s, bool ram_write)
{
    uint32_t off = ram_write ? A_MBWERRSTAT
                             : A_BUSERR + BUS_MASTER_CPU0OA * 0x10;

    s->periph_regs[off] |= BUSERR_SLERR;
    if (reg16(s, A_BUSOAD) & (ram_write ? BUSOAD_BWERROAD : BUSOAD_SLERROAD)) {
        rx74m_reset_request(s, RSTSR1_BUSRF);
    } else {
        buserr_update(s);
    }
}

/* Is there something at this address, bit 31 aside? */
static bool address_exists(hwaddr addr)
{
    addr &= ~(hwaddr)ALIAS_S;
    return addr < LRAM_BASE + 2 * LRAM_SIZE ||
           (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM0_SIZE + SRAM1_SIZE) ||
           (addr >= DMRAM_BASE && addr < DMRAM_BASE + DMRAM_SIZE) ||
           addr >= CMRAM_BASE;
}

/* A write which the CPU does not wait for ("bufferable") */
static bool is_ram(hwaddr addr)
{
    addr &= ~(hwaddr)ALIAS_S;
    return addr < LRAM_BASE + 2 * LRAM_SIZE ||
           (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM0_SIZE + SRAM1_SIZE);
}

static void background_error(AliasView *v, hwaddr addr, bool write,
                             MemTxAttrs attrs)
{
    addr |= v->ns ? 0 : ALIAS_S;
    if (attrs.debug) {
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "rx74m: %s at 0x%08x: %s\n",
                  write ? "write" : "read", (uint32_t)addr,
                  address_exists(addr) ? "wrong security attribute"
                                       : "illegal address");
    buserr_record(v->s, write && is_ram(addr));
}

static MemTxResult background_read(void *opaque, hwaddr addr, uint64_t *data,
                                   unsigned size, MemTxAttrs attrs)
{
    background_error(opaque, addr, false, attrs);
    *data = 0;
    return MEMTX_ERROR;
}

static MemTxResult background_write(void *opaque, hwaddr addr, uint64_t data,
                                    unsigned size, MemTxAttrs attrs)
{
    background_error(opaque, addr, true, attrs);
    return MEMTX_ERROR;
}

static const MemoryRegionOps background_ops = {
    .read_with_attrs = background_read,
    .write_with_attrs = background_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

/* Memory map */

static void split_init(RX74MMachineState *s, SplitMemory *m, const char *name,
                       uint64_t size, bool rom)
{
    MemoryRegion *sysmem = get_system_memory();

    if (rom) {
        memory_region_init_rom(&m->mem, NULL, name, size, &error_fatal);
    } else {
        memory_region_init_ram(&m->mem, NULL, name, size, &error_fatal);
    }
    for (int bank = 0; bank < 2; bank++) {
        for (int ns = 0; ns < 2; ns++) {
            g_autofree char *n = g_strdup_printf("%s.%d-%s", name, bank,
                                                 ns ? "ns" : "s");
            MemoryRegion *mr = &m->part[bank][ns];

            memory_region_init_alias(mr, OBJECT(s), n, &m->mem, 0, size);
            memory_region_set_enabled(mr, false);
            memory_region_add_subregion(sysmem, 0, mr);
        }
    }
}

/* Show the range [start, end) of a memory at one of its aliases only. */
static void split_map(SplitMemory *m, int bank, bool ns, hwaddr base,
                      hwaddr start, hwaddr end)
{
    MemoryRegion *mr = &m->part[bank][ns];

    memory_region_set_enabled(mr, false);
    if (start < end) {
        memory_region_set_size(mr, end - start);
        memory_region_set_alias_offset(mr, start);
        memory_region_set_address(mr, (ns ? 0 : ALIAS_S) + base + start);
        memory_region_set_enabled(mr, true);
    }
}

static void rx74m_update_memory_map(RX74MMachineState *s)
{
    static const uint32_t regs[] = {
        A_SRAMSABAR0, A_SRAMSABAR1, A_LRMSABAR0, A_LRMSABAR1,
    };
    static const struct {
        uint32_t start, size;
    } banks[] = {
        { 0, SRAM0_SIZE }, { SRAM0_SIZE, SRAM1_SIZE },
        { 0, LRAM_SIZE }, { LRAM_SIZE, LRAM_SIZE },
    };
    bool changed = false;

    for (int i = 0; i < ARRAY_SIZE(regs); i++) {
        changed |= s->sabar[i] != reg32(s, regs[i]);
        s->sabar[i] = reg32(s, regs[i]);
    }
    if (!changed) {
        return;
    }

    memory_region_transaction_begin();
    for (int i = 0; i < ARRAY_SIZE(banks); i++) {
        SplitMemory *m = i < 2 ? &s->sram : &s->lram;
        uint32_t base = i < 2 ? SRAM_BASE : LRAM_BASE;
        uint32_t start = banks[i].start, end = start + banks[i].size;
        /*
         * The boundary is an offset from the start of SRAM0 for both SRAMs,
         * but from the start of each LRAM.
         */
        uint32_t limit = s->sabar[i] + (i == 3 ? LRAM_SIZE : 0);

        limit = MIN(MAX(limit, start), end);
        split_map(m, i % 2, false, base, start, limit);
        split_map(m, i % 2, true, base, limit, end);
    }
    memory_region_transaction_commit();
}

/* Clock generation circuit */

static uint32_t pll_hz(RX74MMachineState *s, uint32_t ccr_off,
                       uint32_t ccr2_off, int output)
{
    uint32_t ccr = reg32(s, ccr_off);
    int odiv = extract32(reg16(s, ccr2_off), output * 4, 4);
    uint32_t src = extract32(ccr, 4, 1) ? HOCO_HZ : XTAL_HZ;
    int nf = extract32(ccr, 6, 2);
    /* The multiplier in 1/6: the fraction is 0, 1/3, 2/3 or 1/2. */
    uint32_t mul6 = (extract32(ccr, 8, 9) + 1) * 6 + (nf == 3 ? 3 : nf * 2);
    uint64_t hz = (uint64_t)src * mul6 / 6 / (extract32(ccr, 0, 2) + 1);

    /* 9 is the divider 1.5 */
    return odiv == 9 ? hz * 2 / 3 : hz / (odiv + 1);
}

/* The clock sources, numbered as in SCKSCR.CKSEL and xxCKCR.xxCKSEL */
static uint32_t clock_source_hz(RX74MMachineState *s, int source)
{
    switch (source) {
    case 0:
        return HOCO_HZ;
    case 1:
        return MOCO_HZ;
    case 2:
        return LOCO_HZ;
    case 3:
        return XTAL_HZ;
    case 4:
        return SOSC_HZ;
    case 5:
        return pll_hz(s, A_PLLCCR, A_PLLCCR2, 0);
    case 6:
        return pll_hz(s, A_PLL2CCR, A_PLL2CCR2, 0);
    case 7:
    case 8:
        return pll_hz(s, A_PLLCCR, A_PLLCCR2, source - 6);
    case 9:
    case 10:
        return pll_hz(s, A_PLL2CCR, A_PLL2CCR2, source - 8);
    default:
        return 0;
    }
}

/* A peripheral clock with its own xxCKCR and xxCKDIVCR */
static uint32_t periph_clock_hz(RX74MMachineState *s, uint32_t ckcr_off,
                                uint32_t ckdivcr_off)
{
    static const uint8_t divider[16] = {
        1, 2, 4, 6, 8, 3, 5, 10, 16, 32, 1, 1, 1, 1, 1, 1,
    };

    return clock_source_hz(s, s->periph_regs[ckcr_off] & 0xf) /
           divider[s->periph_regs[ckdivcr_off] & 0xf];
}

static void rx74m_update_clocks(RX74MMachineState *s)
{
    static const uint8_t divider[16] = {
        1, 2, 4, 8, 16, 32, 64, 128, 3, 6, 12, 24, 1, 1, 1, 1,
    };
    uint32_t hz = clock_source_hz(s, s->periph_regs[A_SCKSCR] & 7);
    uint32_t sckdivcr = reg32(s, A_SCKDIVCR);
    uint32_t sci_hz = periph_clock_hz(s, A_SCICKCR, A_SCICKDIVCR);
    /* GTCLKCR.BPEN: GPT counts on PCLKD (1) or GPTCLK (0). */
    uint32_t gpt_hz = reg32(s, A_GPT_GTCLK) & 1 ?
                      hz / divider[extract32(sckdivcr, 0, 4)] :
                      periph_clock_hz(s, A_GPTCKCR, A_GPTCKDIVCR);

    rx74m_timer_set_clocks(&s->timer,
                           hz / divider[extract32(sckdivcr, 8, 4)], gpt_hz);
    for (int ch = 0; ch < NR_SCI; ch++) {
        s->sci[ch].clk_hz = sci_hz;
    }
}

/* Security attributes */

static bool sci_is_ns(RX74MMachineState *s, int ch)
{
    return extract32(reg32(s, A_PSARB), ch == 12 ? 0 : 31 - ch, 1);
}

static void rx74m_update_security(RX74MMachineState *s)
{
    RXICUMState *icum = &s->icum;

    for (int i = 0; i < ARRAY_SIZE(icum->icu0sar); i++) {
        icum->icu0sar[i] = reg32(s, A_ICU0SAR + i * 4);
    }
    icum->nmicr_ns = reg32(s, A_ICUSARB) & 1;
    icum->nmi_ns = reg32(s, A_ICUSARB) & 2;
    icum->nsace = reg32(s, A_ICUNSACR) & 1;
    icum->prtzc = reg32(s, A_PRTZCR) & 1;
    icum->group_ns[RX_ICUM_GRP_IL0] = reg32(s, A_ICUSARD) & 1;
    icum->group_ns[RX_ICUM_GRP_AL0] = 0;
    icum->group_ns[RX_ICUM_GRP_AL1] = 0;
    for (int ch = 0; ch < NR_SCI; ch++) {
        if (sci_is_ns(s, ch)) {
            icum->group_ns[RX_ICUM_GRP_AL0 + ch / 10] |= 7 << (ch % 10 * 3);
        }
    }
    rx_icum_update(icum);
    rx74m_update_memory_map(s);
}

/* Manual table 16.29 */
static bool periph_reserved(hwaddr off)
{
    return off < 0x006000 || (off >= 0x008000 && off < 0x010000) ||
           (off >= 0x012000 && off < 0x018000) ||
           (off >= 0x01b000 && off < 0x01c000) ||
           (off >= 0x01f000 && off < 0x080000) ||
           (off >= 0x0a0000 && off < 0x400000);
}

/* Does this peripheral answer to this alias? */
static bool periph_visible(RX74MMachineState *s, hwaddr off, bool ns)
{
    uint32_t sar, bit;

    switch (off) {
    case A_CMT ... A_CMT + 0xf:
        sar = A_PSARF, bit = 15;
        break;
    case A_CMT + 0x10 ... A_CMT + 0x1f:
        sar = A_PSARF, bit = 14;
        break;
    case A_CMTW ... A_CMTW + 0x3f:
        sar = A_PSARF, bit = 13;
        break;
    case A_CMTW + 0x40 ... A_CMTW + 0x7f:
        sar = A_PSARF, bit = 12;
        break;
    case A_GPT ... A_GPT + RX74M_NR_GPT * 0x100 - 1:
        sar = A_PSARE, bit = 31;        /* all the channels */
        break;
    case A_BUSOAD ... A_BUSOAD + 7:
    case A_MBWERRCLR ... A_MBWERRCLR + 3:
        sar = A_BUSSARB, bit = 0;
        break;
    case A_BUSERR ... A_BUSERR_END - 1:
        if ((off & 0xf) < 4) {
            return true;                /* BUSERRSTAT */
        }
        sar = A_BUSSARB, bit = 0;
        break;
    case A_RSTSR0:
        sar = A_RSTSAR, bit = 0;
        break;
    case A_RSTSR1 ... A_RSTSR1 + 1:
        sar = A_RSTSAR, bit = 1;
        break;
    case A_RSTSR2:
        sar = A_RSTSAR, bit = 2;
        break;
    case A_SWRR ... A_SWRR + 1:
        sar = A_RSTSAR, bit = 5;
        break;
    case A_PRCR_S ... A_PRCR_S + 1:
        return !ns;
    case A_PRCR_NS ... A_PRCR_NS + 1:
        return ns;
    case A_SYRSTMSK0:
        return !ns;
    case A_GPT_GTCLK ... A_GPT_GTCLK + 3:
        sar = A_PSARE, bit = 15;
        break;
    case A_WDT ... A_WDT + 0xf:
        sar = A_PSARE, bit = 1;
        break;
    case A_IWDT ... A_IWDT + 0xf:
        sar = A_PSARE, bit = 2;
        break;
    case A_RTC ... A_RTC + 0xff:
        sar = A_PSARE, bit = 3;
        break;
    case A_SCI_B ... A_SCI_B + NR_SCI * RENESAS_SCI_B_SIZE - 1:
        return sci_is_ns(s, (off - A_SCI_B) / RENESAS_SCI_B_SIZE) == ns;
    default:
        return true;
    }
    return extract32(reg32(s, sar), bit, 1) == ns;
}

/*
 * The bit of PRCR_S or PRCR_NS which has to be 1 to write this register,
 * or -1. Manual table 13.1
 */
static int protect_bit(hwaddr off)
{
    switch (off) {
    case A_CPSCU ... A_CPSCU + CPSCU_SIZE - 1:
    case A_PSCU ... A_CMSAMON - 1:
    case A_DLMMON + 4 ... A_PSCU + PSCU_SIZE - 1:
    case A_SYSTEM + 0x3b0 ... A_SYSTEM + 0x3eb:
        return 4;
    case A_SYSTEM ... A_SYSTEM + 0x3af:
    case A_SYSTEM + 0x3ec ... A_SYSTEM + 0xfff:
        break;
    default:
        return -1;
    }
    switch (off - A_SYSTEM) {
    case 0x020 ... 0x026:       /* SCKDIVCR, SCKDIVCR2, SCKSCR */
    case 0x02a:                 /* PLLCR */
    case 0x030 ... 0x03a:       /* BCKCR to FLLCR2 */
    case 0x03e ... 0x041:       /* CKOCR, OSTDCR, OSTDSR */
    case 0x04a ... 0x062:       /* PLL2CR to HOCOUTCR */
    case 0x06c ... 0x084:       /* USBCKDIVCR to MOCOSCR */
    case 0x0a2:                 /* MOSCWTCR */
    case 0x0ac ... 0x0af:       /* PLLCCR */
    case 0x0c8 ... 0x0cb:       /* PLL2CCR */
    case 0x0d4 ... 0x0df:       /* BCKADIVCR to DSMIFCKCR */
    case 0x400 ... 0x402:       /* LOCOCR, LOCOUTCR */
    case 0xa50:                 /* MOMCR */
    case 0xc00 ... 0xc05:       /* SOSCCR to SOSTDSR */
        return 0;
    case 0x006 ... 0x007:       /* SYSCR0 */
    case 0x00c ... 0x014:       /* SBYCR, VSCR */
    case 0x0b0 ... 0x0b1:       /* SWRR */
    case 0x104 ... 0x143:       /* PGSCR to PDRAMSCR2 */
    case 0x214 ... 0x21b:       /* PSSTCRn */
    case 0xa00 ... 0xa34:       /* DPSBYCR to DPSIEGR3 */
    case 0xa88 ... 0xab8:       /* VBATTCR1 to DCCR */
    case 0xaf4:                 /* LDOECR */
    case 0xb04 ... 0xb0c:       /* PLL1LDOCR to HOCOLDOCR */
    case 0xb40 ... 0xb50:       /* DPSIER4 to DPSIEGR4 */
    case 0xc40 ... 0xd7f:       /* battery backup */
        return 1;
    case 0x0e0 ... 0x0e3:       /* PVD1CR1 to PVD2SR */
    case 0xa58 ... 0xa84:       /* PVD1CMPCR to VBATTMCR */
    case 0xb20 ... 0xb34:       /* PVD1FCR to PVDLR */
        return 3;
    case 0xad0 ... 0xae0:       /* SYRSTMSK0 to TEMPRLR */
        return 5;
    default:
        return -1;
    }
}

/* The registers which are not in another device */

/* xxCKCR: SRDY (b7) follows SREQ (b6) */
static bool is_clock_switch(hwaddr off)
{
    switch (off - A_SYSTEM) {
    case 0x55: case 0x57: case 0x5b: case 0x5d:
    case 0x74 ... 0x78:
    case 0xda ... 0xdf:
        return true;
    default:
        return false;
    }
}

static uint8_t storage_read_byte(RX74MMachineState *s, hwaddr off)
{
    uint8_t *r = s->periph_regs;

    if (is_clock_switch(off)) {
        return (r[off] & 0x7f) | (r[off] & 0x40) << 1;
    }
    switch (off) {
    case A_OSCSF:
        /* Every oscillator is stable as soon as it runs. */
        return (!(r[A_HOCOCR] & 1)) | !(r[A_MOSCCR] & 1) << 3 |
               !(r[A_PLLCR] & 1) << 5 | !(r[A_PLL2CR] & 1) << 6;
    case A_PDCTRESWM:
        /* PDDE; PDPGSF follows it, and PDCSF (busy) is 0 */
        return (r[off] & 1) | (r[off] & 1) << 7;
    case A_RSTSR1:
    case A_RSTSR1 + 1:
        return s->rstsr1 >> ((off - A_RSTSR1) * 8);
    case A_PRCR_S + 1:
    case A_PRCR_NS + 1:
        return 0;               /* PRKEY */
    case A_MRCFREQ + 2 ... A_MRCFREQ + 3:
    case A_MREFREQ + 2 ... A_MREFREQ + 3:
        return 0;               /* KEY */
    case A_RTC_RCR2:
        return r[off] & ~2;     /* RESET has completed. */
    default:
        return r[off];
    }
}

static MemTxResult storage_read(void *opaque, hwaddr off, uint64_t *data,
                                unsigned size, MemTxAttrs attrs)
{
    RX74MMachineState *s = opaque;

    *data = 0;
    for (int i = 0; i < size; i++) {
        *data |= (uint64_t)storage_read_byte(s, off + i) << (i * 8);
    }
    return MEMTX_OK;
}

static MemTxResult storage_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size, MemTxAttrs attrs)
{
    RX74MMachineState *s = opaque;
    bool ns = !attrs.secure;
    uint8_t *reg = &s->periph_regs[off];
    int prc = protect_bit(off);

    /*
     * PRC4 is only in PRCR_S, and protects registers which Non-secure can
     * read but not write. This is not a bus error.
     */
    if (prc >= 0 &&
        ((ns && prc == 4) ||
         !extract32(s->periph_regs[ns ? A_PRCR_NS : A_PRCR_S], prc, 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m: %s write to 0x%08x ignored: "
                      "protected by PRCR.PRC%d\n",
                      ns ? "Non-secure" : "Secure",
                      (uint32_t)(PERIPH_BASE + off), prc);
        return MEMTX_OK;
    }

    switch (off) {
    case A_PRCR_S:
    case A_PRCR_NS:
        if (size == 2 && val >> 8 == 0xa5) {
            stw_le_p(reg, val & 0xff);
        }
        return MEMTX_OK;
    case A_SWRR:
        if (size == 2 && val == 0xa501) {
            rx74m_reset_request(s, RSTSR1_SWRF);
        }
        return MEMTX_OK;
    case A_RSTSR1:
    case A_RSTSR1 + 1:
        /* The flags are cleared by writing 0. */
        s->rstsr1 &= deposit32(~0u, (off - A_RSTSR1) * 8, size * 8, val);
        return MEMTX_OK;
    case A_RSTSR2:
        *reg |= val & 1;        /* CWSF can only be set. */
        return MEMTX_OK;
    case A_CMSAMON ... A_DLMMON + 3:
    case A_MBWERRSTAT:
        return MEMTX_OK;        /* read only */
    case A_MBWERRCLR:
        s->periph_regs[A_MBWERRSTAT] &= ~val;
        buserr_update(s);
        return MEMTX_OK;
    case A_BUSERR ... A_BUSERR_END - 1:
        switch (off & 0xf) {
        case 0x4:               /* BUSERRCLR */
            s->periph_regs[off - 4] &= ~val;
            break;
        case 0x8:               /* BUSINTEN */
            *reg = val & 1;
            break;
        }
        buserr_update(s);
        return MEMTX_OK;
    case A_CPSCU ... A_CPSCU + CPSCU_SIZE - 1:
    case A_PSCU ... A_CMSAMON - 1:
    case A_DLMMON + 4 ... A_PSCU + PSCU_SIZE - 1:
        switch (off) {
        case A_SRAMSABAR0:
        case A_SRAMSABAR1:
            val &= 0x001fe000;
            break;
        case A_LRMSABAR0:
        case A_LRMSABAR1:
            val &= 0x0007e000;
            break;
        }
        stn_le_p(reg, size, val);
        rx74m_update_security(s);
        return MEMTX_OK;
    default:
        qemu_log_mask(LOG_UNIMP, "rx74m: write 0x%08x to 0x%08x (storage)\n",
                      (uint32_t)val, (uint32_t)(PERIPH_BASE + off));
        stn_le_p(reg, size, val);
        if ((off >= A_SYSTEM && off < A_SYSTEM + 0x100) ||
            off == A_GPT_GTCLK) {
            rx74m_update_clocks(s);
        }
        return MEMTX_OK;
    }
}

static const MemoryRegionOps storage_ops = {
    .read_with_attrs = storage_read,
    .write_with_attrs = storage_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* Both aliases of the peripherals */

static MemTxResult periph_access(AliasView *v, hwaddr off, uint8_t *buf,
                                 unsigned size, bool write)
{
    RX74MMachineState *s = v->s;
    MemTxAttrs attrs = { .secure = !v->ns };
    MemTxResult ret = MEMTX_ERROR;

    if (periph_reserved(off)) {
        if (!write) {
            memset(buf, 0, size);
        }
        buserr_record(s, false);
        return ret;
    }
    if (periph_visible(s, off, v->ns)) {
        ret = address_space_rw(&s->periph_as, off, attrs, buf, size, write);
    }
    if (ret != MEMTX_OK) {
        if (!write) {
            memset(buf, 0, size);
        }
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m: %s %s of 0x%08x refused\n",
                      v->ns ? "Non-secure" : "Secure",
                      write ? "write" : "read",
                      (uint32_t)(PERIPH_BASE + off));
        buserr_record(s, false);
    }
    return ret;
}

static MemTxResult periph_read(void *opaque, hwaddr off, uint64_t *data,
                               unsigned size, MemTxAttrs attrs)
{
    uint8_t buf[8];
    MemTxResult ret = periph_access(opaque, off, buf, size, false);

    *data = ldn_le_p(buf, size);
    return ret;
}

static MemTxResult periph_write(void *opaque, hwaddr off, uint64_t val,
                                unsigned size, MemTxAttrs attrs)
{
    uint8_t buf[8];

    stn_le_p(buf, size, val);
    return periph_access(opaque, off, buf, size, true);
}

static const MemoryRegionOps periph_ops = {
    .read_with_attrs = periph_read,
    .write_with_attrs = periph_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* Registers in the CPU: SAU, MPU (storage), CACHE (storage) */

static MemTxResult cpu_regs_read(void *opaque, hwaddr off, uint64_t *data,
                                 unsigned size, MemTxAttrs attrs)
{
    AliasView *v = opaque;
    CPURXState *env = &v->s->cpu.env;

    *data = 0;
    if (off >= A_SAU && off < A_SAU + 0x10) {
        if (attrs.user) {
            return MEMTX_ACCESS_ERROR;
        }
        if (v->ns) {
            buserr_record(v->s, false);
            return MEMTX_ERROR;
        }
        switch (off - A_SAU) {
        case A_SAU_AAS:
            *data = env->sau_aas;
            break;
        case A_SAU_SESTS:
            *data = env->sau_sests;
            break;
        case A_SAU_SEA:
            *data = env->sau_sea;
            break;
        }
        return MEMTX_OK;
    }
    if (off == A_CACHE_IFCAFCT || off == A_CACHE_OACAFCT) {
        return MEMTX_OK;        /* A flush has always completed. */
    }
    *data = ldn_le_p(&v->s->cpu_regs[off], size);
    return MEMTX_OK;
}

static MemTxResult cpu_regs_write(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size, MemTxAttrs attrs)
{
    AliasView *v = opaque;
    CPURXState *env = &v->s->cpu.env;

    if (off >= A_SAU && off < A_SAU + 0x10) {
        if (attrs.user) {
            return MEMTX_ACCESS_ERROR;
        }
        if (v->ns) {
            buserr_record(v->s, false);
            return MEMTX_ERROR;
        }
        switch (off - A_SAU) {
        case A_SAU_AAS:
            /* AAS.NS stays 1 until a reset. */
            env->sau_aas |= val & 1;
            tlb_flush(CPU(&v->s->cpu));
            break;
        case A_SAU_SECLR:
            if (val & 1) {
                env->sau_sests = 0;
            }
            break;
        }
        return MEMTX_OK;
    }
    stn_le_p(&v->s->cpu_regs[off], size, val);
    return MEMTX_OK;
}

static const MemoryRegionOps cpu_regs_ops = {
    .read_with_attrs = cpu_regs_read,
    .write_with_attrs = cpu_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* Interrupt wiring that needs more than one input */

static void rx74m_dfpu_exception(void *opaque, int n, int level)
{
    RX74MMachineState *s = opaque;
    DeviceState *icum = DEVICE(&s->icum);

    qemu_set_irq(qdev_get_gpio_in_named(icum, "group",
                                        RX_ICUM_GRP_IL0 * 32), level);
    qemu_set_irq(qdev_get_gpio_in_named(icum, "nmi", RX_ICUM_NMI_DPFPU),
                 level);
}

static void rx74m_wdt_irq(void *opaque, int n, int level)
{
    RX74MMachineState *s = opaque;
    DeviceState *icum = DEVICE(&s->icum);

    qemu_set_irq(qdev_get_gpio_in(icum, n ? VEC_IWUNI : VEC_WUNI), level);
    qemu_set_irq(qdev_get_gpio_in_named(icum, "nmi", n ? RX_ICUM_NMI_IWDT
                                                       : RX_ICUM_NMI_WDT),
                 level);
}

static void rx74m_wdt_reset(void *opaque, int n, int level)
{
    if (level) {
        rx74m_reset_request(opaque, n ? RSTSR1_IWDTRF : RSTSR1_WDT0RF);
    }
}

static void rx74m_create_devices(RX74MMachineState *s)
{
    DeviceState *icum;
    SysBusDevice *timer;
    static const uint32_t timer_base[RX74M_TIMER_NR_MMIO] = {
        A_CMT, A_CMTW, A_GPT, A_WDT, A_IWDT,
    };

    object_initialize_child(OBJECT(s), "cpu", &s->cpu, TYPE_RX74M_CPU);
    qdev_realize(DEVICE(&s->cpu), NULL, &error_fatal);

    object_initialize_child(OBJECT(s), "icum", &s->icum, TYPE_RX_ICUM);
    icum = DEVICE(&s->icum);
    sysbus_realize(SYS_BUS_DEVICE(icum), &error_fatal);
    memory_region_add_subregion(&s->periph_bus, A_ICUM, &s->icum.iomem);
    sysbus_connect_irq(SYS_BUS_DEVICE(icum), 0,
                       qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(icum), 1,
                       qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_FIR));
    sysbus_connect_irq(SYS_BUS_DEVICE(icum), 2,
                       qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_NMI));
    s->cpu.env.ack = qdev_get_gpio_in_named(icum, "ack", 0);
    qdev_connect_gpio_out_named(DEVICE(&s->cpu), "dfpu", 0,
        qemu_allocate_irq(rx74m_dfpu_exception, s, 0));

    object_initialize_child(OBJECT(s), "timer", &s->timer, TYPE_RX74M_TIMER);
    timer = SYS_BUS_DEVICE(&s->timer);
    sysbus_realize(timer, &error_fatal);
    for (int i = 0; i < RX74M_TIMER_NR_MMIO; i++) {
        memory_region_add_subregion(&s->periph_bus, timer_base[i],
                                    &s->timer.iomem[i]);
    }
    for (int i = 0; i < RX74M_NR_CMT; i++) {
        sysbus_connect_irq(timer, RX74M_TIMER_CMI + i, i < 2 ?
            qdev_get_gpio_in(icum, VEC_CMI0 + i) :
            qdev_get_gpio_in_named(icum, "event", EVENT_CMI2 + i - 2));
    }
    for (int i = 0; i < RX74M_NR_CMTW; i++) {
        sysbus_connect_irq(timer, RX74M_TIMER_CMWI + i,
                           qdev_get_gpio_in(icum, VEC_CMWI0 + i));
        for (int n = 0; n < 2; n++) {
            sysbus_connect_irq(timer, RX74M_TIMER_CMTW_OC + i * 2 + n,
                               qdev_get_gpio_in_named(icum, "event",
                                   EVENT_CMTW0_OCI0 + i * 4 + n));
        }
    }
    for (int i = 0; i < RX74M_NR_GPT; i++) {
        for (int n = 0; n < 2; n++) {
            sysbus_connect_irq(timer, (n ? RX74M_TIMER_GPT_UDF
                                         : RX74M_TIMER_GPT_OVF) + i,
                               qdev_get_gpio_in_named(icum, "event",
                                   EVENT_GPT0_OVF + i * 11 + n));
        }
    }
    for (int i = 0; i < RX74M_NR_WDT; i++) {
        sysbus_connect_irq(timer, RX74M_TIMER_WDT_IRQ + i,
                           qemu_allocate_irq(rx74m_wdt_irq, s, i));
        sysbus_connect_irq(timer, RX74M_TIMER_WDT_RESET + i,
                           qemu_allocate_irq(rx74m_wdt_reset, s, i));
    }

    for (int ch = 0; ch < NR_SCI; ch++) {
        SysBusDevice *sci;
        g_autofree char *name = g_strdup_printf("rsci%d", ch);

        object_initialize_child(OBJECT(s), name, &s->sci[ch],
                                TYPE_RENESAS_SCI_B);
        sci = SYS_BUS_DEVICE(&s->sci[ch]);
        /* The first -serial is the console, then RSCI0, RSCI1, ... */
        qdev_prop_set_chr(DEVICE(sci), "chardev",
                          serial_hd(ch == SCI_CONSOLE ? 0 : ch + 1));
        sysbus_realize(sci, &error_fatal);
        memory_region_add_subregion(&s->periph_bus,
                                    A_SCI_B + ch * RENESAS_SCI_B_SIZE,
                                    &s->sci[ch].iomem);
        for (int n = 0; n < 2; n++) {
            sysbus_connect_irq(sci, RENESAS_SCI_B_RXI + n,
                               qdev_get_gpio_in_named(icum, "event",
                                   EVENT_RSCI0_RXI + ch * 3 + n));
        }
        sysbus_connect_irq(sci, RENESAS_SCI_B_TEI,
                           qdev_get_gpio_in_named(icum, "group",
                               (RX_ICUM_GRP_AL0 + ch / 10) * 32 +
                               ch % 10 * 3));
    }
}

static void rx74m_machine_reset(MachineState *machine, ResetType type)
{
    RX74MMachineState *s = RX74M_MACHINE(machine);
    uint8_t *r = s->periph_regs;
    uint8_t rstsr0 = r[A_RSTSR0], rstsr2 = r[A_RSTSR2];
    uint8_t bkr[BKR_SIZE], buserr[A_BUSERR_END - A_BUSERR];
    uint8_t mbwerrstat = r[A_MBWERRSTAT];

    /* What only a power-on reset initializes (manual tables 6.3 to 6.6) */
    memcpy(bkr, &r[A_BKR], BKR_SIZE);
    memcpy(buserr, &r[A_BUSERR], sizeof(buserr));
    memset(r, 0, PERIPH_SIZE);
    memcpy(&r[A_BKR], bkr, BKR_SIZE);
    r[A_RSTSR2] = rstsr2;
    r[A_RSTSR0] = s->booted ? rstsr0 : 1;       /* PORF */
    s->booted = true;
    if (s->reset_cause == RSTSR1_BUSRF) {
        /* This reset keeps the record of its cause. */
        memcpy(&r[A_BUSERR], buserr, sizeof(buserr));
        r[A_MBWERRSTAT] = mbwerrstat;
    }
    s->reset_cause = 0;
    memset(memory_region_get_ram_ptr(&s->emram), 0xff, EMRAM_SIZE);
    stl_le_p(memory_region_get_ram_ptr(&s->emram) + A_MRAMSABR,
             0xe0ffc01f | s->cms << 5 | s->dms << 24);
    memset(s->cpu_regs, 0, sizeof(s->cpu_regs));
    r[A_SCKSCR] = 1;                    /* MOCO */
    r[A_SCICKCR] = 1;
    r[A_GPTCKCR] = 1;
    r[A_PLLCR] = r[A_PLL2CR] = 1;       /* stopped */
    r[A_MOSCCR] = 1;
    stl_le_p(&r[A_PLLCCR], 0x2700);
    stl_le_p(&r[A_PLL2CCR], 0x2700);
    stw_le_p(&r[A_PLLCCR2], 0x0555);
    stw_le_p(&r[A_PLL2CCR2], 0x0555);
    r[A_PDCTRESWM] = 1;
    memset(&r[A_MSTP], 0xff, 6 * 4);    /* MSTPCRA to MSTPCRF */
    stl_le_p(&r[A_SRAMSABAR0], 0x001fe000);
    stl_le_p(&r[A_SRAMSABAR1], 0x001fe000);
    stl_le_p(&r[A_LRMSABAR0], 0x0007e000);
    stl_le_p(&r[A_LRMSABAR1], 0x0007e000);
    stl_le_p(&r[A_CMSAMON], s->cms << 15);
    stl_le_p(&r[A_DMSAMON], s->dms << 11);
    stl_le_p(&r[A_DLMMON], 4);          /* OEM */

    /* The images are copied to memory by qemu_devices_reset(). */
    rx74m_update_memory_map(s);
    qemu_devices_reset(type);
    rx74m_update_security(s);
    rx74m_update_clocks(s);

    cpu_reset(CPU(&s->cpu));
    cpu_set_pc(CPU(&s->cpu),
               address_space_ldl_le(&address_space_memory, 0xfffffffc,
                                    MEMTXATTRS_UNSPECIFIED, NULL));
}

static void rx74m_machine_init(MachineState *machine)
{
    /*
     * The parts of the extra MRAM which can be read; the rest is a bus error.
     * These are the areas which the boot firmware reports.
     */
    static const struct {
        uint32_t addr, size;
    } emram_windows[] = {
        { 0x86c2e800, 0x200 }, { 0x06c4ec20, 0x060 }, { 0x86c9f020, 0x3e0 },
        { 0x06c9f400, 0x400 }, { 0x86d80000, 0x20000 }, { 0x86e00400, 0x200 },
        { 0x86e10600, 0x0f0 }, { 0x86e10710, 0x0f0 }, { 0x86e10a00, 0x100 },
        { 0x06e20800, 0x080 }, { 0x06e20c00, 0x100 }, { 0x86e30e00, 0x080 },
        { 0x06e30e80, 0x080 },
    };
    RX74MMachineState *s = RX74M_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    uint32_t cmram_ns = CMRAM_SIZE - s->cms * 32 * KiB;
    uint32_t dmram_s = s->dms * 2 * KiB;

    if (s->cms > CMRAM_SIZE / (32 * KiB) || dmram_s > DMRAM_SIZE) {
        error_report("cms must be 0 to 32 and dms 0 to 24");
        exit(1);
    }

    split_init(s, &s->cmram, "rx74m.code-mram", CMRAM_SIZE, true);
    split_init(s, &s->dmram, "rx74m.data-mram", DMRAM_SIZE, false);
    split_init(s, &s->sram, "rx74m.sram", SRAM0_SIZE + SRAM1_SIZE, false);
    split_init(s, &s->lram, "rx74m.lram", 2 * LRAM_SIZE, false);
    /* Linear mode: the Secure code is at the end, the Secure data first. */
    split_map(&s->cmram, 0, true, CMRAM_BASE, 0, cmram_ns);
    split_map(&s->cmram, 0, false, CMRAM_BASE, cmram_ns, CMRAM_SIZE);
    split_map(&s->dmram, 0, false, DMRAM_BASE, 0, dmram_s);
    split_map(&s->dmram, 0, true, DMRAM_BASE, dmram_s, DMRAM_SIZE);

    memory_region_init_rom(&s->emram, NULL, "rx74m.extra-mram", EMRAM_SIZE,
                           &error_fatal);
    s->periph_regs = g_malloc0(PERIPH_SIZE);
    memory_region_init(&s->periph_bus, OBJECT(s), "rx74m.periph-bus",
                       PERIPH_SIZE);
    memory_region_init_io(&s->storage, OBJECT(s), &storage_ops, s,
                          "rx74m.registers", PERIPH_SIZE);
    memory_region_add_subregion_overlap(&s->periph_bus, 0, &s->storage, -1);
    address_space_init(&s->periph_as, &s->periph_bus, "rx74m-periph");

    for (int ns = 0; ns < 2; ns++) {
        AliasView *v = &s->view[ns];
        hwaddr alias = ns ? 0 : ALIAS_S;

        v->s = s;
        v->ns = ns;
        memory_region_init_io(&v->background, OBJECT(s), &background_ops, v,
                              "rx74m.unmapped", 2 * GiB);
        memory_region_add_subregion_overlap(sysmem, alias, &v->background,
                                            -1);
        memory_region_init_io(&v->cpu_regs, OBJECT(s), &cpu_regs_ops, v,
                              "rx74m.cpu-registers", CPU_REGS_SIZE);
        memory_region_add_subregion(sysmem, alias + CPU_REGS_BASE,
                                    &v->cpu_regs);
        memory_region_init_io(&v->periph, OBJECT(s), &periph_ops, v,
                              ns ? "rx74m.periph-ns" : "rx74m.periph-s",
                              PERIPH_SIZE);
        memory_region_add_subregion(sysmem, alias + PERIPH_BASE, &v->periph);
    }

    for (int i = 0; i < ARRAY_SIZE(emram_windows); i++) {
        hwaddr addr = emram_windows[i].addr;
        hwaddr off = (addr & ~(hwaddr)ALIAS_S) - EMRAM_BASE;

        memory_region_init_alias(&s->emram_window[i], OBJECT(s),
                                 "rx74m.extra-mram-window", &s->emram, off,
                                 emram_windows[i].size);
        memory_region_add_subregion(sysmem, addr, &s->emram_window[i]);
    }

    rx74m_create_devices(s);

    if (machine->kernel_filename &&
        load_elf(machine->kernel_filename, NULL, NULL, NULL, NULL, NULL,
                 NULL, NULL, ELFDATA2LSB, EM_RX, 0, 0) < 0) {
        error_report("could not load the ELF file '%s'",
                     machine->kernel_filename);
        exit(1);
    }
}

static void rx74m_machine_instance_init(Object *obj)
{
    RX74MMachineState *s = RX74M_MACHINE(obj);

    s->cms = 0x10;
    s->dms = 0x0c;
    object_property_add_uint8_ptr(obj, "cms", &s->cms, OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "cms",
                                    "Secure code MRAM in units of 32 KiB");
    object_property_add_uint8_ptr(obj, "dms", &s->dms, OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "dms",
                                    "Secure data MRAM in units of 2 KiB");
}

static void rx74m_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Renesas EK-RX74M (RXv3E with Protect Zone)";
    mc->init = rx74m_machine_init;
    mc->reset = rx74m_machine_reset;
    mc->default_cpu_type = TYPE_RX74M_CPU;
    mc->max_cpus = 1;
    mc->default_ram_size = 0;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
}

static const TypeInfo rx74m_machine_types[] = {
    {
        .name           = TYPE_RX74M_MACHINE,
        .parent         = TYPE_MACHINE,
        .instance_size  = sizeof(RX74MMachineState),
        .instance_init  = rx74m_machine_instance_init,
        .class_init     = rx74m_machine_class_init,
    },
};

DEFINE_TYPES(rx74m_machine_types)
