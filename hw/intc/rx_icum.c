/*
 * Renesas RX74M Interrupt Controller (ICUM)
 *
 * Reference: RX74M Group User's Manual: Hardware (R01UH1055), section 15.
 *
 * shortcut: no DTC/DMAC activation (DTCER, DMRSR, SELEXDR are storage only)
 * and no IRQ/NMI pins, add them when a guest needs them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/intc/rx_icum.h"
#include "migration/vmstate.h"

#define A_IR        0x000
#define A_DTCER     0x100
#define A_IER       0x200
#define A_SWINTR    0x2e0
#define A_SWINT2R   0x2e1
#define A_FIR       0x2f0
#define A_IPR       0x300
#define A_DMRSR     0x400
#define A_PIXR0     0x520
#define A_PIXR1     0x521
#define A_GRP       0x540
#define A_NMISR     0x580
#define A_NMIER     0x584
#define A_NMICLR    0x588
#define A_PIR       0x800
#define A_SLIR      0x900
#define A_SLIR_END  0xa00
#define A_SLIPRCR_NS 0xa00
#define A_SLIPRCR_S 0xa04
#define A_NMICR     0xc0c

#define NMI_MASK    0x000770ef
/* The flags of the pins, the watchdogs, etc.; the others follow the source. */
#define NMI_LATCHED 0x000000ef

#define VEC_BUSERR  16
#define VEC_SWINT2  26
#define VEC_SWINT   27
#define VEC_IWUNI   95
#define VEC_WUNI    96
#define VEC_SELECT  128         /* first software selectable vector */

/* Vector of a group: [0] Secure, [1] Non-secure */
static const uint8_t group_vec[RX_ICUM_NR_GROUPS][2] = {
    { 17, 18 }, { 19, 20 },
    { 102, 111 }, { 103, 112 },
    { 104, 113 }, { 105, 114 }, { 106, 115 }, { 107, 116 },
    { 108, 117 }, { 109, 118 }, { 110, 119 },
};

static bool vec_is_ns(RXICUMState *s, int vec)
{
    return extract32(s->icu0sar[vec / 32], vec % 32, 1);
}

static bool vec_is_level(int vec)
{
    return (vec >= 16 && vec <= 20) || (vec >= 102 && vec <= 119);
}

/* IPRr of a vector */
static int vec_ipr(int vec)
{
    switch (vec) {
    case 16 ... 18:
        return vec - 16;
    case VEC_SWINT2:
        return 8;
    case 27 ... 31:
        return vec - 27 + 3;
    default:
        return vec;
    }
}

static uint32_t group_flags(RXICUMState *s, int grp, bool ns)
{
    return s->group[grp] & (ns ? s->group_ns[grp] : ~s->group_ns[grp]);
}

static int irq_request(int vec, int ipl, int world)
{
    return vec | ipl << 8 | world << 16;
}

void rx_icum_update(RXICUMState *s)
{
    int fvct = lduw_le_p(&s->regs[A_FIR]);
    int best = 0, best_ipr = 0;
    bool fir = false;

    /* With NMIER.BUSEN = 1 the bus error is only an NMI. */
    s->ir[VEC_BUSERR] = s->buserr && !(s->nmier & BIT(RX_ICUM_NMI_BUS));
    for (int grp = 0; grp < RX_ICUM_NR_GROUPS; grp++) {
        for (int ns = 0; ns < 2; ns++) {
            s->ir[group_vec[grp][ns]] =
                group_flags(s, grp, ns) & s->genable[grp][ns];
        }
    }

    for (int vec = 16; vec < RX_ICUM_NR_IRQS; vec++) {
        int ipr = s->regs[A_IPR + vec_ipr(vec)];

        if (!s->ir[vec] || !extract32(s->regs[A_IER + vec / 8], vec % 8, 1)) {
            continue;
        }
        if (!s->prtzc && fvct == (0x8000 | vec)) {
            fir = true;
        } else if (ipr > best_ipr) {
            best = vec;
            best_ipr = ipr;
        }
    }
    qemu_set_irq(s->fir, fir ? irq_request(fvct & 0xff, 31, 0) : 0);
    /* PRTZC = 0: every interrupt goes to Root (flat mode). */
    qemu_set_irq(s->irq, best ? irq_request(best, best_ipr, !s->prtzc ? 0 :
                                            vec_is_ns(s, best) ? 2 : 1) : 0);
}

static void rx_icum_pend(RXICUMState *s, int vec)
{
    s->ir[vec] = true;
    rx_icum_update(s);
}

static void rx_icum_set_irq(void *opaque, int vec, int level)
{
    RXICUMState *s = opaque;

    if (vec == VEC_BUSERR) {
        s->buserr = level;
        rx_icum_update(s);
    } else if (level &&
               !(vec == VEC_IWUNI && (s->nmier & BIT(RX_ICUM_NMI_IWDT))) &&
               !(vec == VEC_WUNI && (s->nmier & BIT(RX_ICUM_NMI_WDT)))) {
        rx_icum_pend(s, vec);
    }
}

static void rx_icum_set_event(void *opaque, int event, int level)
{
    RXICUMState *s = opaque;

    if (!level) {
        return;
    }
    s->regs[A_PIR + event / 8] |= 1 << (event % 8);
    for (int vec = VEC_SELECT; vec < RX_ICUM_NR_IRQS; vec++) {
        if (lduw_le_p(&s->regs[A_SLIR + (vec - VEC_SELECT) * 2]) == event) {
            s->ir[vec] = true;
        }
    }
    rx_icum_update(s);
}

static void rx_icum_set_group(void *opaque, int n, int level)
{
    RXICUMState *s = opaque;

    s->group[n / 32] = deposit32(s->group[n / 32], n % 32, 1, !!level);
    rx_icum_update(s);
}

static void rx_icum_nmi_request(RXICUMState *s, uint32_t new)
{
    if (new & s->nmier) {
        qemu_set_irq(s->nmi, irq_request(RX_ICUM_NR_NMIS, 0, !s->prtzc ? 0 :
                                         s->nmi_ns ? 2 : 1));
    }
}

static void rx_icum_set_nmi(void *opaque, int n, int level)
{
    RXICUMState *s = opaque;

    if (level && !extract32(s->nmisr, n, 1)) {
        s->nmisr |= BIT(n);
        rx_icum_nmi_request(s, BIT(n));
    } else if (!level && !(NMI_LATCHED & BIT(n))) {
        s->nmisr &= ~BIT(n);
    }
}

static void rx_icum_ack(void *opaque, int n, int vec)
{
    RXICUMState *s = opaque;

    if (!vec_is_level(vec)) {
        s->ir[vec] = false;
    }
    rx_icum_update(s);
}

/*
 * Group registers: 0x540 GRPIL*_NS, 0x550 GRPIL*_S, 0x560 GENIL*_NS,
 * 0x570 GENIL*_S, 0x600 GRPBL, 0x680 GENBL, 0x700 GRPAL, 0x780 GENAL
 * with the Secure ones at +0x40.
 */
static bool group_decode(hwaddr addr, int *grp, bool *enable, bool *reg_ns)
{
    if (addr >= A_GRP && addr < A_GRP + 0x40) {
        *grp = RX_ICUM_GRP_IL0 + (addr & 0xf) / 4;
        *enable = addr & 0x20;
        *reg_ns = !(addr & 0x10);
        return (addr & 0xf) < 8;
    }
    if (addr >= 0x600 && addr < 0x800) {
        bool al = addr & 0x100;
        int n = (addr & 0x3f) / 4;

        *grp = (al ? RX_ICUM_GRP_AL0 : RX_ICUM_GRP_BL0) + n;
        *enable = addr & 0x80;
        *reg_ns = !(addr & 0x40);
        return n < (al ? 7 : 2);
    }
    return false;
}

/*
 * May this transaction access the byte register at addr? IER is different:
 * its bits have separate attributes, and a mismatch is not an error.
 */
static bool byte_visible(RXICUMState *s, hwaddr addr, bool ns)
{
    switch (addr) {
    case A_IR ... A_IR + 0xff:
    case A_DTCER ... A_DTCER + 0xff:
        return vec_is_ns(s, addr & 0xff) == ns;
    case A_IPR ... A_IPR + 0xff:
        return vec_is_ns(s, addr & 0xff) == ns;
    case A_SWINTR:
        return vec_is_ns(s, VEC_SWINT) == ns;
    case A_SWINT2R:
        return vec_is_ns(s, VEC_SWINT2) == ns;
    case A_FIR:
    case A_FIR + 1:
        return !ns;
    case A_NMICR:
        return s->nmicr_ns == ns;
    case A_SLIR ... A_SLIR_END - 1:
        return vec_is_ns(s, VEC_SELECT + (addr - A_SLIR) / 2) == ns;
    default:
        return true;
    }
}

/* Bits of IERm which belong to the world of this transaction */
static uint8_t ier_mask(RXICUMState *s, hwaddr addr, bool ns)
{
    uint8_t sar = extract32(s->icu0sar[(addr & 0x1f) / 4],
                            (addr & 3) * 8, 8);

    return ns ? sar : ~sar;
}

static uint8_t rx_icum_read_byte(RXICUMState *s, hwaddr addr, bool ns)
{
    switch (addr) {
    case A_IR ... A_IR + 0xff:
        return s->ir[addr];
    case A_IER ... A_IER + 0x1f:
        return s->regs[addr] & ier_mask(s, addr, ns);
    case A_SWINTR:
    case A_SWINT2R:
        return 0;
    case A_PIXR0:
    case A_PIXR1:
        /* The IRQ16-31 pins are not modelled. */
        return 0;
    default:
        return s->regs[addr];
    }
}

static void rx_icum_write_byte(RXICUMState *s, hwaddr addr, uint8_t val,
                               bool ns)
{
    uint8_t mask;

    switch (addr) {
    case A_IR ... A_IR + 0xff:
        if (!vec_is_level(addr) && !(val & 1)) {
            s->ir[addr] = false;
        }
        break;
    case A_IER ... A_IER + 0x1f:
        mask = ier_mask(s, addr, ns);
        s->regs[addr] = (s->regs[addr] & ~mask) | (val & mask);
        break;
    case A_SWINTR:
    case A_SWINT2R:
        if (val & 1) {
            s->ir[addr == A_SWINTR ? VEC_SWINT : VEC_SWINT2] = true;
        }
        break;
    case A_IPR ... A_IPR + 0xff:
        s->regs[addr] = val & 0x1f;
        break;
    case A_PIR ... A_PIR + RX_ICUM_NR_EVENTS / 8 - 1:
        s->regs[addr] &= ~val;
        break;
    case A_SLIR ... A_SLIR_END - 1:
        if (!(s->regs[ns ? A_SLIPRCR_NS : A_SLIPRCR_S] & 1)) {
            s->regs[addr] = val;
        }
        break;
    case A_SLIPRCR_NS:
    case A_SLIPRCR_S:
        /* WPRC can only be set. */
        s->regs[addr] |= val & 1;
        break;
    default:
        s->regs[addr] = val;
        break;
    }
}

/* Otherwise the access is ignored, and is a bus error. */
static bool access_ok(RXICUMState *s, hwaddr addr, bool ns)
{
    int grp;
    bool enable, reg_ns;

    if (group_decode(addr, &grp, &enable, &reg_ns)) {
        return reg_ns == ns;
    }
    switch (addr) {
    case A_NMISR ... A_NMICLR + 3:
        return s->nmi_ns == ns;
    case A_SLIPRCR_NS ... A_SLIPRCR_NS + 3:
        return ns;
    case A_SLIPRCR_S ... A_SLIPRCR_S + 3:
        return !ns;
    case A_PIR ... A_PIR + RX_ICUM_NR_EVENTS / 8 - 1:
        return !ns || s->nsace;
    default:
        return byte_visible(s, addr, ns);
    }
}

static MemTxResult rx_icum_read(void *opaque, hwaddr addr, uint64_t *data,
                                unsigned size, MemTxAttrs attrs)
{
    RXICUMState *s = opaque;
    bool ns = !attrs.secure;
    bool enable, reg_ns, is_word = true;
    uint32_t val = 0;
    int grp;

    *data = 0;
    if (!access_ok(s, addr, ns)) {
        return MEMTX_ERROR;
    }
    if (group_decode(addr, &grp, &enable, &reg_ns)) {
        val = s->genable[grp][ns] &
              (enable ? UINT32_MAX : group_flags(s, grp, ns));
    } else if ((addr & ~3) == A_NMISR) {
        val = s->nmisr;
    } else if ((addr & ~3) == A_NMIER) {
        val = s->nmier;
    } else if ((addr & ~3) != A_NMICLR) {
        is_word = false;
        for (int i = 0; i < size; i++) {
            *data |= (uint64_t)rx_icum_read_byte(s, addr + i, ns) << (i * 8);
        }
    }
    if (is_word) {
        *data = extract32(val, (addr & 3) * 8, size * 8);
    }
    return MEMTX_OK;
}

static MemTxResult rx_icum_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size, MemTxAttrs attrs)
{
    RXICUMState *s = opaque;
    bool ns = !attrs.secure;
    bool enable, reg_ns;
    int shift = (addr & 3) * 8;
    uint32_t old;
    int grp;

    if (!access_ok(s, addr, ns)) {
        return MEMTX_ERROR;
    }
    if (group_decode(addr, &grp, &enable, &reg_ns)) {
        if (enable) {
            s->genable[grp][ns] = deposit32(s->genable[grp][ns], shift,
                                            size * 8, val);
        }
    } else if ((addr & ~3) == A_NMISR) {
        /* read only */
    } else if ((addr & ~3) == A_NMIER) {
        /* Enable bits cannot be cleared again. */
        old = s->nmier;
        s->nmier |= (val << shift) & NMI_MASK;
        rx_icum_nmi_request(s, s->nmisr & s->nmier & ~old);
    } else if ((addr & ~3) == A_NMICLR) {
        s->nmisr &= ~((val << shift) & NMI_LATCHED);
    } else {
        for (int i = 0; i < size; i++) {
            rx_icum_write_byte(s, addr + i, val >> (i * 8), ns);
        }
    }
    rx_icum_update(s);
    return MEMTX_OK;
}

static const MemoryRegionOps rx_icum_ops = {
    .read_with_attrs = rx_icum_read,
    .write_with_attrs = rx_icum_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void rx_icum_reset_hold(Object *obj, ResetType type)
{
    RXICUMState *s = RX_ICUM(obj);

    memset(s->ir, 0, sizeof(s->ir));
    s->buserr = false;
    memset(s->group, 0, sizeof(s->group));
    memset(s->genable, 0, sizeof(s->genable));
    s->nmisr = s->nmier = 0;
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->icu0sar, 0, sizeof(s->icu0sar));
    memset(s->group_ns, 0, sizeof(s->group_ns));
    s->nmi_ns = s->nmicr_ns = s->nsace = s->prtzc = false;
}

static void rx_icum_init(Object *obj)
{
    SysBusDevice *d = SYS_BUS_DEVICE(obj);
    DeviceState *dev = DEVICE(obj);
    RXICUMState *s = RX_ICUM(obj);

    memory_region_init_io(&s->iomem, obj, &rx_icum_ops, s, TYPE_RX_ICUM,
                          RX_ICUM_SIZE);
    sysbus_init_mmio(d, &s->iomem);
    sysbus_init_irq(d, &s->irq);
    sysbus_init_irq(d, &s->fir);
    sysbus_init_irq(d, &s->nmi);
    qdev_init_gpio_in(dev, rx_icum_set_irq, RX_ICUM_NR_IRQS);
    qdev_init_gpio_in_named(dev, rx_icum_set_event, "event",
                            RX_ICUM_NR_EVENTS);
    qdev_init_gpio_in_named(dev, rx_icum_set_group, "group",
                            RX_ICUM_NR_GROUPS * 32);
    qdev_init_gpio_in_named(dev, rx_icum_set_nmi, "nmi", RX_ICUM_NR_NMIS);
    qdev_init_gpio_in_named(dev, rx_icum_ack, "ack", 1);
}

static const VMStateDescription vmstate_rx_icum = {
    .name = TYPE_RX_ICUM,
    .unmigratable = 1,
};

static void rx_icum_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_rx_icum;
    rc->phases.hold = rx_icum_reset_hold;
}

static const TypeInfo rx_icum_types[] = {
    {
        .name = TYPE_RX_ICUM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RXICUMState),
        .instance_init = rx_icum_init,
        .class_init = rx_icum_class_init,
    },
};

DEFINE_TYPES(rx_icum_types)
