/*
 * Renesas SCI with the 32-bit register layout (RSCI of the RX74M)
 *
 * Reference: RX74M Group User's Manual: Hardware (R01UH1055).
 *
 * shortcut: asynchronous mode only, characters are sent at once and there are
 * no line errors, add the bit timing when a guest depends on it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "hw/char/renesas_sci_b.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

enum {
    R_RDR = 0x00 / 4, R_TDR = 0x04 / 4, R_SCR0 = 0x08 / 4,
    R_SCR3 = 0x14 / 4, R_SISSR = 0x1c / 4, R_FCR = 0x24 / 4,
    R_SSR = 0x48 / 4, R_RFSR = 0x50 / 4,
    R_TFSR = 0x54 / 4, R_MMSR = 0x58 / 4, R_XSR0 = 0x5c / 4,
    R_XSR1 = 0x60 / 4,
};

#define SCR0_RE     BIT(0)
#define SCR0_TE     BIT(4)
#define SCR0_RIE    BIT(16)
#define SCR0_TIE    BIT(20)
#define SCR0_TEIE   BIT(21)
#define SCR3_FM     BIT(20)
#define FCR_RFRST   BIT(23)
#define FCR_TFRST   BIT(15)
#define SSR_RXDMON  BIT(15)
#define SSR_TDRE    BIT(29)
#define SSR_TEND    BIT(30)
#define SSR_RDRF    BIT(31)

static void sci_b_update_tei(RenesasSCIBState *s)
{
    uint32_t mask = SCR0_TE | SCR0_TEIE;

    qemu_set_irq(s->irq[RENESAS_SCI_B_TEI], (s->regs[R_SCR0] & mask) == mask);
}

static void sci_b_rxi(RenesasSCIBState *s)
{
    if (s->rx_count && (s->regs[R_SCR0] & SCR0_RIE)) {
        qemu_irq_pulse(s->irq[RENESAS_SCI_B_RXI]);
    }
}

static int sci_b_can_receive(void *opaque)
{
    RenesasSCIBState *s = opaque;
    int depth = s->regs[R_SCR3] & SCR3_FM ? RENESAS_SCI_B_FIFO : 1;

    return s->regs[R_SCR0] & SCR0_RE ? depth - (int)MIN(depth, s->rx_count)
                                     : 0;
}

static void sci_b_receive(void *opaque, const uint8_t *buf, int size)
{
    RenesasSCIBState *s = opaque;

    memcpy(&s->rx[s->rx_count], buf, size);
    s->rx_count += size;
    sci_b_rxi(s);
}

static uint64_t sci_b_read(void *opaque, hwaddr addr, unsigned size)
{
    RenesasSCIBState *s = opaque;
    uint32_t val;

    switch (addr / 4) {
    case R_RDR:
        val = s->rx_count ? s->rx[0] : 0;
        /* Only the access which includes the data takes it. */
        if (s->rx_count && !(addr & 3)) {
            s->rx_count--;
            memmove(&s->rx[0], &s->rx[1], s->rx_count);
            sci_b_rxi(s);
            qemu_chr_fe_accept_input(&s->chr);
        }
        break;
    case R_SSR:
        val = SSR_TEND | SSR_TDRE | SSR_RXDMON | (s->rx_count ? SSR_RDRF : 0);
        break;
    case R_SISSR:
        /* IREF follows RE. */
        val = s->regs[R_SCR0] & SCR0_RE;
        break;
    case R_RFSR:
        val = s->rx_count << 8 | (s->rx_count != 0);
        break;
    default:
        val = s->regs[addr / 4];
        break;
    }
    return extract32(val, (addr & 3) * 8, size * 8);
}

static void sci_b_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RenesasSCIBState *s = opaque;
    int reg = addr / 4;
    uint32_t old = s->regs[reg];
    uint32_t new = deposit32(old, (addr & 3) * 8, size * 8, val);
    uint8_t ch;

    switch (reg) {
    case R_RDR:
    case R_SISSR:
    case R_SSR ... R_XSR1:
        /* read only */
        return;
    case R_TDR:
        s->regs[reg] = new;
        if ((addr & 3) || !(s->regs[R_SCR0] & SCR0_TE)) {
            return;
        }
        ch = val;
        /* Blocks the emulation, which is fine for a console. */
        qemu_chr_fe_write_all(&s->chr, &ch, 1);
        if (s->regs[R_SCR0] & SCR0_TIE) {
            qemu_irq_pulse(s->irq[RENESAS_SCI_B_TXI]);
        }
        return;
    case R_SCR0:
        s->regs[reg] = new;
        /* TXI is requested when TE and TIE become 1 together. */
        if ((new & SCR0_TE) && (new & SCR0_TIE) &&
            (!(old & SCR0_TE) || !(old & SCR0_TIE))) {
            qemu_irq_pulse(s->irq[RENESAS_SCI_B_TXI]);
        }
        sci_b_update_tei(s);
        qemu_chr_fe_accept_input(&s->chr);
        return;
    case R_FCR:
        if (new & FCR_RFRST) {
            s->rx_count = 0;
        }
        new &= ~(FCR_RFRST | FCR_TFRST);
        break;
    }
    s->regs[reg] = new;
}

static const MemoryRegionOps sci_b_ops = {
    .read = sci_b_read,
    .write = sci_b_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sci_b_reset_hold(Object *obj, ResetType type)
{
    RenesasSCIBState *s = RENESAS_SCI_B(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->rx_count = 0;
    qemu_set_irq(s->irq[RENESAS_SCI_B_TEI], 0);
}

static void sci_b_realize(DeviceState *dev, Error **errp)
{
    RenesasSCIBState *s = RENESAS_SCI_B(dev);

    qemu_chr_fe_set_handlers(&s->chr, sci_b_can_receive, sci_b_receive,
                             NULL, NULL, s, NULL, true);
}

static void sci_b_init(Object *obj)
{
    SysBusDevice *d = SYS_BUS_DEVICE(obj);
    RenesasSCIBState *s = RENESAS_SCI_B(obj);

    memory_region_init_io(&s->iomem, obj, &sci_b_ops, s, TYPE_RENESAS_SCI_B,
                          RENESAS_SCI_B_SIZE);
    sysbus_init_mmio(d, &s->iomem);
    for (int i = 0; i < RENESAS_SCI_B_NR_IRQS; i++) {
        sysbus_init_irq(d, &s->irq[i]);
    }
}

static const Property sci_b_properties[] = {
    DEFINE_PROP_CHR("chardev", RenesasSCIBState, chr),
};

static const VMStateDescription vmstate_sci_b = {
    .name = TYPE_RENESAS_SCI_B,
    .unmigratable = 1,
};

static void sci_b_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = sci_b_realize;
    dc->vmsd = &vmstate_sci_b;
    rc->phases.hold = sci_b_reset_hold;
    device_class_set_props(dc, sci_b_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static const TypeInfo sci_b_types[] = {
    {
        .name = TYPE_RENESAS_SCI_B,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasSCIBState),
        .instance_init = sci_b_init,
        .class_init = sci_b_class_init,
    },
};

DEFINE_TYPES(sci_b_types)
