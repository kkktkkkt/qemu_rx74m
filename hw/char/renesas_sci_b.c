/*
 * Renesas SCI with the 32-bit register layout (RSCI of the RX74M)
 *
 * Reference: RX74M Group User's Manual: Hardware (R01UH1055).
 *
 * Transmission takes the time given by SCICLK and the bit rate registers.
 *
 * shortcut: asynchronous mode only. Received characters arrive as soon as
 * there is room, so there are no overruns or line errors; pace them when a
 * guest depends on it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/timer.h"
#include "hw/char/renesas_sci_b.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

enum {
    R_RDR = 0x00 / 4, R_TDR = 0x04 / 4, R_SCR0 = 0x08 / 4,
    R_SCR1 = 0x0c / 4, R_SCR2 = 0x10 / 4, R_SCR3 = 0x14 / 4,
    R_SISSR = 0x1c / 4, R_FCR = 0x24 / 4,
    R_SSR = 0x48 / 4, R_RFSR = 0x50 / 4,
    R_TFSR = 0x54 / 4, R_MMSR = 0x58 / 4, R_XSR0 = 0x5c / 4,
    R_XSR1 = 0x60 / 4,
};

#define SCR0_RE     BIT(0)
#define SCR0_TE     BIT(4)
#define SCR0_RIE    BIT(16)
#define SCR0_TIE    BIT(20)
#define SCR0_TEIE   BIT(21)
#define SCR1_PE     BIT(8)
#define SCR2_BGDM   BIT(4)
#define SCR2_ABCS   BIT(5)
#define SCR2_ABCSE  BIT(6)
#define SCR2_ABCSE2 BIT(7)
#define SCR2_BRME   BIT(16)
#define SCR3_STOP   BIT(14)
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

    qemu_set_irq(s->irq[RENESAS_SCI_B_TEI],
                 (s->regs[R_SCR0] & mask) == mask && !s->tx_busy);
}

static bool sci_b_has_fifo(RenesasSCIBState *s)
{
    return s->regs[R_SCR3] & SCR3_FM;
}

/* The time of some bits on the line */
static int64_t sci_b_bits_ns(RenesasSCIBState *s, int bits)
{
    uint32_t scr2 = s->regs[R_SCR2];
    /* Clocks of the baud rate generator per bit, twice: 2^(2n-1) is 1/2 */
    uint64_t clocks = scr2 & SCR2_ABCSE2 ? 8 : scr2 & SCR2_ABCSE ? 12 :
                      64 >> (!!(scr2 & SCR2_BGDM) + !!(scr2 & SCR2_ABCS));

    clocks = (clocks * bits * (extract32(scr2, 8, 8) + 1))
             << (2 * extract32(scr2, 20, 2));
    if ((scr2 & SCR2_BRME) && extract32(scr2, 24, 8)) {
        clocks = clocks * 256 / extract32(scr2, 24, 8);
    }
    return muldiv64(clocks, NANOSECONDS_PER_SECOND / 2, MAX(s->clk_hz, 1));
}

/* The time of one character */
static int64_t sci_b_char_ns(RenesasSCIBState *s)
{
    uint32_t scr3 = s->regs[R_SCR3];
    int chr = extract32(scr3, 8, 2);

    /* Start bit, data, parity and stop bits */
    return sci_b_bits_ns(s, 1 + (chr == 3 ? 7 : chr == 2 ? 8 : 9) +
                         !!(s->regs[R_SCR1] & SCR1_PE) +
                         (scr3 & SCR3_STOP ? 2 : 1));
}

/* Move the next character to the shifter, if there is one. */
static void sci_b_tx_next(RenesasSCIBState *s, int64_t start)
{
    unsigned trigger = sci_b_has_fifo(s) ? extract32(s->regs[R_FCR], 8, 5) : 0;

    s->tx_busy = s->tx_count > 0;
    if (s->tx_busy) {
        s->tx_shift = s->tx[0];
        s->tx_count--;
        memmove(&s->tx[0], &s->tx[1], s->tx_count);
        s->tx_end = start + sci_b_char_ns(s);
        timer_mod(s->tx_timer, s->tx_end);
        if (s->tx_count <= trigger && (s->regs[R_SCR0] & SCR0_TIE)) {
            qemu_irq_pulse(s->irq[RENESAS_SCI_B_TXI]);
        }
    }
    sci_b_update_tei(s);
}

static void sci_b_tx_done(void *opaque)
{
    RenesasSCIBState *s = opaque;

    if (!s->tx_loading) {
        /* Blocks the emulation, which is fine for a console. */
        qemu_chr_fe_write_all(&s->chr, &s->tx_shift, 1);
    }
    s->tx_loading = false;
    sci_b_tx_next(s, s->tx_end);
}

static void sci_b_tx_abort(RenesasSCIBState *s)
{
    timer_del(s->tx_timer);
    s->tx_busy = s->tx_loading = false;
    s->tx_count = 0;
}

/* The number of characters which sets RDRF and requests RXI */
static unsigned sci_b_rx_trigger(RenesasSCIBState *s)
{
    if (!sci_b_has_fifo(s)) {
        return 1;
    }
    return MAX(1, MIN(extract32(s->regs[R_FCR], 16, 5), RENESAS_SCI_B_FIFO));
}

static void sci_b_rxi(RenesasSCIBState *s)
{
    if (s->regs[R_SCR0] & SCR0_RIE) {
        qemu_irq_pulse(s->irq[RENESAS_SCI_B_RXI]);
    }
}

/*
 * Nothing came for 15 bits, and there is less than the trigger in the FIFO.
 * shortcut: DR always requests RXI; FCR.DRES = 1 (ERI) is not modelled.
 */
static void sci_b_rx_idle(void *opaque)
{
    RenesasSCIBState *s = opaque;

    if (s->rx_count && s->rx_count < sci_b_rx_trigger(s)) {
        s->rx_ready = true;
        sci_b_rxi(s);
    }
}

static int sci_b_can_receive(void *opaque)
{
    RenesasSCIBState *s = opaque;
    int depth = sci_b_has_fifo(s) ? RENESAS_SCI_B_FIFO : 1;

    return s->regs[R_SCR0] & SCR0_RE ? depth - (int)MIN(depth, s->rx_count)
                                     : 0;
}

static void sci_b_receive(void *opaque, const uint8_t *buf, int size)
{
    RenesasSCIBState *s = opaque;

    unsigned trigger = sci_b_rx_trigger(s);
    bool below = s->rx_count < trigger;

    memcpy(&s->rx[s->rx_count], buf, size);
    s->rx_count += size;
    s->rx_ready = false;
    if (s->rx_count < trigger) {
        /* 15 bits are 1.5 characters of 10 bits. */
        timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                               sci_b_char_ns(s) * 3 / 2);
    } else {
        timer_del(s->rx_timer);
        if (below) {
            sci_b_rxi(s);
        }
    }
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
            if (!s->rx_count) {
                s->rx_ready = false;
                timer_del(s->rx_timer);
            }
            qemu_chr_fe_accept_input(&s->chr);
        }
        break;
    case R_SSR:
        val = SSR_RXDMON;
        if (s->rx_count >= sci_b_rx_trigger(s)) {
            val |= SSR_RDRF;
        }
        if (!s->tx_busy) {
            val |= SSR_TEND;
        }
        if (s->tx_count <= (sci_b_has_fifo(s) ?
                            extract32(s->regs[R_FCR], 8, 5) : 0)) {
            val |= SSR_TDRE;
        }
        break;
    case R_TFSR:
        val = s->tx_count;
        break;
    case R_SISSR:
        /* IREF and ITEF follow RE and TE. */
        val = s->regs[R_SCR0] & (SCR0_RE | SCR0_TE);
        break;
    case R_RFSR:
        val = s->rx_count << 8 | s->rx_ready;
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
        if (!sci_b_has_fifo(s)) {
            /* A character which still waits is overwritten. */
            s->tx_count = 0;
        } else if (s->tx_count == RENESAS_SCI_B_FIFO) {
            return;
        }
        s->tx[s->tx_count++] = val;
        if (!s->tx_busy) {
            /*
             * An idle transmitter takes the character from TDR in the next
             * bit time or two. The RX74M needed 1 to 2; this uses 1.
             */
            s->tx_busy = s->tx_loading = true;
            s->tx_end = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        sci_b_bits_ns(s, 1);
            timer_mod(s->tx_timer, s->tx_end);
            sci_b_update_tei(s);
        }
        return;
    case R_SCR0:
        s->regs[reg] = new;
        if (!(new & SCR0_TE)) {
            sci_b_tx_abort(s);
        }
        /*
         * TXI is requested when TE and TIE become 1 together, or without
         * the FIFO also when TIE is 1 before TE; but not by TIE after TE.
         */
        if ((new & SCR0_TE) && (new & SCR0_TIE) && !(old & SCR0_TE) &&
            !(sci_b_has_fifo(s) && (old & SCR0_TIE))) {
            qemu_irq_pulse(s->irq[RENESAS_SCI_B_TXI]);
        }
        sci_b_update_tei(s);
        qemu_chr_fe_accept_input(&s->chr);
        return;
    case R_FCR:
        if (new & FCR_RFRST) {
            s->rx_count = 0;
            s->rx_ready = false;
            timer_del(s->rx_timer);
        }
        if (new & FCR_TFRST) {
            s->tx_count = 0;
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
    s->regs[R_SCR2] = 0x0000ff04;
    s->regs[R_SCR3] = 0x00001203;
    s->regs[R_TDR] = 0xffffffff;
    s->regs[R_FCR] = 0x1f1f0000;
    s->rx_count = 0;
    s->rx_ready = false;
    timer_del(s->rx_timer);
    sci_b_tx_abort(s);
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
    s->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sci_b_tx_done, s);
    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sci_b_rx_idle, s);
}

static void sci_b_finalize(Object *obj)
{
    timer_free(RENESAS_SCI_B(obj)->tx_timer);
    timer_free(RENESAS_SCI_B(obj)->rx_timer);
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
        .instance_finalize = sci_b_finalize,
        .class_init = sci_b_class_init,
    },
};

DEFINE_TYPES(sci_b_types)
