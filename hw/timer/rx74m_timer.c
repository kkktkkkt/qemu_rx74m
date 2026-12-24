/*
 * Renesas RX74M timers: CMT, CMTW, GPT, WDT, IWDT
 *
 * Reference: RX74M Group User's Manual: Hardware (R01UH1055), sections
 * 24 (GPTW), 28 (CMT), 29 (CMTW), 31 (WDTA) and 32 (IWDT).
 *
 * All channels share one counter model. A channel counts through "phases"
 * 0..period-1; the counter value is derived from the phase, so that down and
 * triangle counting are only another way to look at it. Time is always
 * computed from the start of the count, which keeps periods free of drift.
 *
 * shortcut: GPT only counts and signals overflow/underflow, without compare
 * match, capture, PWM output, dead time and hardware start/stop sources;
 * CMTW has no input capture. WDT/IWDT start by register only (no OFS auto
 * start) and keep counting in sleep mode. Extend when a guest needs them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/timer/rx74m_timer.h"
#include "migration/vmstate.h"

#define IWDTCLK_HZ      16384

/* CMCR, CMWCR */
#define CMCR_CMIE       BIT(6)
#define CMWCR_CMWIE     BIT(3)
#define CMWCR_OC0IE     BIT(6)
#define CMWCR_CMS       BIT(9)
#define CMWIOR_OC0E     BIT(12)
#define CMWIOR_CMWE     BIT(15)

enum {
    R_CMWSTR = 0x00 / 4, R_CMWCR = 0x04 / 4, R_CMWIOR = 0x08 / 4,
    R_CMWCNT = 0x10 / 4, R_CMWCOR = 0x14 / 4,
    R_CMWOCR0 = 0x20 / 4, R_CMWOCR1 = 0x24 / 4,
};

enum {
    R_GTWP = 0x00 / 4, R_GTSTR = 0x04 / 4, R_GTSTP = 0x08 / 4,
    R_GTCLR = 0x0c / 4, R_GTSSR = 0x10 / 4, R_GTPSR = 0x14 / 4,
    R_GTCSR = 0x18 / 4, R_GTCR = 0x2c / 4, R_GTUDDTYC = 0x30 / 4,
    R_GTINTAD = 0x38 / 4, R_GTST = 0x3c / 4, R_GTBER = 0x40 / 4,
    R_GTCNT = 0x48 / 4, R_GTPR = 0x64 / 4, R_GTPBR = 0x68 / 4,
};
#define GTCR_CST        BIT(0)
#define GTBER_BD1       BIT(1)          /* disables the GTPR buffer */
#define GTST_TCFPO      BIT(6)
#define GTST_TCFPU      BIT(7)
#define GTST_TUCF       BIT(15)
#define GTINTAD_GTINTPR_OVF BIT(6)
#define GTINTAD_GTINTPR_UDF BIT(7)

#define WDTSR_UNDFF     BIT(14)
#define WDTSR_REFEF     BIT(15)

/* First counter of each kind */
static const int counter_base[] = {
    [RX74M_TIMER_MMIO_CMT] = 0,
    [RX74M_TIMER_MMIO_CMTW] = RX74M_NR_CMT,
    [RX74M_TIMER_MMIO_GPT] = RX74M_NR_CMT + RX74M_NR_CMTW,
    [RX74M_TIMER_MMIO_WDT] = RX74M_NR_CMT + RX74M_NR_CMTW + RX74M_NR_GPT,
};

static RX74MCounter *counter_of(RX74MTimerState *s, int kind, int ch)
{
    return &s->counter[counter_base[kind] + ch];
}

static bool gpt_is_triangle(uint32_t *r)
{
    return extract32(r[R_GTCR], 18, 1);
}

static bool gpt_is_down(uint32_t *r)
{
    return !gpt_is_triangle(r) && !(r[R_GTUDDTYC] & 1);
}

static uint32_t wdt_top(RX74MTimerState *s, int ch)
{
    static const uint16_t top[2][4] = {
        { 1024, 4096, 8192, 16384 }, { 128, 512, 1024, 2048 },
    };

    return top[ch][s->wdt[ch].cr & 3];
}

/* CMWCR.CMS: 16 or 32 bits of the counter and the compare registers count. */
static int cmtw_bits(uint32_t *r)
{
    return r[R_CMWCR] & CMWCR_CMS ? 16 : 32;
}

static uint64_t cmtw_compare(uint32_t *r, int reg)
{
    return extract32(r[reg], 0, cmtw_bits(r));
}

/* The number of phases, and where a counter beyond them wraps around */
static uint64_t counter_period(RX74MCounter *c, uint64_t *modulus)
{
    RX74MTimerState *s = c->s;
    uint32_t *r;

    *modulus = 1ULL << 32;
    switch (c->kind) {
    case RX74M_TIMER_MMIO_CMT:
        *modulus = 1 << 16;
        return s->cmcor[c->ch] + 1;
    case RX74M_TIMER_MMIO_CMTW:
        r = s->cmtw[c->ch];
        *modulus = 1ULL << cmtw_bits(r);
        switch (extract32(r[R_CMWCR], 13, 3)) {
        case 0:
            return r[R_CMWIOR] & CMWIOR_CMWE ? cmtw_compare(r, R_CMWCOR) + 1
                                             : *modulus;
        case 6:
            return cmtw_compare(r, R_CMWOCR0) + 1;
        case 7:
            return cmtw_compare(r, R_CMWOCR1) + 1;
        default:
            return *modulus;
        }
    case RX74M_TIMER_MMIO_GPT:
        r = s->gpt[c->ch];
        *modulus = 1ULL << 33;
        if (gpt_is_triangle(r)) {
            return MAX(2ULL * r[R_GTPR], 1);
        }
        return (uint64_t)r[R_GTPR] + 1;
    default:
        return wdt_top(s, c->ch);
    }
}

static uint64_t counter_ticks(RX74MCounter *c, int64_t now)
{
    return muldiv64(now - c->start_ns, c->hz, NANOSECONDS_PER_SECOND) / c->div;
}

static int64_t counter_tick_ns(RX74MCounter *c, uint64_t tick)
{
    return c->start_ns + muldiv64_round_up(tick * c->div,
                                           NANOSECONDS_PER_SECOND, c->hz);
}

static uint64_t counter_phase_at(RX74MCounter *c, uint64_t tick)
{
    uint64_t modulus, period = counter_period(c, &modulus);

    tick -= c->start_tick;
    if (c->start_phase < period) {
        return (c->start_phase + tick) % period;
    }
    if (tick < modulus - c->start_phase) {
        return c->start_phase + tick;
    }
    return (tick - (modulus - c->start_phase)) % period;
}

static uint64_t counter_phase(RX74MCounter *c)
{
    if (!c->run) {
        return c->start_phase;
    }
    return counter_phase_at(c, counter_ticks(c,
                                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)));
}

/* Conversion between phase and counter value. It is its own inverse. */
static uint64_t counter_value(RX74MCounter *c, uint64_t phase)
{
    uint32_t *r;

    switch (c->kind) {
    case RX74M_TIMER_MMIO_GPT:
        r = c->s->gpt[c->ch];
        if (gpt_is_down(r)) {
            return phase <= r[R_GTPR] ? r[R_GTPR] - phase : 0;
        }
        if (gpt_is_triangle(r) && phase > r[R_GTPR]) {
            return phase < 2ULL * r[R_GTPR] ? 2ULL * r[R_GTPR] - phase : 0;
        }
        return phase;
    case RX74M_TIMER_MMIO_WDT:
    case RX74M_TIMER_MMIO_IWDT:
        return wdt_top(c->s, c->ch) - 1 - phase;
    default:
        return phase;
    }
}

/*
 * The phases of which the end is an event. Bit n of the return value says
 * that phase[n] is in use; n is the argument of counter_event().
 */
static int counter_events(RX74MCounter *c, uint64_t phase[3])
{
    RX74MTimerState *s = c->s;
    uint64_t modulus, period = counter_period(c, &modulus);
    uint32_t *r;
    int mask = 0;

    switch (c->kind) {
    case RX74M_TIMER_MMIO_CMT:
        phase[0] = period - 1;
        return s->cmcr[c->ch] & CMCR_CMIE ? 1 : 0;
    case RX74M_TIMER_MMIO_CMTW:
        r = s->cmtw[c->ch];
        phase[0] = cmtw_compare(r, R_CMWCOR);
        phase[1] = cmtw_compare(r, R_CMWOCR0);
        phase[2] = cmtw_compare(r, R_CMWOCR1);
        if ((r[R_CMWCR] & CMWCR_CMWIE) && (r[R_CMWIOR] & CMWIOR_CMWE)) {
            mask |= 1;
        }
        for (int i = 0; i < 2; i++) {
            if ((r[R_CMWCR] & (CMWCR_OC0IE << i)) &&
                (r[R_CMWIOR] & (CMWIOR_OC0E << i))) {
                mask |= 2 << i;
            }
        }
        return mask;
    case RX74M_TIMER_MMIO_GPT:
        r = s->gpt[c->ch];
        phase[0] = period - 1;
        if (gpt_is_triangle(r) && r[R_GTPR]) {
            phase[1] = r[R_GTPR] - 1;
            mask = 2;
        }
        return mask | 1;
    default:
        /* 0 is the last value; the underflow happens at its end. */
        phase[0] = period - 1;
        return 1;
    }
}

static void counter_schedule(RX74MCounter *c, uint64_t tick)
{
    uint64_t modulus, period = counter_period(c, &modulus);
    uint64_t phase = counter_phase_at(c, tick);
    uint64_t ev[3], best = UINT64_MAX;
    int mask = counter_events(c, ev);

    for (int i = 0; i < ARRAY_SIZE(ev); i++) {
        uint64_t delta;

        if (!(mask & (1 << i)) || ev[i] >= period) {
            continue;
        }
        if (phase >= period) {
            delta = modulus - phase + ev[i] + 1;
        } else if (phase <= ev[i]) {
            delta = ev[i] - phase + 1;
        } else {
            delta = period - phase + ev[i] + 1;
        }
        best = MIN(best, delta);
    }
    if (best == UINT64_MAX) {
        timer_del(c->timer);
        return;
    }
    c->next_tick = tick + best;
    timer_mod(c->timer, counter_tick_ns(c, c->next_tick));
}

static void counter_expired(void *opaque);

/*
 * Stop at the current phase, before a register changes the counting. If the
 * counter goes on with the same clock, it keeps the time within a tick.
 */
static void counter_pause(RX74MCounter *c)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    /* Without -icount an event may be late: do not lose it. */
    while (c->run && timer_pending(c->timer) &&
           timer_expired(c->timer, now)) {
        timer_del(c->timer);
        counter_expired(c);
    }
    c->resume = c->run;
    if (c->run) {
        uint64_t tick = counter_ticks(c, now);

        c->start_phase = counter_phase_at(c, tick);
        c->start_tick = tick;
        c->run = false;
    }
    timer_del(c->timer);
}

static void counter_start(RX74MCounter *c, uint32_t hz, uint32_t div)
{
    if (!hz) {
        return;
    }
    c->run = true;
    if (!c->resume || c->hz != hz || c->div != div) {
        c->hz = hz;
        c->div = div;
        c->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        c->start_tick = 0;
    }
    counter_schedule(c, c->start_tick);
}

/* Set the counter running or not, as the registers say. */
static void counter_update(RX74MCounter *c)
{
    static const uint16_t cmt_div[] = { 8, 32, 128, 512 };
    RX74MTimerState *s = c->s;
    uint32_t *r;

    switch (c->kind) {
    case RX74M_TIMER_MMIO_CMT:
        if (extract32(s->cmstr[c->ch / 2], c->ch % 2, 1)) {
            counter_start(c, s->pclkb_hz, cmt_div[s->cmcr[c->ch] & 3]);
        }
        break;
    case RX74M_TIMER_MMIO_CMTW:
        r = s->cmtw[c->ch];
        if (r[R_CMWSTR] & 1) {
            counter_start(c, s->pclkb_hz, cmt_div[r[R_CMWCR] & 3]);
        }
        break;
    case RX74M_TIMER_MMIO_GPT:
        r = s->gpt[c->ch];
        if (r[R_GTCR] & GTCR_CST) {
            counter_start(c, s->gpt_hz,
                          1 << MIN(extract32(r[R_GTCR], 23, 4), 10));
        }
        break;
    }
}

static void wdt_expire(RX74MTimerState *s, int ch, uint16_t flag)
{
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_WDT, ch);

    counter_pause(c);
    s->wdt[ch].started = false;
    s->wdt[ch].flags |= flag;
    qemu_irq_pulse(s->irq[(s->wdt[ch].rcr & 0x80 ? RX74M_TIMER_WDT_RESET
                                                 : RX74M_TIMER_WDT_IRQ) + ch]);
}

/* Buffered period: GTPBR goes to GTPR. Returns true if this changes it. */
static bool gpt_load_period(uint32_t *r)
{
    if ((r[R_GTBER] & GTBER_BD1) || !extract32(r[R_GTBER], 20, 2) ||
        r[R_GTPR] == r[R_GTPBR]) {
        return false;
    }
    r[R_GTPR] = r[R_GTPBR];
    return true;
}

/* Returns true if the event changed the counting. */
static bool counter_event(RX74MCounter *c, int n)
{
    RX74MTimerState *s = c->s;
    uint32_t *r;

    switch (c->kind) {
    case RX74M_TIMER_MMIO_CMT:
        qemu_irq_pulse(s->irq[RX74M_TIMER_CMI + c->ch]);
        return false;
    case RX74M_TIMER_MMIO_CMTW:
        qemu_irq_pulse(s->irq[n == 0 ? RX74M_TIMER_CMWI + c->ch :
                              RX74M_TIMER_CMTW_OC + c->ch * 2 + n - 1]);
        return false;
    case RX74M_TIMER_MMIO_GPT:
        r = s->gpt[c->ch];
        if (gpt_is_down(r) || (gpt_is_triangle(r) && n == 0)) {
            r[R_GTST] |= GTST_TCFPU;
            if (r[R_GTINTAD] & GTINTAD_GTINTPR_UDF) {
                qemu_irq_pulse(s->irq[RX74M_TIMER_GPT_UDF + c->ch]);
            }
        } else {
            r[R_GTST] |= GTST_TCFPO;
            if (r[R_GTINTAD] & GTINTAD_GTINTPR_OVF) {
                qemu_irq_pulse(s->irq[RX74M_TIMER_GPT_OVF + c->ch]);
            }
        }
        /*
         * GTBER.PR: GTPR is loaded from GTPBR at the end of a cycle.
         * shortcut: GTPDBR (double buffer) is not used as a second stage.
         */
        return n == 0 && gpt_load_period(r);
    default:
        wdt_expire(s, c->ch, WDTSR_UNDFF);
        return false;
    }
}

static void counter_expired(void *opaque)
{
    RX74MCounter *c = opaque;
    uint64_t tick = c->next_tick;
    uint64_t last = counter_phase_at(c, tick - 1);
    bool restart = false;
    uint64_t ev[3];
    int mask = counter_events(c, ev);

    for (int i = 0; i < ARRAY_SIZE(ev); i++) {
        if ((mask & (1 << i)) && ev[i] == last) {
            restart |= counter_event(c, i);
        }
    }
    if (!c->run) {
        return;
    }
    if (restart) {
        c->start_phase = 0;
        c->start_tick = tick;
    }
    counter_schedule(c, tick);
}

void rx74m_timer_set_clocks(RX74MTimerState *s, uint32_t pclkb_hz,
                            uint32_t gpt_hz)
{
    if (s->pclkb_hz == pclkb_hz && s->gpt_hz == gpt_hz) {
        return;
    }
    s->pclkb_hz = pclkb_hz;
    s->gpt_hz = gpt_hz;
    for (int i = 0; i < RX74M_NR_COUNTERS; i++) {
        RX74MCounter *c = &s->counter[i];
        uint32_t hz = c->kind == RX74M_TIMER_MMIO_GPT ? gpt_hz : pclkb_hz;

        if (c->run && c->kind != RX74M_TIMER_MMIO_IWDT) {
            counter_pause(c);
            counter_start(c, hz, c->div);
        }
    }
}

/* CMT */

static uint64_t cmt_read(void *opaque, hwaddr addr, unsigned size)
{
    RX74MTimerState *s = opaque;
    int unit = addr >> 4;
    int ch = unit * 2 + ((addr & 0xf) >= 8);

    switch (addr & 0xf) {
    case 0x0:
        return s->cmstr[unit];
    case 0x2:
    case 0x8:
        return s->cmcr[ch] | 0x80;
    case 0x4:
    case 0xa:
        return counter_phase(counter_of(s, RX74M_TIMER_MMIO_CMT, ch));
    case 0x6:
    case 0xc:
        return s->cmcor[ch];
    default:
        return 0;
    }
}

static void cmt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX74MTimerState *s = opaque;
    int unit = addr >> 4;
    int ch = unit * 2 + ((addr & 0xf) >= 8);
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_CMT, ch);

    if ((addr & 0xf) == 0) {
        uint16_t changed = s->cmstr[unit] ^ val;

        s->cmstr[unit] = val & 3;
        for (int i = 0; i < 2; i++) {
            if (extract32(changed, i, 1)) {
                counter_pause(&c[i]);
                counter_update(&c[i]);
            }
        }
        return;
    }
    counter_pause(c);
    switch (addr & 0xf) {
    case 0x2:
    case 0x8:
        s->cmcr[ch] = val & 0x43;
        break;
    case 0x4:
    case 0xa:
        c->start_phase = val;
        break;
    case 0x6:
    case 0xc:
        s->cmcor[ch] = val;
        break;
    }
    counter_update(c);
}

static const MemoryRegionOps cmt_ops = {
    .read = cmt_read,
    .write = cmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 2,
    .impl.max_access_size = 2,
};

/* CMTW */

static uint64_t cmtw_read(void *opaque, hwaddr addr, unsigned size)
{
    RX74MTimerState *s = opaque;
    int ch = addr >> 6;
    int reg = (addr & 0x3f) / 4;
    uint32_t val = s->cmtw[ch][reg];

    if (reg == R_CMWCNT) {
        val = counter_phase(counter_of(s, RX74M_TIMER_MMIO_CMTW, ch));
    }
    return extract32(val, (addr & 3) * 8, size * 8);
}

static void cmtw_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX74MTimerState *s = opaque;
    int ch = addr >> 6;
    int reg = (addr & 0x3f) / 4;
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_CMTW, ch);

    counter_pause(c);
    val = deposit32(reg == R_CMWCNT ? c->start_phase : s->cmtw[ch][reg],
                    (addr & 3) * 8, size * 8, val);
    if (reg == R_CMWCNT) {
        c->start_phase = extract32(val, 0, cmtw_bits(s->cmtw[ch]));
    } else {
        s->cmtw[ch][reg] = val;
    }
    counter_update(c);
}

static const MemoryRegionOps cmtw_ops = {
    .read = cmtw_read,
    .write = cmtw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 2,
    .valid.max_access_size = 4,
};

/* GPT */

static uint32_t gpt_read_reg(RX74MTimerState *s, int ch, int reg)
{
    uint32_t *r = s->gpt[ch];
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_GPT, ch);
    uint32_t val = 0;

    switch (reg) {
    case R_GTSTR:
    case R_GTSTP:
        for (int i = 0; i < RX74M_NR_GPT; i++) {
            val |= (s->gpt[i][R_GTCR] & GTCR_CST) << i;
        }
        return reg == R_GTSTR ? val : (uint16_t)~val;
    case R_GTCLR:
        return 0;
    case R_GTCNT:
        return counter_value(c, counter_phase(c));
    case R_GTST:
        /* TUCF: counting up */
        val = r[R_GTST] & ~GTST_TUCF;
        if (gpt_is_triangle(r) ? counter_phase(c) < MAX(r[R_GTPR], 1)
                               : !gpt_is_down(r)) {
            val |= GTST_TUCF;
        }
        return val;
    default:
        return r[reg];
    }
}

static uint64_t gpt_read(void *opaque, hwaddr addr, unsigned size)
{
    return extract32(gpt_read_reg(opaque, addr >> 8, (addr & 0xff) / 4),
                     (addr & 3) * 8, size * 8);
}

/* Software start, stop and clear act on all the channels which allow it. */
static void gpt_control(RX74MTimerState *s, int reg, uint32_t channels)
{
    static const int source[] = {
        [R_GTSTR] = R_GTSSR, [R_GTSTP] = R_GTPSR, [R_GTCLR] = R_GTCSR,
    };

    for (int i = 0; i < RX74M_NR_GPT; i++) {
        RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_GPT, i);
        uint32_t *r = s->gpt[i];

        if (!extract32(channels, i, 1) || !(r[source[reg]] & BIT(31))) {
            continue;
        }
        counter_pause(c);
        if (reg == R_GTCLR) {
            /* A down counter is cleared to GTPR. */
            c->start_phase = 0;
            if ((r[R_GTCR] & GTCR_CST) && !gpt_is_triangle(r)) {
                gpt_load_period(r);
            }
        } else {
            r[R_GTCR] = deposit32(r[R_GTCR], 0, 1, reg == R_GTSTR);
        }
        counter_update(c);
    }
}

static void gpt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX74MTimerState *s = opaque;
    int ch = addr >> 8;
    int reg = (addr & 0xff) / 4;
    uint32_t *r = s->gpt[ch];
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_GPT, ch);
    uint32_t cnt;

    if (size != 4) {
        /* Only 32-bit writes have an effect. */
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m_gpt%d: %d-bit write to 0x%02x "
                      "ignored\n", ch, size * 8, reg * 4);
        return;
    }
    if (reg == R_GTWP) {
        if (extract32(val, 8, 8) == 0xa5) {
            r[R_GTWP] = val & 0x1f;
        }
        return;
    }
    if (reg <= R_GTCLR) {
        /* These have their own protection: STRWP, STPWP, CLRWP. */
        if (!(r[R_GTWP] & (1 << reg))) {
            gpt_control(s, reg, val);
        }
        return;
    }
    if (r[R_GTWP] & 1) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m_gpt%d: write to 0x%02x while "
                      "GTWP.WP is set\n", ch, reg * 4);
        return;
    }

    switch (reg) {
    case R_GTST:
        /* The flags can only be cleared. */
        r[R_GTST] &= val;
        break;
    case R_GTCNT:
        counter_pause(c);
        c->start_phase = counter_value(c, val);
        counter_update(c);
        break;
    case R_GTCR:
    case R_GTUDDTYC:
    case R_GTPR:
        /*
         * These change what a phase means. Keep the counter value.
         * shortcut: the direction and the period change at once instead of
         * at the end of the cycle, which only matters while counting.
         */
        counter_pause(c);
        cnt = counter_value(c, c->start_phase);
        r[reg] = val;
        c->start_phase = counter_value(c, cnt);
        counter_update(c);
        break;
    default:
        r[reg] = val;
        break;
    }
}

static const MemoryRegionOps gpt_ops = {
    .read = gpt_read,
    .write = gpt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* WDT and IWDT */

static void wdt_refresh(RX74MTimerState *s, int ch)
{
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_WDT, ch);
    uint32_t top = wdt_top(s, ch);
    uint32_t cnt = counter_value(c, counter_phase(c));
    int cks = extract32(s->wdt[ch].cr, 4, 4);
    /* The window in quarters of the count: end <= counter < start */
    int end = 3 - extract32(s->wdt[ch].cr, 8, 2);
    int start = extract32(s->wdt[ch].cr, 12, 2) + 1;
    uint32_t div;

    if (start <= end) {
        end = 0;
    }

    if (s->wdt[ch].started &&
        (cnt >= top * start / 4 || cnt < top * end / 4)) {
        wdt_expire(s, ch, WDTSR_REFEF);
        return;
    }
    if (ch == 0) {
        static const uint16_t wdt_div[16] = {
            [1] = 4, [4] = 64, [15] = 128, [6] = 512, [7] = 2048, [8] = 8192,
        };
        div = wdt_div[cks];
    } else {
        static const uint16_t iwdt_div[16] = {
            [0] = 1, [2] = 16, [3] = 32, [4] = 64, [15] = 128, [5] = 256,
        };
        div = iwdt_div[cks];
    }
    if (!div) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx74m_wdt: CKS = %d is prohibited\n",
                      cks);
        return;
    }
    s->wdt[ch].started = true;
    counter_pause(c);
    c->start_phase = 0;
    counter_start(c, ch ? IWDTCLK_HZ : s->pclkb_hz, div);
}

static uint64_t wdt_do_read(RX74MTimerState *s, int ch, hwaddr addr)
{
    RX74MCounter *c = counter_of(s, RX74M_TIMER_MMIO_WDT, ch);

    switch (addr) {
    case 0x0:
        return 0xff;
    case 0x2:
        return s->wdt[ch].cr;
    case 0x4:
        return s->wdt[ch].flags |
               (s->wdt[ch].started ? counter_value(c, counter_phase(c)) : 0);
    case 0x6:
        return s->wdt[ch].rcr;
    case 0x8:
        return s->wdt[ch].cstpr;
    default:
        return 0;
    }
}

static void wdt_do_write(RX74MTimerState *s, int ch, hwaddr addr, uint16_t val)
{
    uint8_t old;

    switch (addr) {
    case 0x0:
        old = s->wdt[ch].rr;
        s->wdt[ch].rr = val;
        if (old == 0x00 && (val & 0xff) == 0xff) {
            wdt_refresh(s, ch);
        }
        break;
    case 0x4:
        s->wdt[ch].flags &= val;
        break;
    case 0x2:
    case 0x6:
    case 0x8:
        /* Each can be written once after a reset, until the count starts. */
        if (s->wdt[ch].started || (s->wdt[ch].written & (1 << (addr / 2)))) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx74m_%swdt: second write to "
                          "0x%02x ignored\n", ch ? "i" : "", (int)addr);
            break;
        }
        s->wdt[ch].written |= 1 << (addr / 2);
        if (addr == 0x2) {
            s->wdt[ch].cr = val & 0x33f3;
        } else if (addr == 0x6) {
            s->wdt[ch].rcr = val & 0x80;
        } else {
            s->wdt[ch].cstpr = val & 0x80;
        }
        break;
    }
}

static uint64_t wdt_read(void *opaque, hwaddr addr, unsigned size)
{
    return wdt_do_read(opaque, 0, addr);
}

static void wdt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    wdt_do_write(opaque, 0, addr, val);
}

static uint64_t iwdt_read(void *opaque, hwaddr addr, unsigned size)
{
    return wdt_do_read(opaque, 1, addr);
}

static void iwdt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    wdt_do_write(opaque, 1, addr, val);
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read,
    .write = wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.max_access_size = 2,
};

static const MemoryRegionOps iwdt_ops = {
    .read = iwdt_read,
    .write = iwdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.max_access_size = 2,
};

static void rx74m_timer_reset_hold(Object *obj, ResetType type)
{
    RX74MTimerState *s = RX74M_TIMER(obj);

    for (int i = 0; i < RX74M_NR_COUNTERS; i++) {
        s->counter[i].run = false;
        s->counter[i].start_phase = 0;
        s->counter[i].resume = false;
        timer_del(s->counter[i].timer);
    }
    memset(s->cmstr, 0, sizeof(s->cmstr));
    memset(s->cmcr, 0, sizeof(s->cmcr));
    memset(s->cmcor, 0xff, sizeof(s->cmcor));
    memset(s->cmtw, 0, sizeof(s->cmtw));
    for (int i = 0; i < RX74M_NR_CMTW; i++) {
        s->cmtw[i][R_CMWCOR] = UINT32_MAX;
        s->cmtw[i][R_CMWOCR0] = UINT32_MAX;
        s->cmtw[i][R_CMWOCR1] = UINT32_MAX;
    }
    memset(s->gpt, 0, sizeof(s->gpt));
    for (int i = 0; i < RX74M_NR_GPT; i++) {
        s->gpt[i][R_GTUDDTYC] = 1;
        s->gpt[i][R_GTPR] = UINT32_MAX;
        s->gpt[i][R_GTPBR] = UINT32_MAX;
    }
    for (int i = 0; i < RX74M_NR_WDT; i++) {
        s->wdt[i].rr = 0xff;
        s->wdt[i].cr = 0x33f3;
        s->wdt[i].rcr = 0x80;
        s->wdt[i].cstpr = 0x80;
        s->wdt[i].written = 0;
        s->wdt[i].started = false;
        s->wdt[i].flags = 0;
    }
}

static void rx74m_timer_init(Object *obj)
{
    SysBusDevice *d = SYS_BUS_DEVICE(obj);
    RX74MTimerState *s = RX74M_TIMER(obj);
    static const struct {
        const char *name;
        const MemoryRegionOps *ops;
        uint32_t size;
        int channels;
    } kinds[RX74M_TIMER_NR_MMIO] = {
        { "rx74m-cmt", &cmt_ops, 0x20, RX74M_NR_CMT },
        { "rx74m-cmtw", &cmtw_ops, 0x80, RX74M_NR_CMTW },
        { "rx74m-gpt", &gpt_ops, 0x1000, RX74M_NR_GPT },
        { "rx74m-wdt", &wdt_ops, 0x10, 1 },
        { "rx74m-iwdt", &iwdt_ops, 0x10, 1 },
    };
    RX74MCounter *c = s->counter;

    for (int kind = 0; kind < RX74M_TIMER_NR_MMIO; kind++) {
        memory_region_init_io(&s->iomem[kind], obj, kinds[kind].ops, s,
                              kinds[kind].name, kinds[kind].size);
        sysbus_init_mmio(d, &s->iomem[kind]);
        for (int ch = 0; ch < kinds[kind].channels; ch++, c++) {
            c->s = s;
            c->kind = kind;
            /* The IWDT is channel 1 of the watchdogs. */
            c->ch = kind == RX74M_TIMER_MMIO_IWDT ? 1 : ch;
            c->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, counter_expired, c);
        }
    }
    for (int i = 0; i < RX74M_TIMER_NR_IRQS; i++) {
        sysbus_init_irq(d, &s->irq[i]);
    }
}

static void rx74m_timer_finalize(Object *obj)
{
    RX74MTimerState *s = RX74M_TIMER(obj);

    for (int i = 0; i < RX74M_NR_COUNTERS; i++) {
        timer_free(s->counter[i].timer);
    }
}

static const VMStateDescription vmstate_rx74m_timer = {
    .name = TYPE_RX74M_TIMER,
    .unmigratable = 1,
};

static void rx74m_timer_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_rx74m_timer;
    rc->phases.hold = rx74m_timer_reset_hold;
}

static const TypeInfo rx74m_timer_types[] = {
    {
        .name = TYPE_RX74M_TIMER,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RX74MTimerState),
        .instance_init = rx74m_timer_init,
        .instance_finalize = rx74m_timer_finalize,
        .class_init = rx74m_timer_class_init,
    },
};

DEFINE_TYPES(rx74m_timer_types)
