/*
 * Renesas RX74M timers: CMT, CMTW, GPT, WDT, IWDT
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_RX74M_TIMER_H
#define HW_TIMER_RX74M_TIMER_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX74M_TIMER "rx74m-timer"
OBJECT_DECLARE_SIMPLE_TYPE(RX74MTimerState, RX74M_TIMER)

#define RX74M_NR_CMT    4
#define RX74M_NR_CMTW   2
#define RX74M_NR_GPT    16
#define RX74M_NR_WDT    2       /* WDT, IWDT */
#define RX74M_NR_COUNTERS \
    (RX74M_NR_CMT + RX74M_NR_CMTW + RX74M_NR_GPT + RX74M_NR_WDT)

/* sysbus MMIO regions */
enum {
    RX74M_TIMER_MMIO_CMT,
    RX74M_TIMER_MMIO_CMTW,
    RX74M_TIMER_MMIO_GPT,
    RX74M_TIMER_MMIO_WDT,
    RX74M_TIMER_MMIO_IWDT,
    RX74M_TIMER_NR_MMIO,
};

/* sysbus IRQs; all of them are pulses */
enum {
    RX74M_TIMER_CMI = 0,
    RX74M_TIMER_CMWI = RX74M_TIMER_CMI + RX74M_NR_CMT,
    RX74M_TIMER_CMTW_OC = RX74M_TIMER_CMWI + RX74M_NR_CMTW,
    RX74M_TIMER_GPT_OVF = RX74M_TIMER_CMTW_OC + RX74M_NR_CMTW * 2,
    RX74M_TIMER_GPT_UDF = RX74M_TIMER_GPT_OVF + RX74M_NR_GPT,
    RX74M_TIMER_WDT_IRQ = RX74M_TIMER_GPT_UDF + RX74M_NR_GPT,
    RX74M_TIMER_WDT_RESET = RX74M_TIMER_WDT_IRQ + RX74M_NR_WDT,
    RX74M_TIMER_NR_IRQS = RX74M_TIMER_WDT_RESET + RX74M_NR_WDT,
};

typedef struct RX74MCounter {
    RX74MTimerState *s;
    int kind;                   /* RX74M_TIMER_MMIO_* */
    int ch;                     /* channel of that kind */
    QEMUTimer *timer;
    bool run;
    uint32_t hz;                /* clock before the prescaler */
    uint32_t div;               /* prescaler */
    int64_t start_ns;           /* the time of tick 0 */
    uint64_t start_tick;        /* the last tick a register was changed */
    uint64_t start_phase;       /* the phase at start_tick */
    bool resume;                /* paused while running: ticks go on */
    uint64_t next_tick;         /* the tick the timer is set to */
} RX74MCounter;

struct RX74MTimerState {
    SysBusDevice parent_obj;

    MemoryRegion iomem[RX74M_TIMER_NR_MMIO];
    qemu_irq irq[RX74M_TIMER_NR_IRQS];
    RX74MCounter counter[RX74M_NR_COUNTERS];

    uint32_t pclkb_hz;
    uint32_t gpt_hz;

    uint16_t cmstr[RX74M_NR_CMT / 2];
    uint16_t cmcr[RX74M_NR_CMT];
    uint16_t cmcor[RX74M_NR_CMT];

    uint32_t cmtw[RX74M_NR_CMTW][0x40 / 4];
    uint32_t gpt[RX74M_NR_GPT][0x100 / 4];

    struct {
        uint8_t rr;
        uint16_t cr;
        uint16_t flags;         /* UNDFF, REFEF: survive a reset */
        uint8_t rcr;
        uint8_t cstpr;
        uint8_t written;        /* the registers which are locked now */
        bool started;
    } wdt[RX74M_NR_WDT];
};

/* The SoC calls this when the clock generation circuit is reprogrammed. */
void rx74m_timer_set_clocks(RX74MTimerState *s, uint32_t pclkb_hz,
                            uint32_t gpt_hz);

#endif
