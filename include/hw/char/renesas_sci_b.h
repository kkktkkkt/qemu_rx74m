/*
 * Renesas SCI with the 32-bit register layout (RSCI of the RX74M)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_RENESAS_SCI_B_H
#define HW_CHAR_RENESAS_SCI_B_H

#include "chardev/char-fe.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RENESAS_SCI_B "renesas-sci-b"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasSCIBState, RENESAS_SCI_B)

#define RENESAS_SCI_B_SIZE      0x100
#define RENESAS_SCI_B_FIFO      16

/* sysbus IRQs: RXI and TXI are pulses, TEI is a level */
enum {
    RENESAS_SCI_B_RXI,
    RENESAS_SCI_B_TXI,
    RENESAS_SCI_B_TEI,
    RENESAS_SCI_B_NR_IRQS,
};

struct RenesasSCIBState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    CharFrontend chr;
    qemu_irq irq[RENESAS_SCI_B_NR_IRQS];

    uint32_t regs[RENESAS_SCI_B_SIZE / 4];
    uint8_t rx[RENESAS_SCI_B_FIFO];
    unsigned rx_count;
    bool rx_ready;              /* RFSR.DR */
    QEMUTimer *rx_timer;

    /* Transmission: tx[] is TDR or the FIFO, tx_shift is in the shifter */
    QEMUTimer *tx_timer;
    int64_t tx_end;
    bool tx_busy;
    bool tx_loading;            /* the first character is not in TSR yet */
    uint8_t tx_shift;
    uint8_t tx[RENESAS_SCI_B_FIFO];
    unsigned tx_count;

    /* SCICLK, set by the SoC */
    uint32_t clk_hz;
};

#endif
