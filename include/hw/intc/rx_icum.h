/*
 * Renesas RX74M Interrupt Controller (ICUM)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_RX_ICUM_H
#define HW_INTC_RX_ICUM_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX_ICUM "rx-icum"
OBJECT_DECLARE_SIMPLE_TYPE(RXICUMState, RX_ICUM)

#define RX_ICUM_SIZE            0x1000
#define RX_ICUM_NR_IRQS         256
#define RX_ICUM_NR_EVENTS       1024

/* NMISR/NMIER bits */
enum {
    RX_ICUM_NMI_IWDT = 0,
    RX_ICUM_NMI_WDT = 1,
    RX_ICUM_NMI_BUS = 12,
    RX_ICUM_NMI_DPFPU = 16,
    RX_ICUM_NR_NMIS = 32,
};

/* Group interrupts */
enum {
    RX_ICUM_GRP_IL0, RX_ICUM_GRP_IL1,
    RX_ICUM_GRP_BL0, RX_ICUM_GRP_BL1,
    RX_ICUM_GRP_AL0, RX_ICUM_GRP_AL1, RX_ICUM_GRP_AL2, RX_ICUM_GRP_AL3,
    RX_ICUM_GRP_AL4, RX_ICUM_GRP_AL5, RX_ICUM_GRP_AL6,
    RX_ICUM_NR_GROUPS,
};

/*
 * QEMU interface:
 *  + unnamed GPIO inputs: the interrupt request of vector n (edge), or its
 *    level for vector 16 (BUSERR)
 *  + named GPIO inputs "event": software selectable interrupt request n
 *  + named GPIO inputs "group": source n % 32 of group n / 32
 *  + named GPIO inputs "nmi": non-maskable interrupt request n of NMISR
 *  + named GPIO input "ack": the CPU accepted this vector
 *  + sysbus IRQ 0..2: RX_CPU_IRQ, RX_CPU_FIR, RX_CPU_NMI
 *  + sysbus MMIO 0: the registers. MemTxAttrs.secure selects the alias.
 */
struct RXICUMState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq fir;
    qemu_irq nmi;

    bool ir[RX_ICUM_NR_IRQS];
    bool buserr;
    uint32_t group[RX_ICUM_NR_GROUPS];      /* request levels */
    uint32_t genable[RX_ICUM_NR_GROUPS][2]; /* [0] Secure, [1] Non-secure */
    uint32_t nmisr;
    uint32_t nmier;
    uint8_t regs[RX_ICUM_SIZE];

    /*
     * The interrupt related part of CPSCU, and the attribute of the group
     * sources. Set by the SoC, which then calls rx_icum_update().
     */
    uint32_t icu0sar[RX_ICUM_NR_IRQS / 32];
    uint32_t group_ns[RX_ICUM_NR_GROUPS];
    bool nmi_ns;
    bool nmicr_ns;
    bool nsace;
    bool prtzc;
};

void rx_icum_update(RXICUMState *s);

#endif
