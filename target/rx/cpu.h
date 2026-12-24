/*
 *  RX emulation definition
 *
 *  Copyright (c) 2019 Yoshinori Sato
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef RX_CPU_H
#define RX_CPU_H

#include "qemu/bitops.h"
#include "hw/core/registerfields.h"
#include "cpu-qom.h"

#include "exec/cpu-common.h"
#include "exec/cpu-interrupt.h"
#include "qemu/cpu-float.h"

#ifdef CONFIG_USER_ONLY
#error "RX does not support user mode emulation"
#endif

/* PSW define */
REG32(PSW, 0)
FIELD(PSW, C, 0, 1)
FIELD(PSW, Z, 1, 1)
FIELD(PSW, S, 2, 1)
FIELD(PSW, O, 3, 1)
FIELD(PSW, I, 16, 1)
FIELD(PSW, U, 17, 1)
FIELD(PSW, PM, 20, 1)
FIELD(PSW, IPL, 24, 5)              /* 4 bits before RXv3E */

/* FPSW define */
REG32(FPSW, 0)
FIELD(FPSW, RM, 0, 2)
FIELD(FPSW, CV, 2, 1)
FIELD(FPSW, CO, 3, 1)
FIELD(FPSW, CZ, 4, 1)
FIELD(FPSW, CU, 5, 1)
FIELD(FPSW, CX, 6, 1)
FIELD(FPSW, CE, 7, 1)
FIELD(FPSW, CAUSE, 2, 6)
FIELD(FPSW, DN, 8, 1)
FIELD(FPSW, EV, 10, 1)
FIELD(FPSW, EO, 11, 1)
FIELD(FPSW, EZ, 12, 1)
FIELD(FPSW, EU, 13, 1)
FIELD(FPSW, EX, 14, 1)
FIELD(FPSW, ENABLE, 10, 5)
FIELD(FPSW, FV, 26, 1)
FIELD(FPSW, FO, 27, 1)
FIELD(FPSW, FZ, 28, 1)
FIELD(FPSW, FU, 29, 1)
FIELD(FPSW, FX, 30, 1)
FIELD(FPSW, FLAGS, 26, 4)
FIELD(FPSW, FS, 31, 1)

/* RXv3E Protect Zone control registers */
REG32(WID, 0)
FIELD(WID, WID, 0, 2)
FIELD(WID, BWID, 8, 2)
FIELD(WID, BITW, 16, 2)
FIELD(WID, BWI, 31, 1)

REG32(IVC, 0)
FIELD(IVC, BWINM, 0, 8)
FIELD(IVC, UIR, 16, 2)
FIELD(IVC, NSIC, 24, 1)
FIELD(IVC, EXCSE, 28, 1)

/* World ID (WID.WID) */
enum {
    RX_WORLD_ROOT = 0,
    RX_WORLD_SECURE = 1,
    RX_WORLD_NONSECURE = 2,
    RX_NUM_WORLDS = 3,
};

/* Security attribution unit */
REG32(SAU_AAS, 0x0)
REG32(SAU_SESTS, 0x4)
FIELD(SAU_SESTS, ISER, 0, 1)
FIELD(SAU_SESTS, DSER, 1, 1)
REG32(SAU_SECLR, 0x8)
REG32(SAU_SEA, 0xc)

/* TB flags: PSW.PM and PSW.U at their PSW position, plus the world */
REG32(TBFLAGS, 0)
FIELD(TBFLAGS, WORLD, 0, 2)

/* MMU index: bit 0 = user mode, bit 1 = Non-secure world */
#define RX_MMU_USER       1
#define RX_MMU_NONSECURE  2

/* DPSW: same flag layout as FPSW, plus DFX/DFS on the same bits */
REG32(DECNT, 0)
FIELD(DECNT, EHM, 0, 1)
FIELD(DECNT, EHS, 16, 1)

enum {
    NUM_REGS = 16,
    NUM_SAVE_BANKS = 16,
};

#define RX_EXCP_TRAP_COUNT          0x100

enum {
    RX_EXCP_SECURE                  = 2,
    RX_EXCP_PRIVILEGE_VIOLATION     = 20,
    RX_EXCP_ACCESS                  = 21,
    RX_EXCP_ILLEGAL_INSTRUCTION     = 23,
    RX_EXCP_ADDRESS                 = 24,
    RX_EXCP_FPU                     = 25,
    RX_EXCP_NMI                     = 30,
    RX_EXCP_TRAP_BASE               = 0x100, /* Up to RX_EXCP_TRAP_COUNT */
    RX_EXCP_TRCALL_BASE             = 0x200, /* Up to RX_EXCP_TRAP_COUNT */
    RX_EXCP_IRQ                     = 0x300,
    RX_EXCP_FIR,
};

/* Control registers which have one instance per world */
typedef struct RXWorldRegs {
    uint32_t isp;
    uint32_t intb;
    uint32_t extb;
    uint32_t bpsw;
    uint32_t bpc;
} RXWorldRegs;

/* Register bank for the SAVE/RSTR instructions */
typedef struct RXSaveBank {
    uint32_t regs[NUM_REGS - 1];
    uint32_t usp;
    uint32_t fpsw;
    uint64_t acc[2];
    int64_t acc_gu[2];
} RXSaveBank;

typedef struct CPUArchState {
    /* CPU registers */
    uint32_t regs[NUM_REGS];    /* general registers */
    uint32_t psw_o;             /* O bit of status register */
    uint32_t psw_s;             /* S bit of status register */
    uint32_t psw_z;             /* Z bit of status register */
    uint32_t psw_c;             /* C bit of status register */
    uint32_t psw_u;
    uint32_t psw_i;
    uint32_t psw_pm;
    uint32_t psw_ipl;
    uint32_t bpsw;              /* backup status */
    uint32_t bpc;               /* backup pc */
    uint32_t isp;               /* global base register */
    uint32_t usp;               /* vector base register */
    uint32_t pc;                /* program counter */
    uint32_t intb;              /* interrupt vector */
    uint32_t fintv;
    uint32_t fpsw;
    uint64_t acc[2];            /* accumulator bits 63-0 */
    int64_t acc_gu[2];          /* accumulator bits 71-64, sign extended */
    uint32_t li;                /* MOVLI/MOVCO link flag */

    /* BPSW and BPC from before a fast interrupt; RTFI restores them. */
    bool fir_active;
    uint32_t fir_bpsw;
    uint32_t fir_bpc;

    /*
     * Protect Zone. isp, intb, extb, bpsw and bpc hold the registers of the
     * running world; world_regs[] holds those of the other two worlds.
     */
    uint32_t extb;
    uint32_t wid;
    uint32_t bwid;
    uint32_t bitw;
    uint32_t bwi;
    uint32_t wpri;
    uint32_t trctb;
    uint32_t wintb;
    uint32_t ivc[RX_NUM_WORLDS];
    RXWorldRegs world_regs[RX_NUM_WORLDS];

    /* Security attribution unit */
    uint32_t sau_aas;
    uint32_t sau_sests;
    uint32_t sau_sea;

    /* Double precision FPU */
    uint64_t dr[NUM_REGS];
    uint32_t dcr[4];            /* DPSW, DCMR, DECNT, DEPC */
    uint32_t dfpu_pc;           /* PC of the running DFPU instruction */

    /* Fields up to this point are cleared by a CPU reset */
    struct {} end_reset_fields;

    /* Internal use */
    uint32_t in_sleep;
    uint32_t req_irq;           /* Requested interrupt no (hard) */
    uint32_t req_fir;           /* Requested interrupt no (fast) */
    uint32_t req_ipl;           /* Requested interrupt level */
    uint32_t req_world;         /* Requested interrupt destination world */
    uint32_t nmi_world;         /* NMI destination world */
    uint32_t ack_irq;           /* execute irq */
    bool v3e;                   /* RXv3E core with Protect Zone */
    float_status fp_status;
    float_status dfp_status;
    qemu_irq ack;               /* Interrupt acknowledge */
    qemu_irq dfpu_irq;          /* Double precision FPU exception */
    RXSaveBank save_bank[RX_NUM_WORLDS][NUM_SAVE_BANKS];
} CPURXState;

/*
 * RXCPU:
 * @env: #CPURXState
 *
 * A RX CPU
 */
struct ArchCPU {
    CPUState parent_obj;

    CPURXState env;
};

/*
 * RXCPUClass:
 * @parent_realize: The parent class' realize handler.
 * @parent_phases: The parent class' reset phase handlers.
 *
 * A RX CPU model.
 */
struct RXCPUClass {
    CPUClass parent_class;

    DeviceRealize parent_realize;
    ResettablePhases parent_phases;
    bool v3e;
};

#define CPU_RESOLVING_TYPE TYPE_RX_CPU

const char *rx_crname(uint8_t cr);
const char *rx_exception_name(int excp);
void rx_cpu_do_interrupt(CPUState *cpu);
bool rx_cpu_exec_interrupt(CPUState *cpu, int int_req);
bool rx_cpu_translate_for_debug(CPUState *cpu, vaddr addr,
                                TranslateForDebugResult *result);
void rx_cpu_dump_state(CPUState *cpu, FILE *f, int flags);
int rx_cpu_gdb_read_register(CPUState *cpu, GByteArray *buf, int reg);
int rx_cpu_gdb_write_register(CPUState *cpu, uint8_t *buf, int reg);

void rx_translate_init(void);
void rx_translate_code(CPUState *cs, TranslationBlock *tb,
                       int *max_insns, vaddr pc, void *host_pc);
void rx_cpu_unpack_psw(CPURXState *env, uint32_t psw, int rte);
void rx_cpu_switch_world(CPURXState *env, uint32_t world);
bool rx_cpu_irq_acceptable(CPURXState *env, int interrupt_request);

#define CPU_INTERRUPT_SOFT CPU_INTERRUPT_TGT_INT_0
#define CPU_INTERRUPT_FIR  CPU_INTERRUPT_TGT_INT_1
#define CPU_INTERRUPT_NMI  CPU_INTERRUPT_TGT_EXT_0

#define RX_CPU_IRQ 0
#define RX_CPU_FIR 1
#define RX_CPU_NMI 2

/* Level of the RX_CPU_IRQ input: vector, priority and destination world */
REG32(IRQREQ, 0)
FIELD(IRQREQ, VECTOR, 0, 8)
FIELD(IRQREQ, IPL, 8, 5)
FIELD(IRQREQ, WORLD, 16, 2)

/* RXv3E address map: bit 31 selects the Secure (1) or Non-secure (0) space */
static inline bool rx_addr_is_nonsecure(uint32_t addr)
{
    return !(addr >> 31);
}

static inline uint32_t rx_cpu_pack_psw(CPURXState *env)
{
    uint32_t psw = 0;
    psw = FIELD_DP32(psw, PSW, IPL, env->psw_ipl);
    psw = FIELD_DP32(psw, PSW, PM,  env->psw_pm);
    psw = FIELD_DP32(psw, PSW, U,   env->psw_u);
    psw = FIELD_DP32(psw, PSW, I,   env->psw_i);
    psw = FIELD_DP32(psw, PSW, O,   env->psw_o >> 31);
    psw = FIELD_DP32(psw, PSW, S,   env->psw_s >> 31);
    psw = FIELD_DP32(psw, PSW, Z,   env->psw_z == 0);
    psw = FIELD_DP32(psw, PSW, C,   env->psw_c);
    return psw;
}

#endif /* RX_CPU_H */
