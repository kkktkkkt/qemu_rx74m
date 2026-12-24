/*
 *  RX emulation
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

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "cpu.h"
#include "exec/log.h"
#include "accel/tcg/cpu-ldst.h"
#include "hw/core/irq.h"
#include "qemu/plugin.h"

const char *rx_exception_name(int excp)
{
    const char *name;

    switch (excp) {
    case RX_EXCP_SECURE:
        name = "secure exception";
        break;
    case RX_EXCP_ADDRESS:
        name = "address exception";
        break;
    case RX_EXCP_PRIVILEGE_VIOLATION:
        name = "privilege violation";
        break;
    case RX_EXCP_ACCESS:
        name = "access exception";
        break;
    case RX_EXCP_ILLEGAL_INSTRUCTION:
        name = "illegal instruction";
        break;
    case RX_EXCP_FPU:
        name = "fpu exception";
        break;
    case RX_EXCP_NMI:
        name = "non-maskable interrupt";
        break;
    case RX_EXCP_TRAP_BASE ... RX_EXCP_TRAP_BASE + RX_EXCP_TRAP_COUNT - 1:
        name = "unconditional trap";
        break;
    case RX_EXCP_TRCALL_BASE ... RX_EXCP_TRCALL_BASE + RX_EXCP_TRAP_COUNT - 1:
        name = "root call";
        break;
    default:
        name = "unknown";
        break;
    }

    return name;
}

void rx_cpu_unpack_psw(CPURXState *env, uint32_t psw, int rte)
{
    if (env->psw_pm == 0) {
        env->psw_ipl = FIELD_EX32(psw, PSW, IPL);
        if (!env->v3e || env->wid == RX_WORLD_NONSECURE) {
            env->psw_ipl &= 0xf;
        }
        env->psw_u = FIELD_EX32(psw, PSW, U);
        env->psw_i = FIELD_EX32(psw, PSW, I);
        if (rte) {
            /* PSW.PM can write RTE and RTFI */
            env->psw_pm = FIELD_EX32(psw, PSW, PM);
            /* User mode always runs on USP. */
            env->psw_u |= env->psw_pm;
        }
    }
    env->psw_o = FIELD_EX32(psw, PSW, O) << 31;
    env->psw_s = FIELD_EX32(psw, PSW, S) << 31;
    env->psw_z = 1 - FIELD_EX32(psw, PSW, Z);
    env->psw_c = FIELD_EX32(psw, PSW, C);
}

/*
 * Change WID.WID and the registers banked by it.
 * R0 is not touched: the caller must have it written back to ISP or USP.
 */
void rx_cpu_switch_world(CPURXState *env, uint32_t world)
{
    env->world_regs[env->wid] = (RXWorldRegs) {
        .isp = env->isp,
        .intb = env->intb,
        .extb = env->extb,
        .bpsw = env->bpsw,
        .bpc = env->bpc,
    };
    env->wid = world;
    env->isp = env->world_regs[world].isp;
    env->intb = env->world_regs[world].intb;
    env->extb = env->world_regs[world].extb;
    env->bpsw = env->world_regs[world].bpsw;
    env->bpc = env->world_regs[world].bpc;
}

/* Non-secure exception entry may only use Non-secure memory. */
static bool entry_access_ok(CPURXState *env, uint32_t world, uint32_t addr)
{
    if (world != RX_WORLD_NONSECURE || rx_addr_is_nonsecure(addr)) {
        return true;
    }
    env->sau_sests |= R_SAU_SESTS_DSER_MASK;
    env->sau_sea = addr;
    return false;
}

void rx_cpu_do_interrupt(CPUState *cs)
{
    CPURXState *env = cpu_env(cs);
    uint32_t vec = cs->exception_index;
    uint32_t save_psw = rx_cpu_pack_psw(env);
    uint32_t save_pc = env->pc;
    uint32_t new_ipl = env->psw_ipl;
    uint32_t vecaddr;
    bool transition = false;    /* to the Root world */

    env->in_sleep = 0;

    if (env->psw_u) {
        env->usp = env->regs[0];
    } else {
        env->isp = env->regs[0];
    }

    if (vec == RX_EXCP_FIR) {
        env->psw_pm = env->psw_i = env->psw_u = 0;
        /* Not in the manual, but the RX74M does it. */
        env->fir_active = env->v3e;
        env->fir_bpsw = env->bpsw;
        env->fir_bpc = env->bpc;
        env->bpc = save_pc;
        env->bpsw = save_psw;
        env->pc = env->fintv;
        env->regs[0] = env->isp;
        env->psw_ipl = env->v3e ? 31 : 15;
        cpu_reset_interrupt(cs, CPU_INTERRUPT_FIR);
        qemu_set_irq(env->ack, env->ack_irq);
        qemu_plugin_vcpu_interrupt_cb(cs, save_pc);
        qemu_log_mask(CPU_LOG_INT, "fast interrupt raised\n");
        return;
    }

    /* Where the vector is, and whether Root has to take the event */
    switch (vec) {
    case RX_EXCP_IRQ:
        new_ipl = env->req_ipl;
        transition = env->req_world != env->wid;
        vecaddr = env->intb + env->ack_irq * 4;
        break;
    case RX_EXCP_NMI:
        transition = env->nmi_world != env->wid;
        new_ipl = (transition || (env->v3e && env->wid != RX_WORLD_NONSECURE))
                  ? 31 : 15;
        vecaddr = env->extb + RX_EXCP_NMI * 4;
        break;
    case RX_EXCP_TRAP_BASE ... RX_EXCP_TRAP_BASE + RX_EXCP_TRAP_COUNT - 1:
        vecaddr = env->intb + (vec & 0xff) * 4;
        break;
    case RX_EXCP_TRCALL_BASE ... RX_EXCP_TRCALL_BASE + RX_EXCP_TRAP_COUNT - 1:
    case RX_EXCP_SECURE:
        transition = true;
        vecaddr = 0;
        break;
    default:
        vecaddr = env->extb + vec * 4;
        break;
    }

    if (!transition &&
        !(entry_access_ok(env, env->wid, env->isp - 4) &&
          entry_access_ok(env, env->wid, env->isp - 8) &&
          entry_access_ok(env, env->wid, vecaddr))) {
        /*
         * Secure exception during the entry of another event. That event is
         * given up, and TRRTE cannot resume it.
         */
        env->ivc[RX_WORLD_ROOT] |= R_IVC_EXCSE_MASK;
        vec = RX_EXCP_SECURE;
        new_ipl = env->psw_ipl;
        transition = true;
    }

    if (transition) {
        uint32_t src = env->wid;

        rx_cpu_switch_world(env, RX_WORLD_ROOT);
        env->bwid = src;
        switch (vec) {
        case RX_EXCP_IRQ:
            env->bitw = env->req_world;
            env->ivc[RX_WORLD_ROOT] = FIELD_DP32(env->ivc[RX_WORLD_ROOT],
                                                 IVC, BWINM, env->ack_irq);
            env->ivc[env->bitw] = FIELD_DP32(env->ivc[env->bitw],
                                             IVC, BWINM, env->ack_irq);
            vecaddr = env->wintb + env->bitw * 4;
            break;
        case RX_EXCP_NMI:
            env->bitw = env->nmi_world;
            vecaddr = env->extb + 0x18;
            break;
        case RX_EXCP_SECURE:
            vecaddr = env->extb + RX_EXCP_SECURE * 4;
            break;
        default:
            env->bwi = env->psw_i;
            vecaddr = env->trctb + (vec & 0xff) * 4;
            break;
        }
    }

    /* From here on memory is accessed as supervisor of the new world. */
    env->psw_pm = env->psw_i = env->psw_u = 0;
    env->isp -= 4;
    cpu_stl_le_data(env, env->isp, save_psw);
    env->isp -= 4;
    cpu_stl_le_data(env, env->isp, save_pc);
    env->regs[0] = env->isp;
    env->psw_ipl = new_ipl;
    env->pc = cpu_ldl_le_data(env, vecaddr);

    if (vec == RX_EXCP_IRQ) {
        cpu_reset_interrupt(cs, CPU_INTERRUPT_HARD);
        qemu_set_irq(env->ack, env->ack_irq);
        qemu_plugin_vcpu_interrupt_cb(cs, save_pc);
        qemu_log_mask(CPU_LOG_INT, "interrupt 0x%02x raised", env->ack_irq);
    } else {
        if (vec == RX_EXCP_NMI) {
            cpu_reset_interrupt(cs, CPU_INTERRUPT_NMI);
            qemu_plugin_vcpu_interrupt_cb(cs, save_pc);
        } else {
            qemu_plugin_vcpu_exception_cb(cs, save_pc);
        }
        qemu_log_mask(CPU_LOG_INT, "exception 0x%02x [%s] raised",
                      (vec & 0xff), rx_exception_name(vec));
    }
    if (transition) {
        qemu_log_mask(CPU_LOG_INT, " world %d->Root for %d",
                      env->bwid, env->bitw);
    }
    qemu_log_mask(CPU_LOG_INT, " pc=%08x psw=%08x -> pc=%08x\n",
                  save_pc, save_psw, env->pc);
}

bool rx_cpu_irq_acceptable(CPURXState *env, int interrupt_request)
{
    uint32_t wipl = extract32(env->wpri, 24, 5);

    if ((interrupt_request & CPU_INTERRUPT_FIR) &&
        env->psw_i && env->psw_ipl < (env->v3e ? 31 : 15) && wipl < 31 &&
        env->wid == RX_WORLD_ROOT) {
        return true;
    }
    if (!(interrupt_request & CPU_INTERRUPT_HARD) || env->req_ipl <= wipl) {
        return false;
    }
    if (env->wid == RX_WORLD_ROOT && env->req_world != RX_WORLD_ROOT) {
        return false;
    }
    if (env->wid == RX_WORLD_NONSECURE && env->req_ipl > 15 &&
        FIELD_EX32(env->ivc[RX_WORLD_ROOT], IVC, NSIC)) {
        return true;
    }
    return env->psw_i && env->psw_ipl < env->req_ipl;
}

bool rx_cpu_exec_interrupt(CPUState *cs, int interrupt_request)
{
    CPURXState *env = cpu_env(cs);

    if (interrupt_request & CPU_INTERRUPT_NMI) {
        cs->exception_index = RX_EXCP_NMI;
    } else if (rx_cpu_irq_acceptable(env,
                                     interrupt_request & CPU_INTERRUPT_FIR)) {
        /* The fast interrupt has the highest priority. */
        env->ack_irq = env->req_fir;
        cs->exception_index = RX_EXCP_FIR;
    } else if (rx_cpu_irq_acceptable(env,
                                     interrupt_request & CPU_INTERRUPT_HARD)) {
        env->ack_irq = env->req_irq;
        cs->exception_index = RX_EXCP_IRQ;
    } else {
        return false;
    }
    rx_cpu_do_interrupt(cs);
    cs->exception_index = -1;
    return true;
}

bool rx_cpu_translate_for_debug(CPUState *cs, vaddr addr,
                                TranslateForDebugResult *result)
{
    *result = (TranslateForDebugResult) {
        .physaddr = addr,
        .lg_page_size = TARGET_PAGE_BITS,
        .attrs.debug = 1,
    };
    return true;
}
