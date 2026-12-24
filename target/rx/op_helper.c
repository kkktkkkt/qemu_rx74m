/*
 *  RX helper functions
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
#include "exec/helper-proto.h"
#include "accel/tcg/cpu-ldst.h"
#include "accel/tcg/cpu-loop.h"
#include "fpu/softfloat.h"
#include "qemu/int128.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "hw/core/irq.h"
#include "tcg/debug-assert.h"

static inline G_NORETURN
void raise_exception(CPURXState *env, int index,
                     uintptr_t retaddr);

static void _set_psw(CPURXState *env, uint32_t psw, uint32_t rte)
{
    uint32_t prev_u;
    prev_u = env->psw_u;
    rx_cpu_unpack_psw(env, psw, rte);
    if (rte) {
        env->li = 0;
    }
    if (prev_u != env->psw_u) {
        /* switch r0  */
        if (env->psw_u) {
            env->isp = env->regs[0];
            env->regs[0] = env->usp;
        } else {
            env->usp = env->regs[0];
            env->regs[0] = env->isp;
        }
    }
}

void HELPER(set_psw)(CPURXState *env, uint32_t psw)
{
    _set_psw(env, psw, 0);
}

void HELPER(set_psw_rte)(CPURXState *env, uint32_t psw)
{
    _set_psw(env, psw, 1);
}

void HELPER(rtfi_end)(CPURXState *env)
{
    if (env->fir_active) {
        env->fir_active = false;
        env->bpsw = env->fir_bpsw;
        env->bpc = env->fir_bpc;
    }
}

uint32_t HELPER(pack_psw)(CPURXState *env)
{
    return rx_cpu_pack_psw(env);
}

/* Cause bits, in FPSW and DPSW. CE is above the bits of the enables. */
#define CAUSE_V  (1 << 0)
#define CAUSE_O  (1 << 1)
#define CAUSE_Z  (1 << 2)
#define CAUSE_U  (1 << 3)
#define CAUSE_X  (1 << 4)
#define CAUSE_E  (1 << 5)

/*
 * Record the result of an operation in FPSW or DPSW. Returns true if it
 * raises an exception, and then the destination has to stay unchanged.
 */
static bool fp_record(float_status *status, uint32_t *reg)
{
    int xcpt = get_float_exception_flags(status);
    uint32_t enable = FIELD_EX32(*reg, FPSW, ENABLE);
    uint32_t cause = 0;

    set_float_exception_flags(0, status);
    if (xcpt & float_flag_invalid) {
        cause |= CAUSE_V;
    }
    if (xcpt & float_flag_divbyzero) {
        cause |= CAUSE_Z;
    }
    if (xcpt & (float_flag_input_denormal_flushed |
                float_flag_output_denormal_flushed) &&
        !FIELD_EX32(*reg, FPSW, DN)) {
        cause |= CAUSE_E;
    }
    if (xcpt & (float_flag_underflow | float_flag_output_denormal_flushed)) {
        /* An underflow is not inexact. */
        cause |= CAUSE_U;
    } else if (xcpt & float_flag_overflow) {
        /* Inexact as well, unless the overflow exception is enabled */
        cause |= CAUSE_O;
        if (!(enable & CAUSE_O)) {
            cause |= CAUSE_X;
        }
    } else if (xcpt & float_flag_inexact) {
        cause |= CAUSE_X;
    }

    *reg = FIELD_DP32(*reg, FPSW, CAUSE, cause);
    /* The flags accumulate only what is not enabled as an exception. */
    *reg |= (cause & ~enable & 0x1f) << R_FPSW_FV_SHIFT;
    *reg = FIELD_DP32(*reg, FPSW, FS, FIELD_EX32(*reg, FPSW, FLAGS) != 0);
    /* The unimplemented processing exception (CE) is always enabled. */
    return cause & (enable | CAUSE_E);
}

/* fp operations */
static void update_fpsw(CPURXState *env, float32 ret, uintptr_t retaddr)
{
    if (fp_record(&env->fp_status, &env->fpsw)) {
        raise_exception(env, RX_EXCP_FPU, retaddr);
    }
    env->psw_z = ret & ~(1 << 31); /* mask sign bit */
    env->psw_s = ret;
}

/* The result of a conversion of NaN to an integer depends on its sign. */
static uint32_t nan_to_int(bool neg)
{
    return neg ? INT32_MIN : INT32_MAX;
}

static uint32_t nan_to_uint(bool neg)
{
    return neg ? 0 : UINT32_MAX;
}

static const int roundmode[] = {
    float_round_nearest_even,
    float_round_to_zero,
    float_round_up,
    float_round_down,
};

/* Written value of FPSW or DPSW: cause flags can only be cleared. */
static uint32_t fpsw_value(uint32_t old, uint32_t val)
{
    val &= old | ~R_FPSW_CAUSE_MASK;
    val &= 0x7c007dff;
    return FIELD_DP32(val, FPSW, FS, FIELD_EX32(val, FPSW, FLAGS) != 0);
}

void HELPER(set_fpsw)(CPURXState *env, uint32_t val)
{
    env->fpsw = fpsw_value(env->fpsw, val);
    set_float_rounding_mode(roundmode[FIELD_EX32(env->fpsw, FPSW, RM)],
                            &env->fp_status);
}

#define FLOATOP(op, func)                                           \
    float32 HELPER(op)(CPURXState *env, float32 t0, float32 t1)     \
    {                                                               \
        float32 ret;                                                \
        ret = func(t0, t1, &env->fp_status);                        \
        update_fpsw(env, *(uint32_t *)&ret, GETPC());               \
        return ret;                                                 \
    }

FLOATOP(fadd, float32_add)
FLOATOP(fsub, float32_sub)
FLOATOP(fmul, float32_mul)
FLOATOP(fdiv, float32_div)

void HELPER(fcmp)(CPURXState *env, float32 t0, float32 t1)
{
    int st;
    st = float32_compare_quiet(t0, t1, &env->fp_status);
    update_fpsw(env, 0, GETPC());
    env->psw_z = 1;
    env->psw_s = env->psw_o = 0;
    switch (st) {
    case float_relation_equal:
        env->psw_z = 0;
        break;
    case float_relation_less:
        env->psw_s = -1;
        break;
    case float_relation_unordered:
        env->psw_o = -1;
        break;
    }
}

uint32_t HELPER(ftoi)(CPURXState *env, float32 t0)
{
    uint32_t ret;
    ret = float32_to_int32_round_to_zero(t0, &env->fp_status);
    if (float32_is_any_nan(t0)) {
        ret = nan_to_int(float32_is_neg(t0));
    }
    update_fpsw(env, ret, GETPC());
    env->psw_z = ret;
    return ret;
}

uint32_t HELPER(round)(CPURXState *env, float32 t0)
{
    uint32_t ret;
    ret = float32_to_int32(t0, &env->fp_status);
    if (float32_is_any_nan(t0)) {
        ret = nan_to_int(float32_is_neg(t0));
    }
    update_fpsw(env, ret, GETPC());
    env->psw_z = ret;
    return ret;
}

uint32_t HELPER(ftou)(CPURXState *env, float32 t0)
{
    uint32_t ret;
    ret = float32_to_uint32_round_to_zero(t0, &env->fp_status);
    if (float32_is_any_nan(t0)) {
        ret = nan_to_uint(float32_is_neg(t0));
    }
    update_fpsw(env, ret, GETPC());
    env->psw_z = ret;
    return ret;
}

float32 HELPER(utof)(CPURXState *env, uint32_t t0)
{
    float32 ret;
    ret = uint32_to_float32(t0, &env->fp_status);
    update_fpsw(env, ret, GETPC());
    return ret;
}

float32 HELPER(fsqrt)(CPURXState *env, float32 t0)
{
    float32 ret;
    ret = float32_sqrt(t0, &env->fp_status);
    update_fpsw(env, ret, GETPC());
    return ret;
}

float32 HELPER(itof)(CPURXState *env, uint32_t t0)
{
    float32 ret;
    ret = int32_to_float32(t0, &env->fp_status);
    update_fpsw(env, ret, GETPC());
    return ret;
}

/*
 * String operations and RMPA. R1-R3 (and R4-R6) always describe the rest of
 * the work, so an interrupt can be accepted in the middle. Each helper does
 * at most STRING_CHUNK elements; it returns 0 if the instruction has to be
 * executed again.
 */
#define STRING_CHUNK 4

uint32_t HELPER(scmpu)(CPURXState *env)
{
    uint8_t tmp0, tmp1;
    int n = STRING_CHUNK;

    if (env->regs[3] == 0) {
        return 1;
    }
    do {
        if (n-- == 0) {
            return 0;
        }
        tmp0 = cpu_ldub_data_ra(env, env->regs[1], GETPC());
        tmp1 = cpu_ldub_data_ra(env, env->regs[2], GETPC());
        env->regs[1]++;
        env->regs[2]++;
        env->regs[3]--;
    } while (tmp0 == tmp1 && tmp0 != '\0' && env->regs[3] != 0);
    env->psw_z = tmp0 - tmp1;
    env->psw_c = (tmp0 >= tmp1);
    return 1;
}

static uint32_t (* const cpu_ldufn[])(CPUArchState *env,
                                     abi_ptr ptr,
                                     uintptr_t retaddr) = {
    cpu_ldub_data_ra, cpu_lduw_le_data_ra, cpu_ldl_le_data_ra,
};

static void (* const cpu_stfn[])(CPUArchState *env,
                                 abi_ptr ptr,
                                 uint32_t val,
                                 uintptr_t retaddr) = {
    cpu_stb_data_ra, cpu_stw_le_data_ra, cpu_stl_le_data_ra,
};

uint32_t HELPER(sstr)(CPURXState *env, uint32_t sz)
{
    tcg_debug_assert(sz < 3);
    for (int n = 0; n < STRING_CHUNK && env->regs[3] != 0; n++) {
        cpu_stfn[sz](env, env->regs[1], env->regs[2], GETPC());
        env->regs[1] += 1 << sz;
        env->regs[3]--;
    }
    return env->regs[3] == 0;
}

#define OP_SMOVU 1
#define OP_SMOVF 0
#define OP_SMOVB 2

static uint32_t smov(uint32_t mode, CPURXState *env, uintptr_t ra)
{
    int dir = (mode & OP_SMOVB) ? -1 : 1;

    for (int n = 0; n < STRING_CHUNK && env->regs[3] != 0; n++) {
        uint8_t tmp = cpu_ldub_data_ra(env, env->regs[2], ra);

        cpu_stb_data_ra(env, env->regs[1], tmp, ra);
        env->regs[1] += dir;
        env->regs[2] += dir;
        env->regs[3]--;
        if ((mode & OP_SMOVU) && tmp == 0) {
            return 1;
        }
    }
    return env->regs[3] == 0;
}

uint32_t HELPER(smovu)(CPURXState *env)
{
    return smov(OP_SMOVU, env, GETPC());
}

uint32_t HELPER(smovf)(CPURXState *env)
{
    return smov(OP_SMOVF, env, GETPC());
}

uint32_t HELPER(smovb)(CPURXState *env)
{
    return smov(OP_SMOVB, env, GETPC());
}

/* Search R1[] until (or while) it equals R2. S and O do not change. */
static uint32_t string_search(CPURXState *env, uint32_t sz, bool until,
                              uintptr_t ra)
{
    uint32_t tmp;
    int n = STRING_CHUNK;

    tcg_debug_assert(sz < 3);
    if (env->regs[3] == 0) {
        return 1;
    }
    do {
        if (n-- == 0) {
            return 0;
        }
        tmp = cpu_ldufn[sz](env, env->regs[1], ra);
        env->regs[1] += 1 << sz;
        env->regs[3]--;
    } while ((tmp == env->regs[2]) != until && env->regs[3] != 0);
    env->psw_z = tmp - env->regs[2];
    env->psw_c = (tmp >= env->regs[2]);
    return 1;
}

uint32_t HELPER(suntil)(CPURXState *env, uint32_t sz)
{
    return string_search(env, sz, true, GETPC());
}

uint32_t HELPER(swhile)(CPURXState *env, uint32_t sz)
{
    return string_search(env, sz, false, GETPC());
}

/* accumulator operations */
uint32_t HELPER(rmpa)(CPURXState *env, uint32_t sz)
{
    /* R6:R5:R4 is one signed 96-bit accumulator, held here in 128 bits. */
    Int128 result = int128_make128(((uint64_t)env->regs[5] << 32) |
                                   env->regs[4],
                                   (int32_t)env->regs[6]);
    int bits = 8 << sz;

    if (env->regs[3] == 0) {
        return 1;
    }
    for (int n = 0; n < STRING_CHUNK && env->regs[3] != 0; n++) {
        int64_t tmp0 = sextract32(cpu_ldufn[sz](env, env->regs[1], GETPC()),
                                  0, bits);
        int64_t tmp1 = sextract32(cpu_ldufn[sz](env, env->regs[2], GETPC()),
                                  0, bits);

        result = int128_add(result, int128_makes64(tmp0 * tmp1));
        env->regs[4] = int128_getlo(result);
        env->regs[5] = int128_getlo(result) >> 32;
        env->regs[6] = int128_gethi(result);
        env->regs[1] += 1 << sz;
        env->regs[2] += 1 << sz;
        env->regs[3]--;
    }
    if (env->regs[3] != 0) {
        return 0;
    }
    env->psw_s = env->regs[6];
    /* O: the result does not fit in 64 bits */
    env->psw_o = int128_eq(result, int128_makes64(int128_getlo(result)))
                 ? 0 : -1;
    return 1;
}

/* RACW, RACL, RDACW, RDACL. ctl: shift[1:0], accumulator b2, long b3, RD b4 */
void HELPER(rac)(CPURXState *env, uint32_t ctl)
{
    int a = extract32(ctl, 2, 1);
    int64_t max = (ctl & 8) ? 0x7fffffff00000000LL : 0x00007fff00000000LL;
    int64_t min = (ctl & 8) ? INT64_MIN : -0x800000000000LL;
    int64_t gu = env->v3e ? env->acc_gu[a] : (int64_t)env->acc[a] >> 63;
    Int128 tmp = int128_lshift(int128_make128(env->acc[a], gu), ctl & 3);
    int64_t ret;

    if (!(ctl & 16)) {
        tmp = int128_add(tmp, int128_make64(0x80000000));
    }
    if (int128_gt(tmp, int128_makes64(max))) {
        ret = max;
    } else if (int128_lt(tmp, int128_makes64(min))) {
        ret = min;
    } else {
        ret = int128_getlo(tmp) & 0xffffffff00000000ULL;
    }
    env->acc[a] = ret;
    env->acc_gu[a] = ret >> 63;
}

void HELPER(satr)(CPURXState *env)
{
    if (env->psw_o >> 31) {
        if ((int)env->psw_s >= 0) {
            env->regs[6] = 0x00000000;
            env->regs[5] = 0x7fffffff;
            env->regs[4] = 0xffffffff;
        } else {
            env->regs[6] = 0xffffffff;
            env->regs[5] = 0x80000000;
            env->regs[4] = 0x00000000;
        }
    }
}

/* div */
uint32_t HELPER(div)(CPURXState *env, uint32_t num, uint32_t den)
{
    uint32_t ret = num;
    if (!((num == INT_MIN && den == -1) || den == 0)) {
        ret = (int32_t)num / (int32_t)den;
        env->psw_o = 0;
    } else {
        env->psw_o = -1;
    }
    return ret;
}

uint32_t HELPER(divu)(CPURXState *env, uint32_t num, uint32_t den)
{
    uint32_t ret = num;
    if (den != 0) {
        ret = num / den;
        env->psw_o = 0;
    } else {
        env->psw_o = -1;
    }
    return ret;
}

/* exception */
static inline G_NORETURN
void raise_exception(CPURXState *env, int index,
                     uintptr_t retaddr)
{
    CPUState *cs = env_cpu(env);

    cs->exception_index = index;
    cpu_loop_exit_restore(cs, retaddr);
}

G_NORETURN void HELPER(raise_privilege_violation)(CPURXState *env)
{
    raise_exception(env, RX_EXCP_PRIVILEGE_VIOLATION, GETPC());
}

G_NORETURN void HELPER(raise_access_fault)(CPURXState *env)
{
    raise_exception(env, RX_EXCP_ACCESS, GETPC());
}

G_NORETURN void HELPER(raise_address_error)(CPURXState *env)
{
    raise_exception(env, RX_EXCP_ADDRESS, GETPC());
}

G_NORETURN void HELPER(raise_illegal_instruction)(CPURXState *env)
{
    raise_exception(env, RX_EXCP_ILLEGAL_INSTRUCTION, GETPC());
}

G_NORETURN void HELPER(wait)(CPURXState *env)
{
    CPUState *cs = env_cpu(env);

    cs->halted = 1;
    env->in_sleep = 1;
    env->psw_i = 1;
    raise_exception(env, EXCP_HLT, 0);
}

G_NORETURN void HELPER(trap)(CPURXState *env, uint32_t vec)
{
    raise_exception(env, RX_EXCP_TRAP_BASE + vec, 0);
}

/* INT in user mode: IVC.UIR may restrict it. PC is the next instruction. */
void HELPER(check_int)(CPURXState *env, uint32_t vec, uint32_t is_reg)
{
    if (FIELD_EX32(env->ivc[env->wid], IVC, UIR) == 1 &&
        (is_reg || vec > 15)) {
        raise_exception(env, RX_EXCP_PRIVILEGE_VIOLATION, GETPC());
    }
}

/* Protect Zone */
G_NORETURN void HELPER(trcall)(CPURXState *env, uint32_t vec)
{
    raise_exception(env, RX_EXCP_TRCALL_BASE + vec, 0);
}

void HELPER(trrte)(CPURXState *env)
{
    uint32_t sp = env->regs[0];
    uint32_t pc = cpu_ldl_le_data_ra(env, sp, GETPC());
    uint32_t psw = cpu_ldl_le_data_ra(env, sp + 4, GETPC());

    if (env->psw_u) {
        env->usp = sp + 8;
    } else {
        env->isp = sp + 8;
    }
    rx_cpu_switch_world(env, env->bwid);
    rx_cpu_unpack_psw(env, psw, 1);
    env->regs[0] = env->psw_u ? env->usp : env->isp;
    env->bwid = env->bitw = env->bwi = 0;
    env->li = 0;
    env->pc = pc;
}

/* The control registers banked by world, and those only TRMVxC can reach */
static uint32_t *trcr_ptr(CPURXState *env, uint32_t cr)
{
    uint32_t world = env->bwid;
    RXWorldRegs *bank = &env->world_regs[world];
    bool active = world == env->wid;

    switch (cr) {
    case 5:
        return &env->ivc[world];
    case 8:
        return active ? &env->bpsw : &bank->bpsw;
    case 9:
        return active ? &env->bpc : &bank->bpc;
    case 10:
        if (!active) {
            return &bank->isp;
        }
        return env->psw_u ? &env->isp : &env->regs[0];
    case 12:
        return active ? &env->intb : &bank->intb;
    case 13:
        return active ? &env->extb : &bank->extb;
    case 14:
        return &env->trctb;
    case 15:
        return &env->wintb;
    default:
        return NULL;
    }
}

static uint32_t ivc_mask(uint32_t world)
{
    uint32_t mask = R_IVC_BWINM_MASK | R_IVC_UIR_MASK;

    if (world == RX_WORLD_ROOT) {
        mask |= R_IVC_NSIC_MASK | R_IVC_EXCSE_MASK;
    }
    return mask;
}

void HELPER(trmvtc)(CPURXState *env, uint32_t val, uint32_t cr)
{
    uint32_t *reg = trcr_ptr(env, cr);

    if (!reg) {
        qemu_log_mask(LOG_GUEST_ERROR, "TRMVTC to reserved register %d\n", cr);
        return;
    }
    if (cr == 5) {
        val &= ivc_mask(env->bwid);
    } else if (cr == 8 && env->bwid == RX_WORLD_NONSECURE) {
        val &= ~(1u << 28);
    }
    *reg = val;
}

uint32_t HELPER(trmvfc)(CPURXState *env, uint32_t cr)
{
    uint32_t *reg = trcr_ptr(env, cr);

    if (!reg) {
        qemu_log_mask(LOG_GUEST_ERROR, "TRMVFC of reserved register %d\n", cr);
        return 0;
    }
    return *reg;
}

/* MVTC/POPC to IVC, WPRI and WID, in supervisor mode */
void HELPER(mvtc_pz)(CPURXState *env, uint32_t val, uint32_t cr)
{
    switch (cr) {
    case 5:
        if (env->wid == RX_WORLD_ROOT) {
            env->ivc[RX_WORLD_ROOT] = val & ivc_mask(RX_WORLD_ROOT);
        }
        break;
    case 14:
        if (env->wid != RX_WORLD_NONSECURE) {
            env->wpri = val & 0x1f000000;
        }
        break;
    case 15:
        if (env->wid == RX_WORLD_ROOT) {
            uint32_t bwid = FIELD_EX32(val, WID, BWID);

            if (bwid >= RX_NUM_WORLDS) {
                qemu_log_mask(LOG_GUEST_ERROR, "WID.BWID = 3 is prohibited\n");
                bwid = RX_WORLD_NONSECURE;      /* like the RX74M */
            }
            env->bwid = bwid;
        }
        break;
    default:
        g_assert_not_reached();
    }
}

uint32_t HELPER(mvfc_pz)(CPURXState *env, uint32_t cr)
{
    uint32_t ret = 0;

    switch (cr) {
    case 5:
        return env->ivc[env->wid];
    case 14:
        return env->wid == RX_WORLD_NONSECURE ? 0 : env->wpri;
    case 15:
        ret = FIELD_DP32(ret, WID, WID, env->wid);
        ret = FIELD_DP32(ret, WID, BITW, env->bitw);
        ret = FIELD_DP32(ret, WID, BWI, env->bwi);
        if (env->wid == RX_WORLD_ROOT) {
            ret = FIELD_DP32(ret, WID, BWID, env->bwid);
        }
        return ret;
    default:
        g_assert_not_reached();
    }
}

/* Register banks */
static RXSaveBank *save_bank(CPURXState *env, uint32_t num)
{
    if (num >= NUM_SAVE_BANKS) {
        qemu_log_mask(LOG_GUEST_ERROR, "SAVE/RSTR bank %u does not exist\n",
                      num);
    }
    return &env->save_bank[env->wid][num % NUM_SAVE_BANKS];
}

void HELPER(save)(CPURXState *env, uint32_t num)
{
    RXSaveBank *b = save_bank(env, num);

    memcpy(b->regs, &env->regs[1], sizeof(b->regs));
    b->usp = env->psw_u ? env->regs[0] : env->usp;
    b->fpsw = env->fpsw;
    memcpy(b->acc, env->acc, sizeof(b->acc));
    memcpy(b->acc_gu, env->acc_gu, sizeof(b->acc_gu));
}

void HELPER(rstr)(CPURXState *env, uint32_t num)
{
    RXSaveBank *b = save_bank(env, num);

    memcpy(&env->regs[1], b->regs, sizeof(b->regs));
    if (env->psw_u) {
        env->regs[0] = b->usp;
    } else {
        env->usp = b->usp;
    }
    env->fpsw = b->fpsw;
    set_float_rounding_mode(roundmode[FIELD_EX32(env->fpsw, FPSW, RM)],
                            &env->fp_status);
    memcpy(env->acc, b->acc, sizeof(b->acc));
    memcpy(env->acc_gu, b->acc_gu, sizeof(b->acc_gu));
}

/* Double precision FPU */
#define DPSW   0
#define DCMR   1
#define DECNT  2
#define DEPC   3

static bool dfpu_holds_exception(CPURXState *env)
{
    return (env->dcr[DECNT] & R_DECNT_EHM_MASK) &&
           (env->dcr[DECNT] & R_DECNT_EHS_MASK);
}

static void dfpu_update_irq(CPURXState *env)
{
    BQL_LOCK_GUARD();
    qemu_set_irq(env->dfpu_irq, dfpu_holds_exception(env));
}

/* Returns true if the destination has to stay unchanged. */
static bool update_dpsw(CPURXState *env)
{
    uint32_t old = env->dcr[DPSW];
    bool xcpt = fp_record(&env->dfp_status, &env->dcr[DPSW]);

    if (dfpu_holds_exception(env)) {
        /* DPSW and DEPC keep the first exception until EHS is cleared. */
        env->dcr[DPSW] = old;
    } else if (xcpt) {
        env->dcr[DEPC] = env->dfpu_pc;
        if (env->dcr[DECNT] & R_DECNT_EHM_MASK) {
            env->dcr[DECNT] |= R_DECNT_EHS_MASK;
            dfpu_update_irq(env);
        }
    }
    return xcpt;
}

void HELPER(mvtdc)(CPURXState *env, uint32_t val, uint32_t dcr)
{
    switch (dcr) {
    case DPSW:
        env->dcr[DPSW] = fpsw_value(env->dcr[DPSW], val);
        set_float_rounding_mode(roundmode[FIELD_EX32(val, FPSW, RM)],
                                &env->dfp_status);
        break;
    case DCMR:
        env->dcr[DCMR] = val & 1;
        break;
    case DECNT:
        env->dcr[DECNT] = val & (R_DECNT_EHM_MASK | R_DECNT_EHS_MASK);
        dfpu_update_irq(env);
        break;
    default: /* DEPC is read only */
        break;
    }
}

enum { DOP_ADD = 0, DOP_SUB = 1, DOP_MUL = 2, DOP_DIV = 5 };

/* dest = src2 op src */
uint64_t HELPER(dop)(CPURXState *env, uint64_t dest, uint64_t src2,
                     uint64_t src, uint32_t op)
{
    uint64_t ret;

    switch (op) {
    case DOP_ADD:
        ret = float64_add(src2, src, &env->dfp_status);
        break;
    case DOP_SUB:
        ret = float64_sub(src2, src, &env->dfp_status);
        break;
    case DOP_MUL:
        ret = float64_mul(src2, src, &env->dfp_status);
        break;
    case DOP_DIV:
        ret = float64_div(src2, src, &env->dfp_status);
        break;
    default:
        g_assert_not_reached();
    }
    return update_dpsw(env) ? dest : ret;
}

void HELPER(dcmp)(CPURXState *env, uint64_t src2, uint64_t src, uint32_t cm)
{
    FloatRelation rel = float64_compare_quiet(src2, src, &env->dfp_status);
    bool res;

    switch (cm) {
    case 1: /* UN */
        res = rel == float_relation_unordered;
        break;
    case 2: /* EQ */
        res = rel == float_relation_equal;
        break;
    case 4: /* LT */
        res = rel == float_relation_less;
        break;
    default: /* LE */
        res = rel == float_relation_less || rel == float_relation_equal;
        break;
    }
    if (!update_dpsw(env)) {
        env->dcr[DCMR] = res;
    }
}

/* The one operand conversions: op is bits 3-0 of the last opcode byte */
uint64_t HELPER(dconv)(CPURXState *env, uint64_t dest, uint64_t src,
                       uint32_t op)
{
    float_status *s = &env->dfp_status;
    bool nan = float64_is_any_nan(src), neg = float64_is_neg(src);
    uint64_t ret;

    switch (op) {
    case 0x0:
        ret = float64_sqrt(src, s);
        break;
    case 0x8:
        ret = (uint32_t)float64_to_int32_round_to_zero(src, s);
        ret = nan ? nan_to_int(neg) : ret;
        break;
    case 0x9:
        ret = float64_to_uint32_round_to_zero(src, s);
        ret = nan ? nan_to_uint(neg) : ret;
        break;
    case 0xc:
        ret = float64_to_float32(src, s);
        break;
    case 0xd:
        ret = (uint32_t)float64_to_int32(src, s);
        ret = nan ? nan_to_int(neg) : ret;
        break;
    default:
        g_assert_not_reached();
    }
    return update_dpsw(env) ? dest : ret;
}

/* ITOD, FTOD, UTOD: op is bits 3-0 of the last opcode byte */
uint64_t HELPER(todouble)(CPURXState *env, uint64_t dest, uint32_t src,
                          uint32_t op)
{
    float_status *s = &env->dfp_status;
    uint64_t ret;

    switch (op) {
    case 0x9:
        ret = int32_to_float64(src, s);
        break;
    case 0xa:
        ret = float32_to_float64(src, s);
        break;
    default:
        ret = uint32_to_float64(src, s);
        break;
    }
    return update_dpsw(env) ? dest : ret;
}
