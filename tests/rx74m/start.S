/*
 * RX74M Protect Zone test firmware: entry points and world snippets.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
    .global _start, _enter, _entry_pc

    .section .resetvec, "a"
    .long _start

    .text
_start:
    mvtc    #0x82040000, isp
    mvtc    #0x8203c000, usp
    bra     _main

/* void enter(const struct ctx *c): start a world, return at the next event */
_enter:
    pushm   r6-r13
    mov.l   #_main_sp, r5
    mov.l   r0, [r5]
    mov.l   [r1], r2            /* world */
    shll    #8, r2
    mvtc    r2, wid
    mov.l   12[r1], r2
    trmvtc  r2, isp
    mov.l   16[r1], r2
    mvtc    r2, usp
    mov.l   8[r1], r2
    push.l  r2                  /* PSW */
    mov.l   4[r1], r2
    push.l  r2                  /* PC */
    /* Known values: an event must not change them. */
    mov.l   #0x11111111, r1
    mov.l   #0x22222222, r2
    mov.l   #0x33333333, r3
    mov.l   #0xffffffff, r15
_entry_pc:
    trrte

/* The fast interrupt returns with RTFI, so it only counts. */
    .global _fast_handler
_fast_handler:
    push.l  r1
    push.l  r2
    mov.l   #_fast_count, r1
    mov.l   [r1], r2
    add     #1, r2
    mov.l   r2, [r1]
    pop     r2
    pop     r1
    rtfi

/* Every entry to Root ends here with its number in R1 */
common:
    mov.l   r0, r2
    /* The root stack may be reused: the event is copied first. */
    bsr.a   _root_event
    mov.l   #_main_sp, r5
    mov.l   [r5], r0
    popm    r6-r13
    rts

    .macro  root_entry n
    sub     #4, r0
    pushm   r1-r15
    mov.l   #\n, r1
    bra.w   common
    .endm


    .altmacro
    .macro  one_stub n
stub_\n:
    root_entry \n
    .endm
    .macro  stub_ref n
    .long   stub_\n
    .endm

    /* 0-31: EXTB, 32-34: WINTB, 40-55: TRCTB, 64-95: INTB of Root */
    .set    i, 0
    .rept   96
    one_stub %i
    .set    i, i + 1
    .endr

    .macro  table name, first, count
    .balign 4
    .global \name
\name:
    .set    i, \first
    .rept   \count
    stub_ref %i
    .set    i, i + 1
    .endr
    .endm

    table   _root_extb, 0, 32
    table   _root_wintb, 32, 3
    table   _root_trctb, 40, 16
    table   _root_intb, 64, 32

/*
 * Handlers in the Secure and Non-secure world: they leave what they found
 * in the Non-secure memory and return to the test with TRCALL.
 */
    .macro  world_handler name
    .global \name
\name:
    push.l  r1
    push.l  r2
    mov.l   #_world_rec, r1
    mvfc    psw, r2
    mov.l   r2, [r1]            /* PSW in the handler */
    mov.l   8[r0], r2
    mov.l   r2, 4[r1]           /* saved PC */
    mov.l   12[r0], r2
    mov.l   r2, 8[r1]           /* saved PSW */
    mvfc    isp, r2
    mov.l   r2, 12[r1]
    mvfc    wid, r2
    mov.l   r2, 16[r1]
    mvfc    ivc, r2
    mov.l   r2, 20[r1]
    pop     r2
    pop     r1
    trcall  #2
    nop
    .endm

    world_handler _s_handler

/* Secure snippets */
    .global _s_ok, _s_loop, _s_trcall, _s_int, _s_undef, _s_fetch_ns
_s_ok:
    trcall  #3
    nop
_s_loop:
    bra     _s_loop
_s_trcall:
    trcall  #1
    nop
_s_int:
    int     #5
    trcall  #3
_s_undef:
    trmvfc  isp, r1
    trcall  #3
_s_fetch_ns:
    mov.l   #_ns_trcall, r5
    jmp     r5

/* Non-secure code */
    .section .nstext, "ax"
    world_handler _ns_handler

    .global _ns_loop, _ns_trcall, _ns_read_s, _ns_call_s, _ns_undef
    .global _ns_ipl, _ns_int, _ns_int_reg, _ns_regs, _ns_wait, _ns_priv
    .global _ns_bad_stack, _ns_ok, _ns_push
_ns_loop:
    bra     _ns_loop
_ns_ok:
    trcall  #3
    nop
_ns_trcall:
    trcall  #1
    nop
_ns_read_s:
    mov.l   #0x82000000, r5
    mov.l   [r5], r4
    trcall  #3
_ns_call_s:
    mov.l   #0xfff80000, r5
    jmp     r5
_ns_undef:
    trrte
    trcall  #3
_ns_ipl:                        /* IPL[4] and WPRI cannot be used */
    mvtipl  #31
    mvfc    psw, r1
    mvtc    #0x1f000000, wpri
    mvfc    wpri, r2
    mvtc    #0x1f000000, bpsw
    mvfc    bpsw, r3
    mvfc    wid, r4
    trcall  #3
_ns_int:
    int     #5
    trcall  #3
_ns_int_reg:
    mov.l   #5, r5
    int     r5
    trcall  #3
_ns_regs:                       /* another world's register bank */
    mov.l   #0xaaaa5555, r1
    save    #3
    mov.l   #0, r1
    rstr    #3
    trcall  #3
_ns_wait:
    wait
    trcall  #3
_ns_priv:                       /* user mode */
    trcall  #1
    nop
_ns_push:                       /* PUSH to memory which is refused */
    mvtc    #0x82001000, isp
    push.l  r1
    trcall  #3
_ns_bad_stack:                  /* INT with the stack in Secure memory */
    mvtc    #0x82001000, isp
    int     #5
    trcall  #3
    .end
