/*
 * RX74M Protect Zone test firmware: handlers which report the vector, and
 * snippets for each world
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
    .altmacro
    .macro vstub w, n
\w\()v_\n:
    push.l  r1
    push.l  r2
    mov.l   #_vecno, r1
    mov.l   #\n, r2
    mov.l   r2, [r1]
    pop     r2
    pop     r1
    bra.a   _\w\()_handler
    .endm
    .macro vref w, n
    .long   \w\()v_\n
    .endm

    .text
    /* 0-255: INTB, 256-287: EXTB */
    .set i, 0
    .rept 288
    vstub s, %i
    .set i, i + 1
    .endr
    .balign 4
    .global _s_vtab
_s_vtab:
    .set i, 0
    .rept 288
    vref s, %i
    .set i, i + 1
    .endr

    /* the same snippets for each world */
    .macro snippets w
    .global _\w\()x_fill, _\w\()x_undef, _\w\()x_wait, _\w\()x_fdiv, _\w\()x_addr
    .global _\w\()x_brk, _\w\()x_int5, _\w\()x_int15, _\w\()x_int16, _\w\()x_int255
    .global _\w\()x_seti, _\w\()x_seti2, _\w\()x_ipl, _\w\()x_ipl2, _\w\()x_cr
    .global _\w\()x_movli, _\w\()x_movco, _\w\()x_rstr, _\w\()x_smovf, _\w\()x_smovf2, _\w\()x_trrte
    .global _\w\()x_rte, _\w\()x_rte2, _\w\()x_popc, _\w\()x_popc2, _\w\()x_save
    .global _\w\()x_sau, _\w\()x_uw, _\w\()x_wpri, _\w\()x_wpri2, _\w\()x_psw
_\w\()x_fill:
    nop
    nop
    trcall  #3
    nop
_\w\()x_undef:
    .byte   0x7f, 0x9f          /* 01h would be DBT, for the debugger */
    trcall  #3
_\w\()x_trrte:
    trrte
    trcall  #3
_\w\()x_wait:
    wait
    trcall  #3
_\w\()x_fdiv:
    mvtc    #0x1100, fpsw       /* EZ, DN */
    mov.l   #0x3f800000, r1
    mov.l   #0, r2
    setpsw  z
    setpsw  s
    fdiv    r2, r1
    trcall  #3
_\w\()x_addr:
    mov.l   #_ns_buf + 2, r5
    dmov.d  [r5], dr0
    trcall  #3
_\w\()x_brk:
    brk
    trcall  #3
_\w\()x_int5:
    int     #5
    trcall  #3
_\w\()x_int15:
    int     #15
    trcall  #3
_\w\()x_int16:
    int     #16
    trcall  #3
_\w\()x_int255:
    int     #255
    trcall  #3
_\w\()x_seti:
    setpsw  i
_\w\()x_seti2:
    bra     _\w\()x_seti2
_\w\()x_ipl:
    mvtipl  #3
_\w\()x_ipl2:
    bra     _\w\()x_ipl2
_\w\()x_wpri:
    mvtc    #0, wpri
_\w\()x_wpri2:
    bra     _\w\()x_wpri2
_\w\()x_popc:
    mov.l   #0x10000, r1
    push.l  r1
    popc    psw
_\w\()x_popc2:
    bra     _\w\()x_popc2
_\w\()x_rte:
    mov.l   #0x1f000000, r1
    push.l  r1
    mov.l   #_\w\()x_rte2, r1
    push.l  r1
    rte
    nop
_\w\()x_rte2:
    mvfc    psw, r1
    mov.l   #0x1f000000, r2
    push.l  r2
    popc    psw
    mvfc    psw, r2
    mov.l   #0x1f000000, r3
    push.l  r3
    popc    bpsw
    mvfc    bpsw, r3
    mov.l   #_\w\()x_rtfi, r4
    mvtc    r4, bpc
    mvtc    #0, psw
    mvtc    #0x1f000000, bpsw
    rtfi
    nop
_\w\()x_rtfi:
    mvfc    psw, r4
    trcall  #3
_\w\()x_cr:                     /* what this world and mode can change */
    mvtc    #0x1f000000, wpri
    mvfc    wpri, r1
    mvtc    #0x010100ff, ivc
    mvfc    ivc, r2
    mvtc    #0x12345678, fintv
    mvfc    fintv, r3
    mvtc    #0x201, wid
    mvfc    wid, r4
    mvtc    #0x40, extb
    mvfc    extb, r5
    mvtc    #0x44, intb
    mvfc    intb, r6
    mvtc    #0x48, bpc
    mvfc    bpc, r7
    mvfc    isp, r8
    mvtc    #0x4c, usp
    mvfc    usp, r9
    int     #6
    trcall  #3
_\w\()x_psw:                    /* user mode writes */
    mvtc    #0x1f030000, psw
    setpsw  i
    clrpsw  u
    mvfc    psw, r1
    mvtc    #0x1000, isp
    mvfc    isp, r2
    int     #6
    trcall  #3
_\w\()x_movli:
    mov.l   #_ns_buf, r5
    mov.l   #0x77, r6
    movli   [r5], r1
    trcall  #1
_\w\()x_movco:
    movco   r6, [r5]            /* R6 = 0 when it stores */
    trcall  #3
    nop
_\w\()x_save:
    mvfc    usp, r1             /* a different value for each world */
    mvtc    r1, usp
    mvtachi r1, a1
    mvtc    #0x101, fpsw
    save    #3
    trcall  #3
_\w\()x_rstr:
    mov.l   #0, r1
    mvtc    r1, usp
    mvtachi r1, a1
    mvtc    #0x100, fpsw
    rstr    #3
    mvfc    usp, r2
    mvfachi #0, a1, r3
    mvfc    fpsw, r5
    trcall  #3
_\w\()x_smovf:
    mov.l   #0x02080000, r2
    mov.l   #0x020c0000, r1
    mov.l   #0x40000, r3
_\w\()x_smovf2:
    smovf
    trcall  #3
_\w\()x_sau:
    mov.l   #0x81000400, r5
    mov.l   [r5], r4
    trcall  #3
    .endm

    snippets s
    snippets r
    .global _rx_u, _ns_pushw
_rx_u:                          /* TRRTE with PSW.U = 1 takes the frame from USP */
    mov.l   #0x82034000, r1
    mvtc    r1, usp
    setpsw  u
    mov.l   #0x05000000, r2
    push.l  r2
    mov.l   #_sx_fill, r2
    push.l  r2
    mvtc    #0x100, wid
    trrte

    .section .nstext, "ax"
    .set i, 0
    .rept 288
    vstub ns, %i
    .set i, i + 1
    .endr
    snippets ns
_ns_pushw:
    mov.l   #0x82000010, r5
    mov.l   r1, [r5]
    trcall  #3

    .section .rodata
    .balign 4
    .global _ns_vtab
_ns_vtab:
    .set i, 0
    .rept 288
    vref ns, %i
    .set i, i + 1
    .endr
    .end
