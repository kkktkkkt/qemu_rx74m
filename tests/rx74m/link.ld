ENTRY(_start)
MEMORY
{
    ROM_S  (rx) : ORIGIN = 0xFFF80000, LENGTH = 0x7FF00
    ROM_NS (rx) : ORIGIN = 0x7FF00000, LENGTH = 0x10000
    RAM_S  (rw) : ORIGIN = 0x82000000, LENGTH = 0x40000
    RAM_NS (rw) : ORIGIN = 0x02040000, LENGTH = 0x40000
}
SECTIONS
{
    .text : { *(.text .text.* P P.*) *(.rodata .rodata.* C C_* C.* W W_* W.*) } > ROM_S
    .nstext : { *(.nstext) } > ROM_NS
    .data (NOLOAD) : { *(.data .data.* D D_* D.* .bss .bss.* COMMON B B_* B.* .gnu_extab .eh_frame) } > RAM_S
    .nsdata (NOLOAD) : { *(.nsdata) } > RAM_NS
    .resetvec 0xFFFFFFFC : { KEEP(*(.resetvec)) }
    /DISCARD/ : { *(.comment) *(.note*) }
}
