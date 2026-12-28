ENTRY(_start)
SECTIONS {
    . = 0x80000000;
    .text : {
        *(.text.start)
        *(.text*)
    }
    .rodata : ALIGN(16) { *(.rodata*) }
    .data   : ALIGN(16) { *(.data*) }
    . = ALIGN(4096);
    __bss_start = .;
    .bss.page_aligned (NOLOAD) : ALIGN(4096) {
        *(.bss.page_aligned)
    }
    .bss (NOLOAD) : ALIGN(16) {
        *(.bss*)
        *(COMMON)
    }
    . = ALIGN(16);
    __bss_end = .;
}
