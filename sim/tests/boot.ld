ENTRY(_start)
SECTIONS {
    .sbi 0x80000000 : { _start = .; *(.sbi) }
    .dtb 0x80100000 : { *(.dtb) }
    .kernel 0x80400000 : { *(.kernel) }
    .initrd 0x81000000 : { *(.initrd) }
    ASSERT(SIZEOF(.kernel) > 0 && SIZEOF(.kernel) <= 0xc00000, "Invalid Linux Image size")
    ASSERT(SIZEOF(.initrd) <= 0x7000000, "Initramfs exceeds RAM")
}
