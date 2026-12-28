# Linux RV32 PID 1. Print through the console and request SBI poweroff.
.global _start
_start:
    li a0, 1
    la a1, message
    li a2, 27  # byte count including newline
    li a7, 64
    ecall
    li a0, 0xfee1dead
    li a1, 0x28121969
    li a2, 0x4321fedc
    li a3, 0
    li a7, 142
    ecall
1:  j 1b
.section .rodata
message:
    .ascii "NullCoreLinux userspace OK\n"
