# RV32 little-endian, Zbb. Only naturally aligned word and halfword accesses.
.text
.globl __wrap_memcpy
.type __wrap_memcpy,@function
__wrap_memcpy:
    mv t0,a0
    li t1,4
    bltu a2,t1,.Lbytes
.Lalign:
    andi t2,a1,3
    beqz t2,.Lready
    lbu t3,0(a1)
    sb t3,0(t0)
    addi a1,a1,1
    addi t0,t0,1
    addi a2,a2,-1
    j .Lalign
.Lready:
    andi t2,t0,3
    bnez t2,.Loffset
    li t2,16
    bltu a2,t2,.Lwords
.Lblock:
    lw t3,0(a1)
    lw t4,4(a1)
    lw t5,8(a1)
    lw t6,12(a1)
    sw t3,0(t0)
    sw t4,4(t0)
    sw t5,8(t0)
    sw t6,12(t0)
    addi a1,a1,16
    addi t0,t0,16
    addi a2,a2,-16
    bgeu a2,t2,.Lblock
.Lwords:
    bltu a2,t1,.Lbytes
    lw t3,0(a1)
    sw t3,0(t0)
    addi a1,a1,4
    addi t0,t0,4
    addi a2,a2,-4
    j .Lwords
.Loffset:
    andi t2,t0,1
    bnez t2,.Lbytes
.Lhalf:
    bltu a2,t1,.Lbytes
    lw t3,0(a1)
    srli t4,t3,16
    sh t3,0(t0)
    sh t4,2(t0)
    addi a1,a1,4
    addi t0,t0,4
    addi a2,a2,-4
    j .Lhalf
.Lbytes:
    beqz a2,.Ldone
    lbu t3,0(a1)
    sb t3,0(t0)
    addi a1,a1,1
    addi t0,t0,1
    addi a2,a2,-1
    j .Lbytes
.Ldone:
    ret
.size __wrap_memcpy,.-__wrap_memcpy

.globl __wrap_strcmp
.type __wrap_strcmp,@function
__wrap_strcmp:
    or t0,a0,a1
    andi t0,t0,3
    bnez t0,.Lbytecmp
.Lwordcmp:
    lw t1,0(a0)
    lw t2,0(a1)
    orc.b t3,t1
    bne t1,t2,.Lbytecmp
    addi a0,a0,4
    addi a1,a1,4
    addi t3,t3,1
    beqz t3,.Lwordcmp
    li a0,0
    ret
.Lbytecmp:
    lbu t1,0(a0)
    lbu t2,0(a1)
    bne t1,t2,.Ldiff
    addi a0,a0,1
    addi a1,a1,1
    bnez t1,.Lbytecmp
.Ldiff:
    sub a0,t1,t2
    ret
.size __wrap_strcmp,.-__wrap_strcmp
