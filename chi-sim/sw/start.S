# Bare-metal entry for every hart (the BootROM jumps here with a0 = mhartid).
#define STACK_SHIFT 16          /* 64 KiB per hart */
  .section .text.init, "ax"
  .globl _start
_start:
  .option push
  .option norelax
  la gp, __global_pointer$
  .option pop
  csrr a0, mhartid
  la t0, trap_entry
  csrw mtvec, t0
  li t0, (1 << 13)              /* mstatus.FS = Initial */
  csrs mstatus, t0
  csrwi fcsr, 0
  la sp, _stack_top
  slli t1, a0, STACK_SHIFT
  sub sp, sp, t1
  bnez a0, 2f
  la t0, _bss_start             /* hart 0 clears .bss, then releases the others */
  la t1, _bss_end
1:bgeu t0, t1, 3f
  sd zero, 0(t0)
  addi t0, t0, 8
  j 1b
3:fence rw, rw
  la t0, __bss_ready
  li t1, 1
  sw t1, 0(t0)
  j 4f
2:la t0, __bss_ready
5:lw t1, 0(t0)
  beqz t1, 5b
  fence rw, rw
4:csrr a0, mhartid
  call main
  call exit
6:j 6b

  .align 2
trap_entry:
  csrr a0, mcause
  csrr a1, mepc
  csrr a2, mtval
  call trap_handler
7:j 7b

  .section .data
  .align 3
  .globl __bss_ready
__bss_ready: .word 0
