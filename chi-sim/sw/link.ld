OUTPUT_ARCH(riscv)
ENTRY(_start)
__base = DEFINED(__image_base) ? __image_base : 0x80000000;
SECTIONS
{
  . = __base;
  .text : { *(.text.init) *(.text .text.*) }
  . = ALIGN(64);
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(64);
  .data : {
    *(.data .data.*)
    __global_pointer$ = . + 0x800;
    *(.sdata .sdata.*)
  }
  . = ALIGN(64);
  .bss : {
    _bss_start = .;
    *(.sbss .sbss.* .bss .bss.* COMMON)
    . = ALIGN(8);
    _bss_end = .;
  }
  . = ALIGN(4096);
  . += 8 * 0x10000;             /* 8 harts x 64 KiB stacks */
  _stack_top = .;
  _end = .;
}
