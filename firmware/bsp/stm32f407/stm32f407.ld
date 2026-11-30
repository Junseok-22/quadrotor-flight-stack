/* STM32F407VG: 1 MB flash, 112 + 16 KB SRAM, 64 KB core-coupled RAM (CCM).
 * The main stack (interrupts, and main() before an RTOS starts) lives in CCM: it is
 * zero-wait-state and DMA can't reach it, which suits a stack. .data/.bss stay in SRAM so DMA
 * buffers placed there work. */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
  CCM   (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
}

_estack = ORIGIN(CCM) + LENGTH(CCM);
_min_stack_size = 8K;

SECTIONS
{
  .isr_vector : ALIGN(4)
  {
    KEEP(*(.isr_vector))
  } > FLASH

  .text : ALIGN(4)
  {
    *(.text .text.*)
    *(.rodata .rodata.*)
    . = ALIGN(4);
  } > FLASH

  .ARM.exidx : { *(.ARM.exidx* .gnu.linkonce.armexidx.*) } > FLASH

  .init_array : ALIGN(4)
  {
    __init_array_start = .;
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array))
    __init_array_end = .;
  } > FLASH

  _sidata = LOADADDR(.data);
  .data : ALIGN(4)
  {
    _sdata = .;
    *(.data .data.*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH

  .bss (NOLOAD) : ALIGN(4)
  {
    _sbss = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /* Survives a warm reset (not zeroed): e.g. a fault record for the next boot. */
  .noinit (NOLOAD) : ALIGN(4) { *(.noinit .noinit.*) } > RAM

  /* Everything else in CCM is the main stack; fail the link if it shrinks below the minimum. */
  .stack (NOLOAD) : ALIGN(8)
  {
    . = . + _min_stack_size;
  } > CCM

  /DISCARD/ : { *(.ARM.attributes) }
}
