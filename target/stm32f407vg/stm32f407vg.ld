/*
 * Linker script for STM32F407VGT6 (1024 KB Flash, 128 KB SRAM)
 *
 * Flash partitioning:
 *   Sectors 0..9   (0x08000000 .. 0x080BFFFF, 768 KB) : Firmware image
 *   Sector 10      (0x080C0000 .. 0x080DFFFF, 128 KB) : NVM Bank 0 (reserved)
 *   Sector 11      (0x080E0000 .. 0x080FFFFF, 128 KB) : NVM Bank 1 (reserved)
 *
 * Heap is intentionally fixed to 0 bytes (_Min_Heap_Size = 0).
 */

ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);

_Min_Heap_Size  = 0x0;
_Min_Stack_Size = 0x1000;

MEMORY
{
    FLASH     (rx)  : ORIGIN = 0x08000000, LENGTH = 768K
    NVM_BANK0 (r)   : ORIGIN = 0x080C0000, LENGTH = 128K
    NVM_BANK1 (r)   : ORIGIN = 0x080E0000, LENGTH = 128K
    RAM       (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
}

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } >FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        *(.glue_7)
        *(.glue_7t)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } >FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } >FLASH

    .ARM :
    {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } >FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } >RAM AT> FLASH

    .bss :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } >RAM

    ._user_heap_stack :
    {
        . = ALIGN(8);
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = . + _Min_Heap_Size;
        . = . + _Min_Stack_Size;
        . = ALIGN(8);
    } >RAM

    /DISCARD/ :
    {
        libc.a (*)
        libm.a (*)
        libgcc.a (*)
    }
}
