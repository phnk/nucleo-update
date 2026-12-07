ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 64K   /* 0x20010000 and up: module slots A and B */
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .boot : { KEEP(*(.boot_vectors)) *(.boot) } > FLASH

    .data : { . = ALIGN(4); _sdata = .; *(.text*) *(.rodata*) *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    _sidata = LOADADDR(.data);

    .bss : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
}
