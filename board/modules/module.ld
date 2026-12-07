SECTIONS
{
    . = SLOT;
    .image : {
        KEEP(*(.header))
        *(.text*) *(.rodata*) *(.data*) *(.bss*) *(COMMON)
        _image_end = .;
    }
    /DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
