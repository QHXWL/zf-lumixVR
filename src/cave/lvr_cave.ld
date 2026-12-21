OUTPUT_FORMAT("elf64-littleaarch64")
OUTPUT_ARCH(aarch64)

SECTIONS {
    . = 0x412D0000;
    .hdr : ALIGN(64) {
        KEEP(*(.hdr))
        . = ALIGN(64);
    }
    .state : ALIGN(64) {
        KEEP(*(.state))
        . = ALIGN(64);
    }
    .text : ALIGN(16) {
        *(.text.entry)
        *(.text .text.*)
        . = ALIGN(8);
    }
    .rodata : ALIGN(8) {
        *(.rodata .rodata.*)
        . = ALIGN(8);
    }
    _lvr_cave_end = .;
    ASSERT(_lvr_cave_end <= 0x412D4000, "zf-lumix-vr cave overflow (> 16 KiB)")
    /DISCARD/ : {
        *(.comment)
        *(.note.*)
        *(.eh_frame*)
        *(.ARM.*)
    }
}
