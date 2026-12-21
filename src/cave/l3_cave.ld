OUTPUT_FORMAT("elf64-littleaarch64")
OUTPUT_ARCH(aarch64)

SECTIONS {
    . = 0x412D8000;
    .hdr : ALIGN(64) {
        KEEP(*(.hdr))
        . = ALIGN(256);
    }
    .state : ALIGN(64) {
        KEEP(*(.state))
        . = ALIGN(64);
    }
    .text : ALIGN(16) {
        KEEP(*(.text.entry))
        *(.text .text.*)
        . = ALIGN(8);
    }
    .rodata : ALIGN(8) {
        *(.rodata .rodata.*)
        . = ALIGN(8);
    }
    _l3_cave_end = .;
    ASSERT(_l3_cave_end <= 0x412E0000, "zf-lumix-vr cave overflow (> 32 KiB)")
    /DISCARD/ : {
        *(.comment)
        *(.note.*)
        *(.eh_frame*)
        *(.ARM.*)
    }
}
