/* =============================================================================
 * BlueConnect.ai BCAI-RVFT - Bare-Metal RV32I Linker Script (beam_telemetry_demo)
 *
 * Memory Map (matches rtl/top/bcai_rvft_top.vhd & tech_map/amd_artix7/ac7a035_top.vhd):
 *   IMEM : 0x0000_0000 - 0x0000_3FFF (16 KiB Hsiao (39,32) SECDED BRAM)
 *   DMEM : 0x8000_0000 - 0x8000_1FFF ( 8 KiB Hsiao (39,32) SECDED BRAM)
 *          0x8000_0000 - 0x8000_001F reserved for .mailbox telemetry block
 *          _stack_top = 0x8000_2000
 * =============================================================================
 */

OUTPUT_ARCH("riscv")
ENTRY(_start)

MEMORY
{
    IMEM (rx)  : ORIGIN = 0x00000000, LENGTH = 16K
    DMEM (rwx) : ORIGIN = 0x80000000, LENGTH = 8K
}

SECTIONS
{
    .text : ALIGN(4)
    {
        KEEP(*(.text.init))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > IMEM

    _sidata = LOADADDR(.data);

    /* Reserved 32-byte RMAP telemetry mailbox pinned at 0x8000_0000 */
    .mailbox (NOLOAD) : ALIGN(4)
    {
        _smailbox = .;
        KEEP(*(.mailbox))
        . = ORIGIN(DMEM) + 0x20;
        _emailbox = .;
    } > DMEM

    .data : ALIGN(4)
    {
        _sdata = .;
        *(.data .data.*)
        *(.sdata .sdata.*)
        . = ALIGN(4);
        _edata = .;
    } > DMEM AT > IMEM

    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > DMEM

    _stack_top = ORIGIN(DMEM) + LENGTH(DMEM);

    ASSERT(_stack_top == 0x80002000, "_stack_top must equal 0x80002000")
    ASSERT((_ebss + 512) <= _stack_top, "DMEM overflow: insufficient stack headroom")

    /DISCARD/ :
    {
        *(.comment)
        *(.note.*)
        *(.eh_frame)
    }
}
