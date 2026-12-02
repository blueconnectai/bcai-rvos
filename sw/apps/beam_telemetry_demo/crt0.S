/* =============================================================================
 * BlueConnect.ai BCAI-RVFT - Bare-Metal RV32I Startup (crt0.S)
 *
 * Placed at IMEM base 0x0000_0000 (.text.init) for direct boot
 * (G_BOOT_MODE_SELECT => 2 -> NEORV32 BOOT_ADDR_CUSTOM = 0x0000_0000).
 * =============================================================================
 */

    .section .text.init, "ax"
    .globl _start
    .type _start, @function

_start:
    /* Disable global and individual machine-mode interrupts */
    csrw    mstatus, zero
    csrw    mie, zero

    /* Initialize stack pointer to top of 8 KiB ECC DMEM (0x8000_2000) */
    la      sp, _stack_top

    /* Copy initialized .data from IMEM LMA (_sidata) to DMEM VMA (_sdata.._edata) */
    la      t0, _sidata
    la      t1, _sdata
    la      t2, _edata
copy_data_loop:
    bgeu    t1, t2, copy_data_done
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    j       copy_data_loop
copy_data_done:

    /* Zero-initialize .bss (_sbss.._ebss) */
    la      t0, _sbss
    la      t1, _ebss
zero_bss_loop:
    bgeu    t0, t1, zero_bss_done
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       zero_bss_loop
zero_bss_done:

    /* Enter C application */
    call    main

    /* Trap safely in low-power WFI loop if main() ever returns */
halt_loop:
    wfi
    j       halt_loop

    .size _start, . - _start
