/* lvr_entry.S - 4 AArch64 EL1 trampolines for zf-lumix-vr (0x412D0000..0x412D3FFF).
 *
 * All 4 sites reside in BVRSVC (0x40E81D40..0x40E85920) and execute synchronously
 * on the single BVRSVC task. C helpers are compiled with -mgeneral-regs-only -ffixed-x18.
 */
    .section .text.entry, "ax", %progbits
    .align 4

    .equ LVR_MAGIC_LO, 0x5652
    .equ LVR_MAGIC_HI, 0x5a4c

/* Hook 1: 0x40E81D40 (orig: 0x3908812D = strb w13, [x9, #0x220], followed by ret)
 * Live: x0 = RXslot, x9 = ring_base + slot_idx, w13 = dt_byte, x18..x30, sp.
 */
    .global lvr_rx_scatter_stub
    .type lvr_rx_scatter_stub, %function
lvr_rx_scatter_stub:
    strb    w13, [x9, #0x220]
    adr     x10, lvr_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #LVR_MAGIC_LO
    movk    w12, #LVR_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Lrx_out
    stp     x29, x30, [sp, #-16]!
    mov     w1, w13
    bl      lvr_c_on_rx_scatter
    ldp     x29, x30, [sp], #16
.Lrx_out:
    ret

/* Hook 2: 0x40E8464C (orig: 0x1400034C = b #0x40e8537c)
 * Live: x18, x19 = req_desc, x20 = TXslot, x21 = RXslot, x22 = ECC0, x23 = tpl#3, x24..x30, sp.
 * Scratch: x0..x17, NZCV.
 */
    .global lvr_tx_resp3_stub
    .type lvr_tx_resp3_stub, %function
lvr_tx_resp3_stub:
    adr     x10, lvr_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #LVR_MAGIC_LO
    movk    w12, #LVR_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ltx3_out
    stp     x29, x30, [sp, #-16]!
    mov     x0, x20
    bl      lvr_c_on_tx_resp3
    ldp     x29, x30, [sp], #16
.Ltx3_out:
    b       EXT_RESP3_SUBMIT

/* Hook 3: 0x40E85920 (orig: 0x39401288 = ldrb w8, [x20, #4])
 * Live: w0 = 5 (MUST PRESERVE x0 for bl 0x40e89e44 at 0x40E85FB8!), x18, x19..x30, sp.
 * Scratch: x1..x17, NZCV. Must exit to 0x40E85924 with w8 = *(u8 *)(x20 + 4) and x0 = 5.
 */
    .global lvr_tx_resp4_stub
    .type lvr_tx_resp4_stub, %function
lvr_tx_resp4_stub:
    adr     x10, lvr_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #LVR_MAGIC_LO
    movk    w12, #LVR_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ltx4_out
    stp     x0, x30, [sp, #-16]!
    mov     x0, x20
    bl      lvr_c_on_tx_resp4
    ldp     x0, x30, [sp], #16
.Ltx4_out:
    ldrb    w8, [x20, #4]
    b       EXT_RESP4_CONT

/* Hook 4: 0x40E85220 (orig: 0x39001688 = strb w8, [x20, #5])
 * Live: w8 = stock TXslot[5], x18, x19..x30, sp. NZCV is DEAD (after 0x40E85210 b.gt).
 * Scratch after displaced store: x0..x17, NZCV.
 */
    .global lvr_tx_resp5_stub
    .type lvr_tx_resp5_stub, %function
lvr_tx_resp5_stub:
    strb    w8, [x20, #5]
    adr     x10, lvr_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #LVR_MAGIC_LO
    movk    w12, #LVR_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ltx5_out
    stp     x29, x30, [sp, #-16]!
    mov     x0, x20
    bl      lvr_c_on_tx_resp5
    ldp     x29, x30, [sp], #16
.Ltx5_out:
    b       EXT_RESP5_CONT
