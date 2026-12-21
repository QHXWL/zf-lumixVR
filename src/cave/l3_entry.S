/* l3_entry.S - Three zero-collision AArch64 EL1 trampolines + uITRON cyclic ISR
 * for zf-lumix-vr L3.2 (0x412D8000..0x412DFFFF, 32 KiB stock-zeroed RX cave,
 * disjoint from zf-keyboard & zf-lumix-color).
 *
 * Hook H1: 0x40E829C8 in BVRSVC event loop (0x40E82944)
 *   Stock preimage: 0x37100093 = tbnz w19, #2, #0x40e829d8
 *   False target:   0x40E829CC (epilogue)
 *   True target:    0x40E829D8 (bit-2 ring dequeue)
 *   Lock state:     NONE (vrLockObj 0x0A03CA0C48 not acquired until 0x40E829EC)
 *   Live regs:      w19 = event flgptn (bits 0,1,2; bit 1 is unused by stock!)
 *
 * Hook H2: 0x40E86144 in BVRSVC resp=3 (D0) RX completion (0x40E860D0)
 *   Stock preimage: 0x97FFEB07 = bl #0x40e80d60
 *   Followed by:    0x40E86148 = b  #0x40e861bc
 *   Lock state:     NONE (SIO7 completion task)
 *   Live regs:      x19 = V1 ctx, x20 = step_tbl, x21 = slot3_rx (0x0A03C98780)
 *
 * Hook H3: 0x40E86A84 in BVRSVC V1 subframe sleep gate (0x40E86944)
 *   Stock preimage: 0x97FFFD8B = bl #0x40e860b0
 *   Followed by:    0x40E86A88 = ldr w23, [x19, #0x140]
 *   Lock state:     NONE (vrLockObj released at 0x40E82B7C)
 *   Live regs:      w0 = template.f8 (ms), x19 = 0x0A03CA0CB0, x20 = &template
 *
 * All C helpers compiled with -mgeneral-regs-only -ffixed-x18 (zero FP/SIMD/x18).
 */
    .section .text.entry, "ax", %progbits
    .align 4

    .equ L3_MAGIC_LO, 0x5233
    .equ L3_MAGIC_HI, 0x5a4c

/* ---- H2: D0 RX completion @ 0x40E86144 ---- */
    .global l3_rx_done_stub
    .type l3_rx_done_stub, %function
l3_rx_done_stub:
    stp     x29, x30, [sp, #-16]!
    bl      EXT_BVR_RX_INC
    adr     x10, l3_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #L3_MAGIC_LO
    movk    w12, #L3_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ll3_rx_out
    mov     x0, x21
    bl      l3_c_on_d0_done
.Ll3_rx_out:
    ldp     x29, x30, [sp], #16
    b       EXT_RX_DONE_CONT

/* ---- H1: BVRSVC unused event bit-1 scheduler @ 0x40E829C8 ---- */
    .global l3_bvrsvc_evt_stub
    .type l3_bvrsvc_evt_stub, %function
l3_bvrsvc_evt_stub:
    adr     x10, l3_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #L3_MAGIC_LO
    movk    w12, #L3_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ll3_evt_displaced
    stp     x29, x30, [sp, #-16]!
    mov     w0, w19
    bl      l3_c_on_bvrsvc_evt
    ldp     x29, x30, [sp], #16
.Ll3_evt_displaced:
    tbnz    w19, #2, .Ll3_evt_bit2
    b       EXT_BVRSVC_EVT_RET
.Ll3_evt_bit2:
    b       EXT_BVRSVC_EVT_BIT2

/* ---- H3: V1 cmd 5/6 f8 sleep bypass (L3 RAM-window only) @ 0x40E86A84 ---- */
    .global l3_v1_sleep_stub
    .type l3_v1_sleep_stub, %function
l3_v1_sleep_stub:
    stp     x29, x30, [sp, #-16]!
    adr     x10, l3_cave_hdr
    ldr     w11, [x10, #0x00]
    mov     w12, #L3_MAGIC_LO
    movk    w12, #L3_MAGIC_HI, lsl #16
    cmp     w11, w12
    b.ne    .Ll3_sleep_call
    mov     x1, x19
    bl      l3_c_filter_v1_sleep
.Ll3_sleep_call:
    bl      EXT_BVR_DLY_TSK
    ldp     x29, x30, [sp], #16
    b       EXT_V1_SLEEP_CONT

/* ---- uITRON Cyclic Timer ISR: posts unused BVRSVC bit 1 (mask 0x02) ----
 * Zero locks, zero hardware access; calls ISR-safe 0x40C002A0 (iset_flg).
 * Fires ONLY while cycid > 0 AND cyc_state in {ACTIVE(1), RETIRING(2)} so
 * retirement retries keep receiving wakeups while IDLE(0)/FAILED(3) stay silent. */
    .global l3_cyc_isr
    .type l3_cyc_isr, %function
l3_cyc_isr:
    stp     x29, x30, [sp, #-16]!
    adr     x10, l3_cave_hdr
    ldr     x12, [x10, #0x10]   /* hdr->rw_pa (coherent RW alias) */
    cbz     x12, .Ll3_cyc_out
    ldr     w11, [x12, #0xdc]   /* hdr->cycid */
    cmp     w11, #0
    b.le    .Ll3_cyc_out
    ldr     w13, [x12, #0x100]  /* hdr->cyc_state: 1=ACTIVE, 2=RETIRING */
    sub     w13, w13, #1
    cmp     w13, #1
    b.hi    .Ll3_cyc_out
    movz    x0, #0x03d8
    movk    x0, #0x03ca, lsl #16
    movk    x0, #0x000a, lsl #32
    mov     w1, #2
    bl      EXT_BVR_SET_FLG
.Ll3_cyc_out:
    ldp     x29, x30, [sp], #16
    ret
