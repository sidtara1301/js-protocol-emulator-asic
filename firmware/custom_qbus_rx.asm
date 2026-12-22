; firmware/custom_qbus_rx.asm — Custom Protocol Demo: QBus-4 30.0 Mbps 4-Bit Sync RX
; Runs on SM1 at div=4 @ 60 MHz; wakes in 1 cycle on IRQ #0 (auto-clear) and
; phase-locks dead-center onto every 4-bit nibble using zero-stall AutoPush.

    COPROC_AUTO PUSH                ; Auto-push every 2 nibbles (8 bits) to RX FIFO
    MOV X, 7                        ; Capture 8 nibbles (4-byte QBus-4 packet)
    WAIT 1, IRQ CLR, 0              ; Block until SM0 raises IRQ #0 (auto-clear)
rx_nib_loop:
    IN MSB 4B, 0                    ; Sample 4-bit nibble from uio[3:0]
    JMP X--, rx_nib_loop            ; 2 ticks (8 clks) / nibble = 30.0 Mbps exact
    HALT
