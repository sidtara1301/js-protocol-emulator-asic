; firmware/custom_qbus_tx.asm — Custom Protocol Demo: QBus-4 30.0 Mbps 4-Bit Sync TX
; Showcases programmable v2.2 silicon features impossible on fixed peripherals:
;   - 4-bit parallel nibble shifting (OUT MSB 4B) on uio[3:0]
;   - Dedicated Side-Set strobe clock on uo[0]
;   - Inter-core IRQ #0 start-of-frame handshake with SM1 receiver
;   - Zero-stall AutoPull + v2.2 JSRC_TX_DONE variable-length termination
; Timing: div=4 @ 60 MHz -> 2 ticks (8 clks) / nibble = 30.0 Mbps wire throughput!

    MOV PINDIR, 0b001111 side 0     ; uio[3:0] = 4-bit parallel output bus, clk=0
    COPROC_AUTO PULL                ; Enable AutoPull from 8B TX FIFO
    JMPCFG TX_DONE                  ; Loop until OSR & TX FIFO empty
    PULL side 0                     ; Load first frame byte
    IRQ_SET 0 side 0                ; Synchronize SM1 receiver via shared IRQ #0
nib_loop:
    OUT MSB 4B, 0 side 1            ; Drive 4-bit nibble on uio[3:0], strobe clk=1
    JMP COND_LOW, nib_loop side 0   ; Return clk=0 & continue until frame done
    HALT side 0
