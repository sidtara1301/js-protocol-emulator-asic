; firmware/uart_tx.asm — v2.2 8N1 UART Transmitter (8 ticks/bit)
; Pinout: uio[0] = UART_TX (Idle HIGH)
; Baud @ 60 MHz: host sets REG_CLKDIV = 65 + 27/256 -> 115,198 bps (-0.002% err)

.define TX_PIN   0
.define TX_MASK  0b0001

    SET TX_MASK, 0b0001             ; Preload TX idle HIGH
    MOV PINDIR, 0b000001 [7]        ; Enable uio[0] output, hold idle 8 ticks
tx_loop:
    PULL                            ; Blocking pull from 8B TX FIFO
    MOV X, 7                        ; 8 data bits (7..0)
    SET TX_MASK, 0b0000 [7]         ; Start bit (0) = 8 ticks
bit_loop:
    OUT LSB, TX_PIN [5]             ; Shift LSB onto TX (6 ticks)
    JMP X--, bit_loop [1]           ; Loop (2 ticks -> 8 ticks/bit exact)
    SET TX_MASK, 0b0001 [7]         ; Stop bit (1) = 8 ticks
    JMP tx_loop
