; firmware/uart_rx.asm — v2.2 8N1 UART Receiver (8 ticks/bit + DPLL edge-sync)
; Pinout: uio[1] = UART_RX (High-Z input)
; Host sets REG_CLKDIV = 65 + 27/256, dpll_en=1, dpll_pin=1

.define RX_PIN   1

rx_loop:
    WAIT 1, RX_PIN                  ; Confirm line idle HIGH
    WAIT 0, RX_PIN [7]              ; Detect Start Bit (0), advance +8 ticks
    MOV X, 7 [3]                    ; +4 ticks -> land at Bit 0 center (1.5 bit)
bit_loop:
    IN LSB, RX_PIN [5]              ; Sample RX_PIN into ISR (6 ticks)
    JMP X--, bit_loop [1]           ; Loop (2 ticks -> 8 ticks/bit exact)
    PUSH                            ; Deliver byte to 8B RX FIFO
    JMP rx_loop
