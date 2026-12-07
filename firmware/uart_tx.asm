; =============================================================================
; firmware/uart_tx.asm — 8N1 UART Transmitter (8 Protocol Ticks / Bit)
; Target ASIC: tt_um_protocol_emulator (16-bit Side-Set PIO ISA)
;
; Pinout Mapping (matches info.yaml):
;   GPIO[0] (uio[0]) = UART_TX (Push-Pull Output, Idle HIGH)
;
; Timing Contract (Uniform 3-Phase Protocol-Tick Engine):
;   1 Protocol Tick = 3 * (BAUD_DIV + 1) system clocks
;   1 UART Bit      = 8 Protocol Ticks = 24 * (BAUD_DIV + 1) system clocks
;
; Common Baud Rates at f_clk = 50 MHz:
;   BAUD_DIV =  0  ->  24 clks/bit  (2.083 Mbaud — fast RTL simulation)
;   BAUD_DIV =  2  ->  72 clks/bit  (694.4 kbaud — divider scaling test)
;   BAUD_DIV = 17  -> 432 clks/bit  (115,741 baud — +0.47% vs 115,200)
;   BAUD_DIV = 35  -> 864 clks/bit  ( 57,870 baud — +0.47% vs  57,600)
; =============================================================================

.define TX_PIN    0
.define TX_MASK   0b0001
.define BAUD_DIV  0

; --- Hardware Initialization ---
MOV CLKDIV, BAUD_DIV        ; Configure uniform baud-rate prescaler
SET TX_MASK, 0b0001         ; Preload output latch HIGH (UART idle state)
MOV PINDIR, 0b000001 [2]    ; Enable GPIO[0] output driver; hold idle HIGH


tx_loop:
; --- Wait for Next Outgoing Byte from Host TX FIFO ---
PULL                        ; Blocking pull of 8-bit payload into OSR
MOV X, 7                    ; Set bit loop counter X = 7 (8 bits: 7..0)

; --- Start Bit (Logic 0, Exact 8 Protocol Ticks) ---
SET TX_MASK, 0b0000 [7]     ; Drive TX LOW for 1 + 7 = 8 Protocol Ticks


bit_loop:
; --- Data Bits 0..7 (LSB-First, Exact 8 Protocol Ticks / Bit) ---
OUT LSB, TX_PIN [3]         ; Shift OSR[0] onto TX pin (1 + 3 = 4 Ticks)
JMP X--, bit_loop [3]       ; Decrement X & loop (1 + 3 = 4 Ticks -> 8 total)

; --- Stop Bit (Logic 1, >= 8 Protocol Ticks) ---
SET TX_MASK, 0b0001 [7]     ; Drive TX HIGH for 1 + 7 = 8 Protocol Ticks
JMP tx_loop                 ; Return to idle and wait for next byte
