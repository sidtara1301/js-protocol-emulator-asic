; =============================================================================
; firmware/uart_rx.asm — 8N1 UART Receiver (8 Protocol Ticks / Bit)
; Target ASIC: tt_um_protocol_emulator (16-bit Side-Set PIO ISA)
;
; Pinout Mapping (matches info.yaml):
;   GPIO[1] (uio[1]) = UART_RX (High-Z Input, Idle HIGH)
;
; Sampling Timing (8 Protocol Ticks / Bit):
;   - WAIT detects Start Bit falling edge (1 -> 0) at Tick T0.
;   - WAIT delay [3] advances to T0 + 4  (center of Start Bit).
;   - MOV X, 7 [7]   advances to T0 + 12 (center of Data Bit 0, 1.5x bit time).
;   - Each loop iteration (IN [3] + JMP [3]) advances by exactly 8 Ticks:
;       Bit 0 @ T0+12, Bit 1 @ T0+20, ..., Bit 7 @ T0+68.
;   - Loop fall-through lands at T0 + 76 (center of Stop Bit [T0+72..T0+80)).
;   - WAIT 1 (1) + PUSH (1) + JMP (1) re-arms WAIT at T0 + 79, supporting
;     100% continuous back-to-back UART frames with zero inter-byte gap.
; =============================================================================

.define RX_PIN    1
.define BAUD_DIV  0             ; Must match transmitter BAUD_DIV (17 @ 115200)

; --- Hardware Initialization ---
MOV CLKDIV, BAUD_DIV        ; Match transmitter protocol-tick rate
MOV PINDIR, 0b000000        ; Keep all GPIO pins safely High-Z Input
WAIT 1, RX_PIN              ; Ensure line is idle HIGH before arming


rx_loop:
; --- Synchronize to Start Bit Falling Edge & Align to Mid-Bit ---
WAIT 0, RX_PIN [3]          ; Wait for Start Bit (0), delay 3 -> T0 + 4
MOV X, 7 [7]                ; Load X = 7, delay 7 -> T0 + 12 (Bit 0 center)

rx_bit_loop:
; --- Sample 8 Data Bits (LSB-First into ISR[7], Right-Shifted) ---
IN LSB, RX_PIN [3]          ; Sample RX_PIN into ISR (1 + 3 = 4 Ticks)
JMP X--, rx_bit_loop [3]    ; Loop 8 times (1 + 3 = 4 Ticks -> 8 Ticks/bit)

; --- Verify Stop Bit & Deliver Received Byte to Host RX FIFO ---
WAIT 1, RX_PIN              ; Verify Stop Bit is HIGH (T0 + 76)
PUSH                        ; Push assembled 8-bit ISR into Host RX FIFO
JMP rx_loop                 ; Re-arm before T0 + 80 for back-to-back frames
