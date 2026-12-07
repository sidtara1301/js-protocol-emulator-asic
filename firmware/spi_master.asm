; =============================================================================
; firmware/spi_master.asm — Full-Duplex SPI Mode 0 Master (CPOL=0, CPHA=0)
; Target ASIC: tt_um_protocol_emulator (16-bit Side-Set PIO ISA)
;
; Pinout Mapping (matches info.yaml):
;   uo_out[0]        = SCLK (Dedicated Side-Set Clock Output, Idle LOW)
;   GPIO[0] (uio[0]) = CS_N (Active-Low Chip Select Output, Idle HIGH)
;   GPIO[1] (uio[1]) = MOSI (Master-Out Slave-In Output, MSB-First)
;   GPIO[2] (uio[2]) = MISO (Master-In Slave-Out Input, MSB-First)
;
; Clock Timing (Exact 50% Duty Cycle via Side-Set):
;   - SCLK LOW  half-period: OUT MSB [1]         = 2 Protocol Ticks
;   - SCLK HIGH half-period: IN MSB (1) + JMP(1) = 2 Protocol Ticks
;   - 1 SCLK Cycle = 4 Protocol Ticks = 12 * (SPI_DIV + 1) system clocks
;   - At f_clk = 50 MHz:
;       SPI_DIV = 0 -> 4.167 MHz SCLK (fast RTL simulation)
;       SPI_DIV = 3 -> 1.042 MHz SCLK (standard 1 MHz peripheral bus)
; =============================================================================

.define CS_MASK       0b0001
.define CS_MOSI_MASK  0b0011
.define MOSI_PIN      1
.define MISO_PIN      2
.define SPI_DIV       0

; --- Hardware Initialization (CPOL = 0, CS_N Idle HIGH) ---
MOV CLKDIV, SPI_DIV side 0  ; Configure SPI bit clock; force SCLK LOW
SET CS_MOSI_MASK, 0b0001 side 0 ; Preload CS_N = 1, MOSI = 0
MOV PINDIR, 0b000011 side 0 ; GPIO[0]=CS_N Out, GPIO[1]=MOSI Out, GPIO[2]=In


spi_loop:
; --- Wait for Outgoing Byte & Assert Chip Select ---
PULL side 0                 ; Blocking pull of TX byte into OSR (SCLK = 0)
MOV X, 7 side 0             ; Set bit loop counter X = 7 (8 bits: 7..0)
SET CS_MASK, 0b0000 side 0 [1] ; Assert CS_N LOW; hold 2 Ticks (CS setup)

bit_loop:
; --- Full-Duplex Mode 0 Bit Shift (MSB-First, 50% SCLK Duty Cycle) ---
; Drive MOSI while SCLK = 0 (2 Ticks setup before rising edge)
OUT MSB, MOSI_PIN side 0 [1]
; Sample MISO on SCLK rising edge (Side-Set drives SCLK = 1)
IN  MSB, MISO_PIN side 1
; Hold SCLK HIGH for 2nd tick while looping back for next bit
JMP X--, bit_loop

; --- Finish Byte, Return SCLK Idle LOW, Push RX Byte, Deassert CS_N ---
PUSH side 0 [1]             ; SCLK LOW, push MISO byte to RX FIFO, CS hold
SET CS_MASK, 0b0001 side 0 [1] ; Deassert CS_N HIGH; inter-frame quiet time
JMP spi_loop side 0         ; Ready for next SPI transaction
