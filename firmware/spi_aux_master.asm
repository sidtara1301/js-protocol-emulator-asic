; =============================================================================
; firmware/spi_aux_master.asm — Auxiliary Full-Duplex SPI Mode 0 Master (SM3)
; Target: tt_um_protocol_emulator v2.2 (SM3, 11/32 L0 words)
;
; Designed to run concurrently alongside 10BASE-T Ethernet (SM0/SM1/SM2) with
; zero pin overlap:
;   uo_out[6] = SCLK (SM3 dedicated Side-Set output, CPOL=0, CPHA=0)
;   uio[3]    = CS_N (Active-Low Chip Select, Idle HIGH)
;   uio[4]    = MOSI (MSB-First Output)
;   uio[5]    = MISO (MSB-First Input)
;
; Timing: 4 ticks/SCLK bit -> host sets clkdiv=3 @ 60 MHz for 5.0 MHz SCLK.
; =============================================================================

.define CS_MASK   0b1000
.define MOSI_PIN  4
.define MISO_PIN  5

    SET CS_MASK, 0b1000 side 0      ; CS_N = 1 (Idle HIGH), SCLK = 0
    MOV PINDIR, 0b011000 side 0     ; uio[3]=CS_N Out, uio[4]=MOSI Out, uio[5]=MISO In
spi_loop:
    PULL side 0                     ; Blocking pull of TX byte into OSR
    MOV X, 7 side 0                 ; 8 bits MSB-first
    SET CS_MASK, 0b0000 side 0 [1]  ; Assert CS_N LOW (2-tick setup)
bit_loop:
    OUT MSB, MOSI_PIN side 0 [1]    ; Drive MOSI while SCLK = 0 (2 ticks)
    IN  MSB, MISO_PIN side 1        ; Sample MISO on SCLK rising edge (1 tick)
    JMP X--, bit_loop               ; Hold SCLK = 1 (1 tick) -> exact 50% duty cycle
    PUSH side 0 [1]                 ; SCLK = 0, push MISO byte to RX FIFO, CS hold
    SET CS_MASK, 0b1000 side 0 [1]  ; Deassert CS_N HIGH
    JMP spi_loop side 0
