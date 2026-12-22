; firmware/spi_master.asm — v2.2 Full-Duplex SPI Mode 0 Master (CPOL=0, CPHA=0)
; Pinout: uo[0] = SCLK (side-set), uio[0] = MOSI, uio[1] = MISO
; Timing: 3 ticks/bit -> div=4 @ 60 MHz = 5.000 MHz SCLK

.define MOSI_PIN 0
.define MISO_PIN 1

    MOV PINDIR, 0b000001 side 0     ; uio[0]=MOSI out, SCLK idle LOW
spi_loop:
    PULL side 0                     ; Blocking pull of TX byte
    MOV X, 7 side 0                 ; 8 bits MSB-first
bit_loop:
    OUT MSB, MOSI_PIN side 0        ; Drive MOSI while SCLK=0 (1 tick)
    IN  MSB, MISO_PIN side 1        ; Sample MISO on rising SCLK=1 (1 tick)
    JMP X--, bit_loop side 1        ; Hold SCLK=1 (1 tick -> 3 ticks/bit)
    PUSH side 0                     ; Return SCLK LOW, push MISO byte
    JMP spi_loop side 0
