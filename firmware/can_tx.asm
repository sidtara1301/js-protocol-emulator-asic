; firmware/can_tx.asm — v2.2 CAN 2.0 1.000 Mbps Transmitter (Hardware Stuff + CRC-15)
; CoProc: LINE_CAN_STUFF (3), CRC_MODE_CAN15 (3), tx_pin_en=1; div=60 @ 60 MHz
; Uses 1-tick/bit unrolled OUT COPROC so hardware bit-stuff stalls match exact 1-bit time.

    COPROC_INIT TX, RX              ; Seed TX CRC-15 (0x0000) & 5-bit stuffer
    PULL                            ; Load 8-bit CAN payload into OSR
    .rept 8
    OUT COPROC MSB CRC              ; Shift 8 payload bits MSB-first + CRC-15
    .endr
    .rept 15
    OUT COPROC MSB FLUSH            ; Flush 15-bit hardware CRC-15
    .endr
    HALT
