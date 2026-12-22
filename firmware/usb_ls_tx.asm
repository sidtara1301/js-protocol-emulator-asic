; firmware/usb_ls_tx.asm — v2.2 Low-Speed USB 1.500 Mbps Transmitter (NRZI + CRC-16)
; CoProc: LINE_USB_NRZI (2), CRC_MODE_USB16 (1), tx_pin_en=1, diff_en=1 (D+/D-)
; Timing: div=40 @ 60 MHz -> exact 1.500 Mbps; 1-tick/bit matches 6-ones stuff stalls.

    COPROC_INIT TX, RX              ; Seed USB CRC-16 (0xFFFF) & NRZI/6-ones stuffer
    PULL                            ; Load 8-bit USB payload into OSR
    .rept 8
    OUT COPROC LSB CRC              ; Shift 8 payload bits LSB-first + CRC-16
    .endr
    .rept 16
    OUT COPROC LSB FLUSH            ; Flush 16-bit hardware CRC-16
    .endr
    HALT
