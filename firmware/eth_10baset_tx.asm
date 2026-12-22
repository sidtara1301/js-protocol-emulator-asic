; firmware/eth_10baset_tx.asm — v2.2 Universal Variable-Length 10BASE-T TX (10.0 Mbps)
; Handles ANY IEEE 802.3 frame size (64B min .. 1,518B max MTU .. 2,040B) with
; ZERO microcode changes — host sets REG_TX_DMA_LEN = 8 (Pre+SFD) + payload_len.
; CoProc: LINE_MANCHESTER (1), CRC_MODE_ETH32 (0), tp_idl_en=1, tx_pin_en=1, diff_en=1
; Timing: half_clks=3 @ 60 MHz (6 clks/bit = 10.000 Mbps); SM0 runs at div=1 (60 MHz).

    COPROC_INIT TX, RX              ; Seed TX CRC-32 (0xFFFFFFFF)
    COPROC_AUTO PULL                ; Enable zero-stall AutoPull from TX DMA FIFO
    JMPCFG TX_DONE                  ; Branch condition = v2.2 JSRC_TX_DONE
    PULL                            ; Pull Preamble byte 0
    MOV X, 63                       ; 64 bits = 7B Preamble (0x55) + 1B SFD (0xD5)
pre_loop:
    OUT COPROC LSB RAW              ; Shift Preamble/SFD without CRC accumulation
    JMP X--, pre_loop
pay_loop:
    OUT COPROC LSB CRC              ; Stream payload bytes + live hardware CRC-32
    JMP COND_LOW, pay_loop          ; Loop until OSR, TX FIFO & TX DMA are all empty
    MOV X, 31                       ; 32 bits = 4B IEEE 802.3 FCS
fcs_loop:
    OUT COPROC LSB FLUSH            ; Shift out hardware CRC-32 FCS
    JMP X--, fcs_loop
    HALT                            ; Drops tx_valid -> CoProc emits IEEE 802.3 TP_IDL
