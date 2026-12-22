; firmware/eth_10baset_rx.asm — v2.2 10BASE-T Ethernet Receiver (SM2, 10.0 Mbps)
; CoProc: sfd_match_en=1 (auto-locks on 0xD5), RX DMA drains AutoPushed bytes into
;         upper 2 KB SRAM ring and commits EOF frame descriptor + CRC-32 + timestamps.

    COPROC_AUTO PUSH                ; Enable zero-stall AutoPush into SM2 RX FIFO
    JMPCFG CLR, RX_EOF              ; Clear sticky EOF latch & select RX_EOF condition
rx_loop:
    IN COPROC LSB CRC               ; Recover Manchester bit + accumulate RX CRC-32
    JMP COND_HIGH, rx_done          ; Exit cleanly on TP_IDL EOF pulse
    JMP rx_loop
rx_done:
    HALT
