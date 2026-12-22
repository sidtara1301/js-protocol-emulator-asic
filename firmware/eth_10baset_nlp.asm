; =============================================================================
; firmware/eth_10baset_nlp.asm — IEEE 802.3 10BASE-T Normal Link Pulse (SM1)
; Target: tt_um_protocol_emulator v2.2 (SM1, 6/32 L0 words)
;
; Hardware Bus Arbiter Guarantee (src/protocol_emulator_v2_top.sv):
;   - While SM0's Manchester TX is active (coproc_tx_busy == 1), hardware
;     seamlessly overrides uio[1:0] so SM1 can NEVER corrupt an Ethernet frame.
;   - When Manchester TX is idle, SM1 asserts uio[1:0] = (TX+=1, TX-=0) for
;     exact 6 clocks (100.0 ns @ 60 MHz, matching IEEE 802.3 Clause 14 NLP).
; =============================================================================

.define TX_MASK  0b0011

    SET TX_MASK, 0b0001         ; Preload positive differential NLP (TX+=1, TX-=0)
nlp_loop:
    MOV PINDIR, 0b000011 [5]    ; Drive uio[1:0]=(1,0) for 6 ticks (100.0 ns @ 60 MHz)
    MOV PINDIR, 0b000000        ; Release uio[1:0] back to CoProc idle (0,0)
    MOV X, 63                   ; Inter-pulse quiet counter
gap_loop:
    JMP X--, gap_loop [7]       ; Wait 64 * 8 = 512 ticks (8.53 us @ div=1)
    JMP nlp_loop                ; Continuous link keepalive
