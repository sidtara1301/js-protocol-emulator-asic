; firmware/can_arb.asm — v2.2 CAN 2.0 Open-Drain Arbitration Loss Detector
; Pinout: uio[2] = CAN open-drain bus; uo[0] = side-set arbitration-lost indicator

.define CAN_PIN  2

    ODPIN CAN_PIN                   ; Hardware-lock Pin 2 open-drain
    PULL                            ; Load arbitration bit (MSB=1 recessive)
    OUT OD MSB, CAN_PIN [2]         ; Release recessive (OE=0), wait 2-FF sync
    IN  MSB, CAN_PIN                ; Sample bus: dominant 0 while OE=0 -> COLLISION!
    JMPCFG COLLISION                ; Select hardware collision_flag_q as JMP source
    JMP COND_HIGH, arb_lost         ; Branch immediately on arbitration loss
    HALT side 0                     ; Won arbitration
arb_lost:
    HALT side 1                     ; Lost arbitration (assert sm0_side_set=1)
