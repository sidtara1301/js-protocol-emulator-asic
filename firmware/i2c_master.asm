; firmware/i2c_master.asm — v2.2 Open-Drain I2C Master (START + Byte + ACK + STOP)
; Pinout: uio[2] = SDA (hardware OD locked), uio[3] = SCL (hardware OD locked)
; Timing: host sets div=15 @ 60 MHz (~400 kHz Fast-Mode I2C)

.define SDA_PIN   2
.define SCL_PIN   3
.define SDA_MASK  0b0100
.define SCL_MASK  0b1000
.define BUS_MASK  0b1100

    ODPIN SDA_PIN                   ; Hardware-lock SDA open-drain (zero active-HIGH)
    ODPIN SCL_PIN                   ; Hardware-lock SCL open-drain (zero active-HIGH)
    SET BUS_MASK, 0b1100            ; Idle High-Z (SDA=1, SCL=1)
    MOV PINDIR, 0b001100 [3]        ; Arm open-drain OE on pins [3:2]
i2c_loop:
    PULL                            ; Wait for outgoing byte
    MOV X, 7                        ; 8 bits MSB-first
    SET SDA_MASK, 0b0000 [3]        ; START: SDA=0 while SCL=1
    SET SCL_MASK, 0b0000 [3]        ; Pull SCL=0
bit_loop:
    OUT OD MSB, SDA_PIN [2]         ; Drive SDA open-drain (0=LOW, 1=Z)
    SET SCL_MASK, 0b1000 [3]        ; Release SCL HIGH
    SET SCL_MASK, 0b0000 [2]        ; Pull SCL LOW
    JMP X--, bit_loop
    SET SDA_MASK, 0b0100 [1]        ; Release SDA for slave ACK
    MOV PINDIR, 0b001000 [1]        ; Ensure SDA OE=0
    SET SCL_MASK, 0b1000 [3]        ; 9th clock HIGH
    IN  MSB, SDA_PIN                ; Sample ACK (0) / NACK (1)
    SET SCL_MASK, 0b0000 [2]        ; 9th clock LOW
    SET SDA_MASK, 0b0000            ; Preload SDA=0
    MOV PINDIR, 0b001100 [2]        ; Pull SDA LOW while SCL=0
    SET SCL_MASK, 0b1000 [3]        ; Release SCL HIGH
    SET SDA_MASK, 0b0100 [3]        ; STOP: release SDA HIGH while SCL=1
    PUSH                            ; Deliver ACK/NACK byte to RX FIFO
    JMP i2c_loop
