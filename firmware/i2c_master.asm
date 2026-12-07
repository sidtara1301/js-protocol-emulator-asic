; =============================================================================
; firmware/i2c_master.asm — Open-Drain I2C Master (Write + ACK/NACK + Clock Stretching)
; Target ASIC: tt_um_protocol_emulator (16-bit Side-Set PIO ISA)
;
; Pinout Mapping (matches info.yaml):
;   GPIO[2] (uio[2]) = SDA (Open-Drain Bidirectional, External Pull-Up)
;   GPIO[3] (uio[3]) = SCL (Open-Drain Bidirectional, External Pull-Up)
;
; Open-Drain Hardware Guarantee:
;   ODPIN 2 & ODPIN 3 lock open_drain_mask_q[3:2] = 2'b11 in execution_core:
;     - Writing '1' via SET or OUT releases uio_oe -> High-Z (pulled HIGH)
;     - Writing '0' via SET or OUT asserts  uio_oe -> Actively driven LOW
;     - Neither pin can EVER actively drive HIGH (zero bus contention risk)
;
; Clock Timing (Uniform 3-Phase Protocol-Tick Engine):
;   - 1 I2C Bit = 8 Protocol Ticks = 24 * (I2C_DIV + 1) system clocks
;   - At f_clk = 50 MHz:
;       I2C_DIV =  0 -> 2.083 MHz SCL (fast RTL simulation)
;       I2C_DIV =  5 -> 347.2 kHz SCL (~400 kHz Fast-Mode I2C)
;       I2C_DIV = 20 ->  99.2 kHz SCL (~100 kHz Standard-Mode I2C)
;
; Host Protocol:
;   - Host pushes 1 byte to TX FIFO -> ASIC transmits START + 8-bit byte (MSB-first)
;     + 9th ACK clock (with SCL clock-stretching support) + STOP.
;   - ASIC pushes 1 status byte to RX FIFO:
;       0x00 = Slave ACK  (SDA pulled LOW on 9th clock)
;       0x01 = Slave NACK (SDA stayed HIGH on 9th clock)
; =============================================================================

.define SDA_PIN       2
.define SCL_PIN       3
.define SDA_MASK      0b0100
.define SCL_MASK      0b1000
.define BUS_MASK      0b1100
.define I2C_DIV       0

; --- Hardware Initialization (Open-Drain Bus Idle: SDA=Z, SCL=Z) ---
MOV CLKDIV, I2C_DIV         ; Configure I2C bit-rate prescaler
ODPIN SDA_PIN               ; Hardware-lock GPIO[2] (SDA) as Open-Drain
ODPIN SCL_PIN               ; Hardware-lock GPIO[3] (SCL) as Open-Drain
SET BUS_MASK, 0b1100        ; Preload SDA=1 (Z), SCL=1 (Z)
MOV PINDIR, 0b001100 [1]    ; Enable open-drain control on GPIO[3:2]


i2c_loop:
; --- Wait for Next Outgoing Byte from Host TX FIFO ---
PULL                        ; Blocking pull of 8-bit payload into OSR
MOV X, 7                    ; Set bit loop counter X = 7 (8 bits: 7..0)

; --- Generate I2C START Condition (SDA falls while SCL is HIGH) ---
SET BUS_MASK, 0b1100 [1]    ; Ensure bus idle (SDA=Z, SCL=Z)
MOV PINDIR, 0b001100        ; Restore OE enable on SDA & SCL
WAIT 1, SCL_PIN             ; Confirm SCL is HIGH before START
SET SDA_MASK, 0b0000 [1]    ; Pull SDA LOW while SCL is HIGH (START)
SET SCL_MASK, 0b0000 [1]    ; Pull SCL LOW to begin bit 7 setup


bit_loop:
; --- Transmit 8 Data Bits (MSB-First, Open-Drain) ---
OUT OD MSB, SDA_PIN [1]     ; Drive SDA LOW (bit=0) or Release Z (bit=1)
SET SCL_MASK, 0b1000        ; Release SCL HIGH (external pull-up)
WAIT 1, SCL_PIN [1]         ; Support slave clock stretching; hold SCL HIGH
SET SCL_MASK, 0b0000        ; Pull SCL LOW (end of bit clock)
JMP X--, bit_loop           ; Loop for all 8 bits (X = 7..0)

; --- 9th Clock Cycle: Release SDA & Sample Slave ACK/NACK ---
SET SDA_MASK, 0b0100 [1]    ; Release SDA HIGH (High-Z) so slave can ACK
SET SCL_MASK, 0b1000        ; Release SCL HIGH for ACK phase
WAIT 1, SCL_PIN             ; Wait for slave clock stretching if any
IN  MSB, SDA_PIN [1]        ; Sample SDA into ISR[0]: 0x00=ACK, 0x01=NACK
SET SCL_MASK, 0b0000 [1]    ; Pull SCL LOW after ACK sample

; --- Generate I2C STOP Condition (SDA rises while SCL is HIGH) ---
SET SDA_MASK, 0b0000        ; Preload SDA LOW while SCL is LOW
MOV PINDIR, 0b001100 [1]    ; Re-enable SDA OE so SDA is actively pulled LOW
SET SCL_MASK, 0b1000        ; Release SCL HIGH
WAIT 1, SCL_PIN [1]         ; Support clock stretching; hold STOP setup
SET SDA_MASK, 0b0100 [1]    ; Release SDA HIGH while SCL is HIGH (STOP)

; --- Report ACK (0x00) / NACK (0x01) Status to Host RX FIFO ---
PUSH                        ; Push ISR to RX FIFO (hardware clears ISR to 0)
JMP i2c_loop                ; Ready for next I2C transaction
