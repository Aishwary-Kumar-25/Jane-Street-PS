; I2C Master Write (1 byte + ACK check, open-drain)
; uio[0] = SCL (controlled via side-set with side_pindirs=1)
; uio[1] = SDA (open-drain via OUT PINDIRS / SET PINDIRS)

    SET PINS,    0b00000        ; Keep output registers LOW (open-drain)
    SET PINDIRS, 0b00000 [2]    ; Idle: release SCL=H, SDA=H
    SET PINDIRS, 0b00010 [2]    ; START: pull SDA=L while SCL=H
    SET X,       7       [2] side 0 ; Pull SCL=L, loop 8 bits (7 down to 0)

bit_loop:
    OUT PINDIRS          [1] side 0 ; Drive/release SDA while SCL=L
    NOP                  [2] side 1 ; Release SCL=H (slave samples SDA)
    JMP X--, bit_loop    [1] side 0 ; Pull SCL=L and loop

    ; 9th clock: ACK bit
    SET PINDIRS, 0b00001 [1]        ; Release SDA (oe=0), keep SCL=L (oe=1)
    IN                   [2] side 1 ; Release SCL=H and sample slave ACK on SDA
    NOP                  [1] side 0 ; Pull SCL=L

    ; STOP condition
    SET PINDIRS, 0b00011 [1]        ; Pull SDA=L, SCL=L
    SET PINDIRS, 0b00010 [2]        ; Release SCL=H while SDA=L
    SET PINDIRS, 0b00000 [2]        ; Release SDA=H while SCL=H (STOP)

halt:
    JMP halt
