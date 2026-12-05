; SPI Mode 0 Master (8-bit full-duplex)
; uio[0] = SCK (controlled via side-set)
; uio[1] = MOSI
; uio[2] = CS_N
; uio[3] = MISO (input)

    SET PINDIRS, 0b00111    ; CS_N, MOSI, SCK as outputs; MISO as input
    SET PINS,    0b00100    ; Idle: CS_N = 1, MOSI = 0, SCK = 0
    SET PINS,    0b00000    ; Assert CS_N = 0 (start transfer)
    SET X,       7          ; Loop 8 times (7 down to 0)

bit_loop:
    OUT          side 0     ; Shift MSB to MOSI while SCK = 0
    IN           side 1     ; Sample MISO while SCK = 1 (rising edge)
    JMP X--, bit_loop side 0 ; Loop back while SCK = 0 (falling edge)

    SET PINS,    0b00100    ; Deassert CS_N = 1 (end transfer)

halt:
    JMP halt                ; Stay here when done
