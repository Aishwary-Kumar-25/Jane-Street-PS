; UART TX (8N1, LSB-first)
; uio[1] = TX (idle HIGH)
; Each bit lasts exactly 8 engine ticks

    SET PINDIRS, 0b00010     ; uio[1] (TX) as output
    SET PINS,    0b00010 [7] ; Idle HIGH for 8 ticks
    SET X,       7           ; Loop 8 times (7 down to 0)
    SET PINS,    0b00000 [7] ; Start bit (LOW) for 8 ticks

bit_loop:
    OUT          [6]         ; Shift LSB to TX (1 + 6 = 7 ticks)
    JMP X--, bit_loop        ; Loop back (1 tick) -> 8 ticks/bit

    SET PINS,    0b00010 [7] ; Stop bit (HIGH) for 8 ticks

halt:
    JMP halt
