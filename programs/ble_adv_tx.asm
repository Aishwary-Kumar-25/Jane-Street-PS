; BLE 1M Advertising Packet TX (digital baseband @ 60 MHz, clk_div = 59 -> exact 1.000 Mbps)
; NOTE: Digital link-layer baseband only; an external 2.4 GHz GFSK RF front-end is required
;       for over-the-air Bluetooth Low Energy transmission.
; Host config:
;   CTRL (0x80): shift_lsb=1, out_pin_sel=1
;   CLK_DIV (0x81): 59 (60 clocks/bit at 60 MHz = 1.000 us/bit)
;   CRC_POLY (0x88..0x89): 0x00DA6000 (reflected BLE CRC-24)
;   CRC_SEED (0x90..0x91): 0x00AAAAAA (reflected 0x555555 advertising init)
;   CRC_CFG  (0x8A): width_m1=23, lsb_first=1, crc_en=1
;   CODER_CFG (0x87): NRZ, crc_tx_en=1, crc_xorout=0
;   WHITEN_CFG (0x92): seed=0x65 (ch 37), whiten_tx_en=1, crc_use_seed=1, whiten_auto_skip=1, reset=1
;   CRC_AUTO_CFG (0x8F): skip_bytes=5 (1B preamble + 4B AA), auto_en=1, append_cnt_m1=2 (3B CRC-24), reset=1
;   ENGINE_CFG (0x8B): auto_pull_en=1
; TX FIFO contents (16 bytes): 0xAA, 0xD6, 0xBE, 0x89, 0x8E, then 11-byte ADV_IND PDU.
; Output on uio[1]: 19 gapless bytes (5 raw header + 11 whitened PDU + 3 whitened CRC-24).

    SET PINDIRS, 0b00010     ; uio[1] = output
    SET PINS,    0b00000
    PULL BLOCK               ; Preamble (0xAA)
    OUT 8                    ; Preamble 0xAA (raw)
    OUT 8                    ; AA byte 0 (0xD6, raw)
    OUT 8                    ; AA byte 1 (0xBE, raw)
    OUT 8                    ; AA byte 2 (0x89, raw)
    OUT 8                    ; AA byte 3 (0x8E, raw; auto-inits CRC-24 + whitening on bit 7)
    OUT 8                    ; PDU[0] (whitened + CRC-24)
    OUT 8                    ; PDU[1]
    OUT 8                    ; PDU[2]
    OUT 8                    ; PDU[3]
    OUT 8                    ; PDU[4]
    OUT 8                    ; PDU[5]
    OUT 8                    ; PDU[6]
    OUT 8                    ; PDU[7]
    OUT 8                    ; PDU[8]
    OUT 8                    ; PDU[9]
    OUT 8                    ; PDU[10] (auto-loads CRC[7:0] on bit 7)
    OUT 8                    ; CRC[0] (whitened, gapless)
    OUT 8                    ; CRC[1] (whitened, gapless)
    OUT 8                    ; CRC[2] (whitened, gapless)
    SET PINS,    0b00000

halt:
    JMP halt
