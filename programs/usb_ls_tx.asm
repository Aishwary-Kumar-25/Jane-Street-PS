; USB Low-Speed (1.5 Mbps @ 60 MHz simulation clock, clk_div = 39) DATA0 Packet TX
; NOTE: info.yaml/config.json currently target 50 MHz (20 ns); 60 MHz is simulation-only
;       until CLOCK_PERIOD=16.6 closes timing in gds.yaml.
; uio[0] = D+, uio[1] = D- (differential pair via diff_tx_en=1)
; Host config:
;   CTRL (0x80): shift_lsb=1, out_pin_sel=0
;   CLK_DIV (0x81): 39 (40 clocks/bit at 60 MHz = 666.667 ns / exact 1.500 Mbps)
;   CRC (0x88..0x8A): poly_ref=0xA001, width_m1=15, lsb_first=1, crc_en=1
;   CODER_CFG (0x87): NRZI(01), diff_tx_en=1, bit_stuff_en=1, thresh=6, nrzi_init=0,
;                     crc_tx_en=1, crc_init_ones=1, crc_xorout=1
;   CRC_AUTO_CFG (0x8F): skip_bytes=2 (SYNC+PID), auto_en=1, append_cnt_m1=1 (2B CRC-16), reset=1
;   ENGINE_CFG (0x8B): auto_pull_en=1
; TX FIFO contents (5 bytes): SYNC(0x80), PID(0xC3), DATA(0xFF, 0xA5, 0x3C)
; Fully gapless: CRC auto-initializes on PID bit 7, hashes ONLY DATA (excl. stuffed 0 bits),
; and auto-appends the 2-byte CRC-16 (LSB-first) with zero stalled ticks before SE0 -> J EOP.

    SET PINDIRS, 0b00011     ; D+ (uio[0]) and D- (uio[1]) as outputs
    SET PINS,    0b00010     ; Low-Speed idle J state: D+=0, D-=1
    PULL BLOCK               ; Load SYNC (0x80)
    OUT 8                    ; SYNC (skipped by CRC)
    OUT 8                    ; PID  (skipped by CRC; auto-inits CRC on bit 7)
    OUT 8                    ; Data byte 0 (0xFF triggers bit-stuffing!)
    OUT 8                    ; Data byte 1 (0xA5)
    OUT 8                    ; Data byte 2 (0x3C; auto-loads CRC-16[7:0] on bit 7)
    OUT 8                    ; CRC-16 low byte  (auto-appended, gapless)
    OUT 8                    ; CRC-16 high byte (auto-appended, gapless)
    SET PINS,    0b00000 [1] ; EOP: SE0 (D+=0, D-=0) for 2 bit times
    SET PINS,    0b00010     ; Return to idle J state (D+=0, D-=1)

halt:
    JMP halt
