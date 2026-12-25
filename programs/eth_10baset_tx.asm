; 10BASE-T Ethernet (10 Mbps IEEE 802.3 Manchester @ 60 MHz simulation clock, clk_div = 2)
; NOTE: info.yaml/config.json currently target 50 MHz (20 ns); 60 MHz is simulation-only
;       until CLOCK_PERIOD=16.6 closes timing in gds.yaml.
; NOTE: This demo transmits a short 6-byte sample body + 4-byte FCS (to fit in one preload
;       of the 16-byte TX FIFO), NOT a full 64-byte minimum IEEE 802.3 MAC frame.
; uio[0] = TX+, uio[1] = TX- (differential pair via diff_tx_en=1)
; Host config:
;   CTRL (0x80): shift_lsb=1, out_pin_sel=0
;   CLK_DIV (0x81): 2 (3 clocks/half-bit at 60 MHz = 50.0 ns / exact 20 Mbaud)
;   CRC (0x88..0x8A): poly_ref=0xEDB88320, width_m1=31, lsb_first=1, crc_en=1
;   CODER_CFG (0x87): Manchester(10), coder_inv=0, diff_tx_en=1, crc_tx_en=1,
;                     crc_init_ones=1, crc_xorout=1
;   CRC_AUTO_CFG (0x8F): skip_bytes=8 (7x Preamble+SFD), auto_en=1, append_cnt_m1=3 (4B FCS), reset=1
;   ENGINE_CFG (0x8B): auto_pull_en=1
; TX FIFO contents (14 bytes): 7x 0x55 preamble, 0xD5 SFD, then 6-byte sample body.
; Fully gapless: ALL 18 bytes (288 half-bits) have exact 50.0 ns spacing with zero bubbles.

    SET PINDIRS, 0b00011     ; TX+ (uio[0]) and TX- (uio[1]) as outputs
    SET PINS,    0b00000     ; Idle (0,0)
    PULL BLOCK               ; Preamble byte 0 (0x55)
    OUT 8                    ; Preamble 0
    OUT 8                    ; Preamble 1
    OUT 8                    ; Preamble 2
    OUT 8                    ; Preamble 3
    OUT 8                    ; Preamble 4
    OUT 8                    ; Preamble 5
    OUT 8                    ; Preamble 6
    OUT 8                    ; SFD (0xD5; auto-inits CRC-32 on bit 7)
    OUT 8                    ; Body byte 0
    OUT 8                    ; Body byte 1
    OUT 8                    ; Body byte 2
    OUT 8                    ; Body byte 3
    OUT 8                    ; Body byte 4
    OUT 8                    ; Body byte 5 (auto-loads FCS[7:0] on bit 7)
    OUT 8                    ; FCS byte 0 (auto-appended, gapless)
    OUT 8                    ; FCS byte 1 (auto-appended, gapless)
    OUT 8                    ; FCS byte 2 (auto-appended, gapless)
    OUT 8                    ; FCS byte 3 (auto-appended, gapless)
    SET PINS,    0b00000     ; End of frame idle

halt:
    JMP halt
