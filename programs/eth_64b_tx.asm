; 10BASE-T Exact Minimum 64-byte IEEE 802.3 MAC Frame TX (@ 60 MHz, clk_div = 2)
; Uses the 2 KB (2048x8) SRAM TX FIFO to preload 68 bytes (7B preamble + 1B SFD + 60B frame body:
; 14B MAC header + 46B payload) and appends 4-byte IEEE 802.3 FCS automatically with
; zero gaps (64B MAC frame; 72B on wire = 1152 half-bits @ 50.0 ns).
; uio[0] = TX+, uio[1] = TX- (differential pair via diff_tx_en=1)

    SET PINDIRS, 0b00011     ; TX+ (uio[0]) and TX- (uio[1]) outputs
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
    OUT 8                    ; Body[0]  (Dst MAC)
    OUT 8                    ; Body[1]
    OUT 8                    ; Body[2]
    OUT 8                    ; Body[3]
    OUT 8                    ; Body[4]
    OUT 8                    ; Body[5]
    OUT 8                    ; Body[6]  (Src MAC)
    OUT 8                    ; Body[7]
    OUT 8                    ; Body[8]
    OUT 8                    ; Body[9]
    OUT 8                    ; Body[10]
    OUT 8                    ; Body[11]
    OUT 8                    ; Body[12] (EtherType)
    OUT 8                    ; Body[13]
    OUT 8                    ; Body[14] (Payload 0..45)
    OUT 8                    ; Body[15]
    OUT 8                    ; Body[16]
    OUT 8                    ; Body[17]
    OUT 8                    ; Body[18]
    OUT 8                    ; Body[19]
    OUT 8                    ; Body[20]
    OUT 8                    ; Body[21]
    OUT 8                    ; Body[22]
    OUT 8                    ; Body[23]
    OUT 8                    ; Body[24]
    OUT 8                    ; Body[25]
    OUT 8                    ; Body[26]
    OUT 8                    ; Body[27]
    OUT 8                    ; Body[28]
    OUT 8                    ; Body[29]
    OUT 8                    ; Body[30]
    OUT 8                    ; Body[31]
    OUT 8                    ; Body[32]
    OUT 8                    ; Body[33]
    OUT 8                    ; Body[34]
    OUT 8                    ; Body[35]
    OUT 8                    ; Body[36]
    OUT 8                    ; Body[37]
    OUT 8                    ; Body[38]
    OUT 8                    ; Body[39]
    OUT 8                    ; Body[40]
    OUT 8                    ; Body[41]
    OUT 8                    ; Body[42]
    OUT 8                    ; Body[43]
    OUT 8                    ; Body[44]
    OUT 8                    ; Body[45]
    OUT 8                    ; Body[46]
    OUT 8                    ; Body[47]
    OUT 8                    ; Body[48]
    OUT 8                    ; Body[49]
    OUT 8                    ; Body[50]
    OUT 8                    ; Body[51]
    OUT 8                    ; Body[52]
    OUT 8                    ; Body[53]
    OUT 8                    ; Body[54]
    OUT 8                    ; Body[55]
    OUT 8                    ; Body[56]
    OUT 8                    ; Body[57]
    OUT 8                    ; Body[58]
    OUT 8                    ; Body[59] (auto-loads FCS[7:0] on bit 7)
    OUT 8                    ; FCS[0]
    OUT 8                    ; FCS[1]
    OUT 8                    ; FCS[2]
    OUT 8                    ; FCS[3]
    SET PINS,    0b00000
    SET PAGE,    1

halt:
    JMP halt
