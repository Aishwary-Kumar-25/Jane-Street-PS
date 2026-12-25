## How it works

This project is a general-purpose, programmable protocol emulator ASIC targeting IHP 130 nm CMOS5L on Tiny Tapeout (`8x4` tiles). The project currently declares and constrains **50 MHz** (`CLOCK_PERIOD: 20` ns in `src/config.json`); **60 MHz** rates used in `tb_usb_eth_xsim.sv` (exact 40x oversampling for 1.5 Mbps Low-Speed USB and 3 clocks/half-bit for 10BASE-T Ethernet) are **simulation-only** until `CLOCK_PERIOD: 16.6` closes timing in `gds.yaml`.

### Architecture (v0.4)

- **`host_spi_loader`**: Receives 24-bit SPI Mode 0 frames (`{cmd[7:0], data[15:0]}`) through 2-FF/3-FF synchronizers. Addresses the 256 x 16-bit shared instruction memory (`0x00..0x7F` + bank bit), configures both engines, FIFOs, IRQs, line coder, and CRC, and provides safe atomic RX FIFO pop.
- **`sram` (`RM_IHPSG13_1P_256x16_c2_bm_bist`)**: Hard IHP SG13CMOS5L **256 x 16-bit single-port SRAM macro** shared by both engines via a 1-cycle read arbiter + 1-word per-engine instruction cache with zero-wait-state bypass (powered via `Project.ExtendPowerStripes` / `librelane_plugin_sram_pdn.py`, adapted from `TinyTapeout/ttihp-cmos5l-sram-example`).
- **`proto_engine` (Engine 0)**: Full protocol engine with 8-bit `PC` + `SET PAGE`, 16-bit clock divider, 3-bit delay (`[0..7]`), **multi-bit `OUT N` / `IN N` (`1..31` bits)**, **auto-push / auto-pull** every 8 payload bits, 2-FF input synchronizers, edge/phase resync, **NRZ / NRZI / Manchester** TX+RX coding, differential TX pair (`out_pin_sel ^ 1`), and 1s-stuffing/unstuffing (USB LS / HDLC style) with `line_err`.
- **`aux_engine` (Engine 1)**: Compact concurrent engine sharing the 256 x 16-bit SRAM macro and 2-FF synchronized `pin_in`, with its own `PC`, clock divider, `X`/`Y`/`OSR`/`ISR`, pin muxes, side-set pin, and per-pin ownership mask (`eng1_pin_mask`) for simultaneous protocols (e.g., 10BASE-T NLP keepalive pulses or a second serial channel).
- **`sync_fifo` (TX & RX)**: Two 16 x 8-bit pure Verilog-2001 FWFT synchronous FIFOs with overflow tracking and combinational handshake.
- **`crc_engine`**: General-purpose 1..32-bit serial CRC/LFSR (normal MSB-first or reflected LSB-first, all-0/all-1 init, optional xor-out; covers USB CRC-5/CRC-16, Ethernet CRC-32, CAN CRC-15, SMBus CRC-8).

### Pinout

| Pin | Direction | Function |
| --- | --- | --- |
| `ui[0]` | Input | `HOST_CS_N` (active low) |
| `ui[1]` | Input | `HOST_SCLK` (SPI Mode 0) |
| `ui[2]` | Input | `HOST_MOSI` |
| `uo[0]` | Output | `HOST_MISO` (24-bit readback muxed by `0x8A[13:11]`) |
| `uo[1]` | Output | `HOST_IRQ` (maskable over RX non-empty, TX empty, engine IRQ, overflow) |
| `uio[7:0]` | Bidir | Protocol I/O bus (shared via per-pin mask between Engine 0 and Engine 1) |

### Host SPI Command Map (24-bit frames: `{cmd[7:0], data[15:0]}`)

| `cmd` | Action |
| --- | --- |
| `0x00`..`0x7F` | Write `data[15:0]` to shared 256 x 16 IMEM at `{imem_bank, cmd[6:0]}` |
| `0x80` | `CTRL`: `[0]=en`, `[1]=shift_lsb`, `[2]=side_pindirs`, `[5:3]=out_pin_sel`, `[8:6]=in_pin_sel`, `[11:9]=jmp_pin_sel`, `[12]=sync_bypass`, `[14:13]=resync_mode` |
| `0x81` | `CLK_DIV`: Engine 0 16-bit divider (1 tick every `clk_div + 1` clocks) |
| `0x82` | `TX_DATA` (legacy): direct load of `data[7:0]` into Engine 0 `OSR` |
| `0x83` | `TX_FIFO_PUSH`: push `data[7:0]` into 16-byte TX FIFO |
| `0x84` | `FIFO_IRQ_CTRL`: `[0]=tx_clear`, `[1]=rx_clear`, `[2]=irq_sw_clr`, `[3]=irq_en_rx_ne`, `[4]=irq_en_tx_empty`, `[5]=irq_en_sw`, `[6]=irq_en_ovf` |
| `0x85` | `RESYNC_DIV`: 16-bit `div_cnt` reload value on `resync_mode` edge match |
| `0x86` | `RX_FIFO_POP`: atomically pops the RX FIFO head byte (armed only when `read_mode==000` and FIFO non-empty at `cs_falling`) |
| `0x87` | `CODER_CFG`: `[1:0]=line_mode`, `[2]=coder_inv`, `[3]=diff_tx_en`, `[4]=bit_stuff_en`, `[7:5]=stuff_thresh` (`0`->`6`), `[8]=coder_reset`, `[9]=nrzi_init`, `[10]=crc_tx_en`, `[11]=crc_rx_en`, `[12]=crc_init_strobe`, `[13]=crc_init_ones`, `[14]=crc_xorout` |
| `0x88` | `CRC_POLY_LO`: `crc_poly[15:0]` |
| `0x89` | `CRC_POLY_HI`: `crc_poly[31:16]` |
| `0x8A` | `CRC_CFG`: `[4:0]=width_m1`, `[5]=lsb_first`, `[6]=crc_en`, `[7]=host_step`, `[8]=host_step_val`, `[13:11]=read_mode` (`000`=FIFO/status, `001`=CRC[15:0]+status, `010`=CRC[31:16]+status, `011`=line_err+status+rx_count, `100`=eng1_rx+status+rx_count) |
| `0x8B` | `ENGINE_CFG`: `[0]=imem_bank`, `[1]=auto_push_en`, `[2]=auto_pull_en`, `[3]=cnt_reset`, `[5:4]=jmp_page_init`, `[6]=eng1_en`, `[7]=eng1_shift_lsb`, `[15:8]=eng1_start_pc` |
| `0x8C` | `ENG1_PIN_CFG`: `[2:0]=out_pin`, `[5:3]=in_pin`, `[8:6]=jmp_pin`, `[11:9]=side_pin`, `[13]=eng1_reset` |
| `0x8D` | `ENG1_CLK_DIV`: Engine 1 16-bit divider |
| `0x8E` | `ENG1_MASK_TX`: `[7:0]=eng1_pin_mask`, `[15:8]=eng1_tx_data` (loads Engine 1 `OSR`) |
| `0x8F` | `CRC_AUTO_CFG`: `[4:0]=crc_skip_bytes`, `[5]=crc_auto_en`, `[7:6]=crc_append_cnt_m1` (`0..3` -> `1..4B`), `[8]=crc_auto_reset` (gapless header-skip + CRC auto-append) |
| `0xFF` | NOP: safely peeks the active `read_mode` word on `HOST_MISO` |

### Instruction Set (16-bit)

`[15:13] opcode | [12:10] delay (0..7) | [9] side_en | [8] side_val | [7:0] operand`

- `JMP` (`000`): unconditional, `X--`, `!PIN`, or `PIN` jump to `{jmp_page, operand[5:0]}`
- `WAIT` (`001`): stall until synchronized `pin_in[idx] == pol`
- `IN [N]` (`010`): shift `N` (`0`/`1`->1, `2..31`) decoded/unstuffed bits into `ISR` (gapless multi-bit)
- `OUT [PINS|PINDIRS,] [N]` (`011`): shift `N` (`0`/`1`->1, `2..31`) payload bits out (gapless multi-bit)
- `PUSH` / `PULL` (`100`): Engine 0 FIFO transfer (`BLOCK` / `NOBLOCK`)
- `SET` (`101`): write 5-bit immediate to `X`, `Y`, `uio_out[4:0]`, `uio_oe[4:0]`, `PAGE` (`jmp_page[1:0]`), or `CRC` (`0`=freeze, `1`=enable, `2`=init, `3`=init+enable, `4..7`=freeze and load `crc_out` byte `0..3` into `OSR`). For gapless packet framing without `SET CRC` tick gaps, use `0x8F` (`CRC_AUTO_CFG`).
- `NOP` / `IRQ` (`111`): `operand=0` is `NOP`; `operand[7]=1` clears `irq_sw`; otherwise sets `irq_sw`

## How to test

1. Assemble a protocol program (supports `.org <addr>` and page-aware label checks for `JMP`): `python tools/asm.py programs/spi.asm -o programs/spi.hex`
2. Run cocotb (Icarus Verilog): `cd test && make`
3. Run all 7 standalone testbenches (`spi`, `uart`, `i2c`, `fifo_sync`, `coder_crc`, `v04`, `usb_eth`) in Icarus Verilog or Vivado `xsim` (see `test/README.md`). Note: Vivado `xsim` may return exit code `0` even on `$fatal`; always check stdout for `Fatal:`/`ERROR:`.

Note: On ASIC silicon, SRAM contents are uninitialized at reset; always load instructions via SPI while `en=0` and `eng1_en=0`. The 10BASE-T test (`tb_usb_eth_xsim.sv`) verifies a short 6-byte sample body + 4-byte FCS (fits in one 16-byte TX FIFO preload), not a full 64-byte minimum IEEE 802.3 MAC frame.
