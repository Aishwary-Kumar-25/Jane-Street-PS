## How it works

This project is a general-purpose, programmable protocol emulator ASIC targeting IHP 130 nm CMOS5L on Tiny Tapeout (`8x4` tiles). Since **v0.5** (current: **v1.2**), the project declares **60 MHz** (`CLOCK_PERIOD: 16.6` ns in `src/config.json`, `clock_hz: 60000000` in `info.yaml`) for exact 40x USB Low-Speed (1.5 Mbps), 3 clocks/half-bit 10BASE-T Ethernet, and 60 clocks/bit BLE 1M baseband framing.

> **Physical Verification Status (v1.2 — GREEN):** Verified via GitHub Actions `gds.yaml` (**74/74 steps**, `GDS_logs_5.zip`): **`0` routing DRC**, **`0` GRT overflow** (`19.33%` routing util, `708,853 µm` wire length, `9m 48s` DRT), **`0` LVS errors**, **`0` antenna violations**, **`precheck` 10/10**, **`gl_test` @ 60 MHz**, and **`viewer`** all passing. Timing closed across all 3 corners with **`0/0` setup/hold violations**: slow (`1.08 V, 125 °C`) **`+0.2441 ns`** setup / `+0.5971 ns` hold (~61.1 MHz est. max), typ (`1.20 V, 25 °C`) **`+6.5113 ns`** / `+0.2790 ns`, fast (`1.32 V, -40 °C`) **`+9.3543 ns`** / **`+0.1026 ns`**. Power: **`8.63 mW` typ** (`6.91 mW` slow, `10.89 mW` fast — **−37.4%** vs. v0.6's `13.80 mW`). IR drop: **`0.233 mV` `VPWR` (`0.02%`) / `0.312 mV` `VGND` (`0.03%`)** worst (`0.0224 mV` avg). Area: **`40.7%` total** (`284,423 µm²` 4 SRAM macros = `7 KB` + `207,154 µm²` stdcells = `22.4%` stdcell util; `13,975` stdcells, `1,329` FFs). All 3 SRAM macro types passed `SramPsmView` `50/0` GDS validation with `0.0 µm²` removed-on-metal. Non-blocking notes: `118` slow / `81` typ / `40` fast `max_slew`, `13` `max_cap`, `3` `max_fanout` (tight SRAM pin limits), and `144` expected Magic abstract stripe overlaps.

### Architecture (v1.2)

```mermaid
flowchart LR
    HOST["RP2350 Host<br/>(ui[2:0], uo[1:0])"] <--> SPI["host_spi_loader<br/>24-bit SPI Mode 0"]
    SPI --> IMEM["sram_imem (2 KB)<br/>1024x16 SRAM"]
    SPI --> TX["sram_tx (2 KB)<br/>512x32 SRAM FIFO"]
    RX["sram_rx (2 KB)<br/>512x32 SRAM FIFO"] --> SPI
    IMEM --> E0["proto_engine (E0)"]
    IMEM --> E1["aux_engine (E1)"]
    TX --> E0
    E0 --> RX
    E0 <--> CRC["crc_engine (1..32b)"]
    E0 <--> XBAR["Loopback (0x9A)<br/>+ Pin Mask Mux"]
    E1 <--> XBAR
    XBAR <--> PINS["uio[7:0]"]
    XBAR --> TRACE["sram_trace (1 KB)<br/>512x16 @ 60 MHz"]
    E0 --> DBG["Debug / Telemetry (0x9B)"]
    E1 --> DBG
```

```text
  Die: 1724.16 x 710.64 um (8x4 Tiny Tapeout IHP CMOS5L)
  y = 710.64 +---[ 43 TT signal pins: x=29.8..191.0 ]----------------------+
             |                                              +-----------+  |
             |   Open pin escape corridor (369 um tall)     |  sram_rx  |  |
             |         ~12,737 stdcells (20.4% util)        | 512x32 N  |  |
             |         680,986 um wire (18.54% route)       +-----------+  |
             +----------+                      +----------+  (319 um gap)  |
             | sram_imem|                      |sram_trace| +-----------+  |
             | 1024x16  |                      | 512x16   | |  sram_tx  |  |
             | FS (2KB) |                      | FS (1KB) | | 512x32 FS |  |
  y = 3.78   +----------+----------------------+----------+ +-----------+  |
             x=3.36     240.16          947.52  1184.32  1295.96      1712.60
```

- **`host_spi_loader`**: Receives 24-bit SPI Mode 0 frames (`{cmd[7:0], data[15:0]}`) through 2-FF/3-FF synchronizers. Addresses the **1024 x 16-bit** shared instruction memory (`0x00..0x7F` + 3-bit bank via `0x96`), configures both engines, FIFOs, IRQs, line coder, CRC (incl. custom 32-bit seed), BLE whitening LFSR, 1..32-bit RX sync-word correlator, CAN bidir stuffing / glitch filter (`0x97`), trace buffer (`0x98..0x99`), internal loopback crossbar (`0x9A`), and single-step / telemetry (`0x9B`). Provides atomic RX FIFO pop plus exact 12-bit RX/TX FIFO count readback (`read_mode=101`/`110`).
- **`sram_imem` (`RM_IHPSG13_1P_1024x16_c2_bm_bist`)**: Hard IHP SG13CMOS5L **1024 x 16-bit (2 KB) single-port SRAM macro** shared by both engines via a 1-cycle read arbiter + 1-word per-engine instruction cache (bottom-left `FS` at `[3.36, 3.78]`).
- **`sram_trace` (`RM_IHPSG13_1P_512x16_c2_bm_bist`) + `trace_buffer`**: On-chip **512 x 16-bit (1 KB) 60 MHz logic analyzer** capturing `{e0_uio_in[7:0], uio_out[7:0]}` every `(trace_div + 1)` cycles with 7 trigger modes (immediate, pin rise/fall/both, `rx_sync_locked`, `line_err`, `irq_sw`) (bottom-edge `FS` at `[947.52, 3.78]`, clear of the top-edge TT I/O pins).
- **`sram_tx` & `sram_rx` (`2 x RM_IHPSG13_1P_512x32_c2_bm_bist`) + `sram_fifo_2k`**: Two hard **2048 x 8-bit (2 KB)** FWFT packet buffers with 32-bit head-word cache, 32-bit next-word prefetch, active-high byte-mask writes (`A_BM`), and write-through coherency (right edge `FS`/`N` at `[1295.96, 3.78]` and `[1295.96, 514.08]`, 319 µm open pin channel). Holds a **full 1,518-byte maximum IEEE 802.3 Ethernet MTU frame** (+ Preamble + SFD = 1,522B) in a single preload.
  All four SRAM macros are powered via `Project.ExtendPowerStripes` (`librelane_plugin_sram_pdn.py`), with `OpenROAD.IRDropReport` bracketed by `Project.SramPsmView`/`Project.SramPsmRestore` (fail-fast GDS `50/0` validation across all macros).
- **`proto_engine` (Engine 0)**: Full protocol engine with **10-bit `PC`** + `SET PAGE` (`0..15`), 16-bit clock divider, 3-bit delay (`[0..7]`), **multi-bit `OUT N` / `IN N` (`1..31` bits)**, **auto-push / auto-pull** every 8 payload bits, 2-FF input synchronizers + optional **3-sample majority-vote glitch filter**, edge/phase resync, **NRZ / NRZI / Manchester** TX+RX coding, differential TX pair (`out_pin_sel ^ 1`), **USB/HDLC 1s-stuffing** OR **CAN 2.0 bidirectional 0/1 bit-stuffing** (`0x97[0]`), **programmable 2-pin state match** (`0x97[10:9]`, default `2'b00` = USB `SE0`), **generic arbitration-loss detect** (`0x97[11]` → `arb_lost`), **`JMP Y--` nested loops** (`OP_JMPY` `3'b110`), **programmable 7-bit Galois LFSR scrambler** (`0x9C`, default `7'h44` = BLE `x^7 + x^4 + 1`) with TX auto-skip across header and continuous scrambling across auto-appended CRC bytes, and a **programmable 1..32-bit RX sync-word correlator** (`0x93..0x95`, optional stuff-counter seed via `0x95[8]`).
- **`aux_engine` (Engine 1)**: Compact concurrent engine sharing `sram_imem` with its own 10-bit `PC`, clock divider, `X`/`Y`/`OSR`/`ISR`, `JMP Y--` (`OP_JMPY`), pin muxes, side-set pin, and per-pin ownership mask (`eng1_pin_mask`).
- **`crc_engine`**: General-purpose 1..32-bit serial CRC/LFSR (normal MSB-first or reflected LSB-first, all-0 / all-1 / **custom 32-bit seed** init, optional xor-out; covers USB CRC-5/CRC-16, Ethernet CRC-32, **BLE CRC-24**, CAN CRC-15, SMBus CRC-8).
- **`pattern_timer` (`0x9D..0xA3`)**: Compact **1..4-byte masked sliding-window RX pattern matcher / frame filter** (per-bit wildcard mask, `pat_hit`, saturating 8-bit `pat_match_cnt`, optional `HOST_IRQ` and `sram_trace` trigger via `trig_mode=7`) plus a **24-bit programmable protocol timer / idle watchdog** (`16.67 ns`/tick @ 60 MHz up to `279.6 ms`; one-shot, periodic auto-reload, or activity-reset timeout on `rx_push | tx_byte_done`).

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
| `0x00`..`0x7F` | Write `data[15:0]` to shared 1024 x 16 IMEM at `{imem_bank[2:0], cmd[6:0]}` |
| `0x80` | `CTRL`: `[0]=en`, `[1]=shift_lsb`, `[2]=side_pindirs`, `[5:3]=out_pin_sel`, `[8:6]=in_pin_sel`, `[11:9]=jmp_pin_sel`, `[12]=sync_bypass`, `[14:13]=resync_mode` |
| `0x81` | `CLK_DIV`: Engine 0 16-bit divider (1 tick every `clk_div + 1` clocks) |
| `0x82` | `TX_DATA` (legacy): direct load of `data[7:0]` into Engine 0 `OSR` |
| `0x83` | `TX_FIFO_PUSH`: push `data[7:0]` into 2 KB (`2048 x 8`) SRAM-backed TX FIFO |
| `0x84` | `FIFO_IRQ_CTRL`: `[0]=tx_clear`, `[1]=rx_clear`, `[2]=irq_sw_clr`, `[3]=irq_en_rx_ne`, `[4]=irq_en_tx_empty`, `[5]=irq_en_sw`, `[6]=irq_en_ovf` |
| `0x85` | `RESYNC_DIV`: 16-bit `div_cnt` reload value on `resync_mode` edge match |
| `0x86` | `RX_FIFO_POP`: atomically pops the RX FIFO head byte (armed only when `read_mode==000` and FIFO non-empty at `cs_falling`) |
| `0x87` | `CODER_CFG`: `[1:0]=line_mode`, `[2]=coder_inv`, `[3]=diff_tx_en`, `[4]=bit_stuff_en`, `[7:5]=stuff_thresh` (`0`->`6`), `[8]=coder_reset`, `[9]=nrzi_init`, `[10]=crc_tx_en`, `[11]=crc_rx_en`, `[12]=crc_init_strobe`, `[13]=crc_init_ones`, `[14]=crc_xorout` |
| `0x88` | `CRC_POLY_LO`: `crc_poly[15:0]` |
| `0x89` | `CRC_POLY_HI`: `crc_poly[31:16]` |
| `0x8A` | `CRC_CFG`: `[4:0]=width_m1`, `[5]=lsb_first`, `[6]=crc_en`, `[7]=host_step`, `[8]=host_step_val`, `[13:11]=read_mode` (`000`=FIFO/status, `001`=CRC[15:0]+status, `010`=CRC[31:16]+status, `011`=timer_run/timer_done/pat_hit/arb_lost/rx_sync_locked/line_err+status+rx_count_sat, `100`=eng1_rx+status+rx_count_sat, `101`=rx_fifo_count[11:0]+status, `110`=tx_fifo_count[11:0]+status, `111`=`{0x9B[6] ? (0x9B[7] ? ext_pat_tmr : dbg_word) : trace_rdata, status}`) |
| `0x8B` | `ENGINE_CFG`: `[0]=imem_bank[0]`, `[1]=auto_push_en`, `[2]=auto_pull_en`, `[3]=cnt_reset`, `[5:4]=jmp_page_init[1:0]`, `[6]=eng1_en`, `[7]=eng1_shift_lsb`, `[15:8]=eng1_start_pc[7:0]` |
| `0x8C` | `ENG1_PIN_CFG`: `[2:0]=out_pin`, `[5:3]=in_pin`, `[8:6]=jmp_pin`, `[11:9]=side_pin`, `[13]=eng1_reset` |
| `0x8D` | `ENG1_CLK_DIV`: Engine 1 16-bit divider |
| `0x8E` | `ENG1_MASK_TX`: `[7:0]=eng1_pin_mask`, `[15:8]=eng1_tx_data` (loads Engine 1 `OSR`) |
| `0x8F` | `CRC_AUTO_CFG`: `[4:0]=crc_skip_bytes`, `[5]=crc_auto_en`, `[7:6]=crc_append_cnt_m1` (`0..3` -> `1..4B`), `[8]=crc_auto_reset` (updates `crc_run_en` and `whiten_tx_active` only when `crc_auto_en=1`) |
| `0x90` | `CRC_SEED_LO`: `crc_seed[15:0]` (custom CRC init seed) |
| `0x91` | `CRC_SEED_HI`: `crc_seed[31:16]` |
| `0x92` | `WHITEN_CFG`: `[6:0]=whiten_seed` (BLE: `{1'b1, ch[5:0]}`), `[7]=whiten_tx_en`, `[8]=whiten_rx_en` (gated by `rx_sync_locked` when `rx_sync_en=1`), `[9]=whiten_reset`, `[10]=crc_use_seed`, `[11]=whiten_auto_skip` (TX-only, active when `crc_auto_en=1`) |
| `0x93` | `RX_SYNC_WORD_LO`: `rx_sync_word[15:0]` |
| `0x94` | `RX_SYNC_WORD_HI`: `rx_sync_word[31:16]` |
| `0x95` | `RX_SYNC_CFG`: `[4:0]=rx_sync_len_m1` (`1..32` bits), `[5]=rx_sync_en`, `[6]=rx_sync_reset`, `[7]=rx_sync_auto_arm`, `[8]=rx_sync_seed_stuff` (seed `ones_cnt_rx`/`last_bit_rx` from matched sync bit, e.g. CAN SOF) |
| `0x96` | `IMEM_EXT_CFG`: `[2:0]=imem_bank[2:0]` (8 banks x 128 = `1024`), `[6:3]=jmp_page_init[3:0]` (16 pages x 64), `[8:7]=eng1_start_pc[9:8]` |
| `0x97` | `PROTO_EXT_CFG`: `[0]=stuff_bidir` (`0`=1s-stuffing, `1`=CAN bidirectional 0/1 stuffing), `[1]=glitch_filter_en` (`1`=3-sample majority vote when `sync_bypass=0`), `[10:9]=pair_match_val[1:0]` (default `2'b00`=USB SE0; also `J`/`K`/`SE1`/I2C bus-free), `[11]=arb_check_en` (sets sticky `arb_lost` in `read_mode=011[2]` when recessive `1` reads back `0` on next `exec_tick`; in `sync_bypass=0` mode use `clk_div >= 2` or `[2]` delay for 2-FF sync settling) |
| `0x98` | `TRACE_CFG`: `[0]=arm` (strobe), `[1]=stop` (strobe), `[4:2]=trig_mode` (`0`=imm, `1`=rise, `2`=fall, `3`=both, `4`=sync_lock, `5`=line_err, `6`=irq_sw, `7`=ext pat/timer), `[7:5]=trig_pin_sel`, `[15:8]=trace_div` (`0`=full 60 MHz) |
| `0x99` | `TRACE_RD_ADDR`: `[8:0]=addr` (`0..511`), launches 1-cycle SRAM read into `trace_rdata[15:0]` |
| `0x9A` | `LOOPBACK_CFG`: `[0]=loop_e0_to_e0`, `[1]=loop_e0_to_e1`, `[2]=loop_e1_to_e0`, `[10:3]=loop_pin_mask[7:0]` (internal same-pin crossbar, zero external wires) |
| `0x9B` | `DBG_CTRL`: `[0]=dbg_step` (1-cycle strobe), `[1]=dbg_halt`, `[2]=dbg_cnt_clear` (strobe), `[5:3]=dbg_mux_sel` (`0`=e0_pc, `1`=aux_pc, `2`=`{X,Y}`, `3`=`{OSR,rx_data}`, `4`=tx_byte_cnt, `5`=rx_byte_cnt, `6`=`{err_cnt,jmp_page,se0,sync_lock,line_err,halt}`, `7`=`{4'd0,done,armed,waddr[9:0]}`), `[6]=read_dbg_not_trace`, `[7]=dbg_ext_sel` (`{pat_match_cnt[7:0], 5'd0, timer_running, timer_done, pat_hit}`) |
| `0x9C` | `SCRAMBLE_CFG`: `[6:0]=whiten_poly` (programmable 7-bit Galois LFSR tap mask; reset default `7'h44` = BLE `x^7+x^4+1`) |
| `0x9D` | `PAT_VAL_LO`: `pat_val[15:0]` (1..4-byte RX sliding-window pattern match value; `[7:0]` = latest byte) |
| `0x9E` | `PAT_VAL_HI`: `pat_val[31:16]` |
| `0x9F` | `PAT_MASK_LO`: `pat_mask[15:0]` (`1`=must match, `0`=wildcard) |
| `0xA0` | `PAT_MASK_HI`: `pat_mask[31:16]` |
| `0xA1` | `PAT_CTRL`: `[0]=pat_en`, `[2:1]=pat_len_m1` (`0..3` -> `1..4B`), `[3]=pat_clr` (strobe), `[4]=pat_irq_en`, `[5]=pat_trig_en` (trace `trig_mode=7`) |
| `0xA2` | `TIMER_LOAD_LO`: `timer_reload[15:0]` (60 MHz ticks, `16.67 ns`/tick) |
| `0xA3` | `TIMER_LOAD_HI_CTRL`: `[7:0]=timer_reload[23:16]`, `[8]=timer_en`, `[9]=timer_start` (strobe), `[10]=timer_auto_reload`, `[11]=timer_rst_on_act` (watchdog on `rx_push \| tx_byte_done`), `[12]=timer_clr` (strobe), `[13]=timer_irq_en`, `[14]=timer_trig_en` (trace `trig_mode=7`) |
| `0xFF` | NOP: safely peeks the active `read_mode` word on `HOST_MISO` |

### Instruction Set (16-bit)

`[15:13] opcode | [12:10] delay (0..7) | [9] side_en | [8] side_val | [7:0] operand`

- `JMP` (`000`): unconditional, `X--`, `!PIN`, or `PIN` jump to `{jmp_page, operand[5:0]}`
- `WAIT` (`001`): `WAIT pol, idx` (pin match) or `WAIT SE0` / `WAIT !SE0` (`operand[6]=1`: `{pin[in^1], pin[in]} == 2'b00`; Engine 0 only, `aux_engine` supports `WAIT pol, idx`)
- `IN [N]` (`010`): shift `N` (`0`/`1`->1, `2..31`) decoded/unstuffed bits into `ISR`
- `OUT [PINS|PINDIRS,] [N]` (`011`): shift `N` (`0`/`1`->1, `2..31`) payload bits out
- `PUSH` / `PULL` (`100`): Engine 0 FIFO transfer (`BLOCK` / `NOBLOCK`)
- `SET` (`101`): write 5-bit immediate to `X`, `Y`, `uio_out[4:0]`, `uio_oe[4:0]`, `PAGE` (`0..15`), or `CRC`
- `JMPY` (`110`): extended branch (`00`=`JMP Y--`, `01`=`JMP !SE0`, `10`=`JMP SE0`) — `aux_engine` implements `JMP Y--`
- `NOP` / `IRQ` (`111`): `operand=0` is `NOP`; `operand[7]=1` clears `irq_sw`; otherwise sets `irq_sw`

## How to test

1. Assemble a protocol program (supports `.org <addr>`, page-aware labels, `WAIT SE0`, `JMP Y--`): `python tools/asm.py programs/spi.asm -o programs/spi.hex`
2. Run cocotb **60 MHz** testbench (also used for CI `gl_test`, external pins/SPI only): `cd test && make`
3. Run all **13** standalone testbenches (`spi`, `uart`, `i2c`, `fifo_sync`, `coder_crc`, `v04`, `usb_eth`, `ble_eth64`, `sram2k`, `v08_proto`, `v09_trace_dbg`, `gen`, `v12_pat_tmr`) in Icarus Verilog or Vivado `xsim` (see `test/README.md`).
4. Run the RP2350 host driver self-test: `python host/proto_host.py --self-test`

### External Hardware Notes & Limitations

- On ASIC silicon, SRAM contents are uninitialized at reset; always load instructions via SPI while `en=0` and `eng1_en=0`.
- **BLE 1M** is digital link-layer only (requires an external 2.4 GHz GFSK RF front-end for wireless transmission).
- **USB LS (1.5 Mbps)** requires an external 1.5 kΩ pull-up and series resistors; **10BASE-T Ethernet** requires an external differential transceiver/magnetics Pmod.
- All 4 jobs (`gds`, `precheck` 10/10, `gl_test` @ 60 MHz, `viewer`) verified green for **v1.2** (`+0.2441 ns` slow setup slack, `8.63 mW` typ, `0.233/0.312 mV` IR drop, `0` DRC / LVS / antenna).

### AI-Assisted Development Disclosure

Parts of the RTL verification testbenches, Python tooling (`host/proto_host.py`), and documentation updates were drafted with AI assistance (Antigravity / Gemini) and verified locally against Verilator 5.055, Yosys 0.72, Icarus Verilog 14.0, cocotb 2.1.0, and Vivado `xsim` 2026.1.
