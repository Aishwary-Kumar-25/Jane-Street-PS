![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L)

A general-purpose, reprogrammable protocol emulator ASIC (**v1.2**, 60 MHz nominal, `7 KB` hard SRAM) designed for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on Tiny Tapeout (`8x4` tiles, IHP 130 nm CMOS5L).

- [Project Datasheet / Architecture Details](docs/info.md)
- [RP2350 Host Driver](host/README.md)
- [Simulation & Testbench Instructions](test/README.md)

## Repository Layout

- `src/project.v` — Tiny Tapeout top-level wrapper, 4 IHP SRAM macros (`sram_imem` `1024x16`, `sram_tx`/`sram_rx` `2 x 512x32`, `sram_trace` `512x16`), internal loopback crossbar (`0x9A`), telemetry/single-step debug (`0x9B`)
- `src/sram_bb.v` — Blackbox declarations for `RM_IHPSG13_1P_{1024x16,512x16,512x32}_c2_bm_bist` (synthesis/lint)
- `src/host_spi_loader.v` — Synchronized 24-bit SPI Mode 0 host loader (`0x00..0x7F`, `0x80..0x9C`, `0xFF`)
- `src/crc_engine.v` — Configurable 1..32-bit serial CRC/LFSR engine (USB CRC-5/16, Ethernet CRC-32, BLE CRC-24, CAN CRC-15, SMBus CRC-8; custom 32-bit seed)
- `src/sram_fifo_2k.v` — 2048 x 8-bit (`2 KB`) SRAM-backed FWFT synchronous FIFO with 32-bit head cache & prefetch (holds full 1,518B max Ethernet MTU frame)
- `src/trace_buffer.v` — On-chip 512 x 16-bit (`1 KB`) 60 MHz logic analyzer with 8 trigger modes (incl. `trig_mode=7` ext pattern/timer)
- `src/pattern_timer.v` — 1..4-byte masked sliding-window RX pattern matcher (`0x9D..0xA1`) & 24-bit programmable protocol timer / watchdog (`0xA2..0xA3`)
- `src/proto_engine.v` — Engine 0: 10-bit PC, bit-count `OUT`/`IN`, auto-push/pull, 2-FF sync + 3-sample glitch filter, edge resync, NRZI/Manchester, USB/HDLC 1s-stuffing & CAN 2.0 bidir 0/1 stuffing, generic 2-pin state match (default USB `SE0`), `arb_lost` contention detect, `JMP Y--`, gapless auto-CRC, programmable 7-bit LFSR scrambler (`0x9C`, default `7'h44`) & 1..32-bit RX sync-word correlator (optional stuff-counter seed)
- `src/aux_engine.v` — Engine 1: compact concurrent protocol engine sharing `sram_imem` (`JMP Y--` included)
- `librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `src/pdn_cfg.tcl` — Custom CMOS5L SRAM power-stripe extension (from `TinyTapeout/ttihp-cmos5l-sram-example`)
- `librelane_plugin_sram_psm.py`, `odb_sram_psm.py` — GDS-verified SRAM `Metal4` OBS view strictly for `OpenROAD.IRDropReport` on LibreLane 3.1 / OpenROAD 26.4
- `host/proto_host.py`, `host/demos.py`, `host/README.md` — MicroPython / CPython RP2350 host driver & 4 ready-to-run demos with `--self-test`
- `tools/asm.py` — Two-pass Python assembler for the 16-bit ISA (up to 1024 instructions, pages `0..15`, `WAIT SE0`, `JMP Y--`)
- `programs/` — Example microcode (`spi.asm`, `uart.asm`, `i2c.asm`, `usb_ls_tx.asm`, `eth_10baset_tx.asm`, `eth_64b_tx.asm`, `ble_adv_tx.asm`) and assembled `.hex` files
- `test/` — Expanded 60 MHz cocotb `gl_test` (`test.py`) and 13 standalone self-checking testbenches

## Architecture

```mermaid
flowchart LR
    HOST["RP2350 Host<br/>(SPI Mode 0 + IRQ)"] <--> SPI["host_spi_loader<br/>0x00..0x7F, 0x80..0xA3"]
    SPI --> IMEM["sram_imem<br/>1024x16 SRAM (2 KB)"]
    SPI --> TX["sram_tx<br/>512x32 SRAM (2 KB)"]
    RX["sram_rx<br/>512x32 SRAM (2 KB)"] --> SPI
    IMEM --> E0["proto_engine (E0)<br/>Coder + Scrambler + Sync + CRC"]
    IMEM --> E1["aux_engine (E1)<br/>Concurrent Engine"]
    TX --> E0
    E0 --> RX
    E0 <--> CRC["crc_engine<br/>1..32-bit CRC/LFSR"]
    E0 <--> XBAR["Loopback Crossbar (0x9A)<br/>+ Pin Ownership Mux"]
    E1 <--> XBAR
    XBAR <--> PINS["uio[7:0]"]
    XBAR --> TRACE["sram_trace<br/>512x16 (1 KB) @ 60 MHz"]
    E0 --> DBG["Single-Step / Telemetry (0x9B)"]
    E1 --> DBG
```

## Quick Start

Assemble an example program:

```sh
python tools/asm.py programs/spi.asm -o programs/spi.hex
python tools/asm.py programs/uart.asm -o programs/uart.hex
python tools/asm.py programs/i2c.asm -o programs/i2c.hex
```

Run tests:

```sh
python host/proto_host.py --self-test
python host/demos.py --self-test
cd test && make clean && make
```

> **v1.1** baseline verified green (`gds`, `precheck` 10/10, `gl_test` @ 60 MHz, `viewer`): **74/74 steps**, `0` DRC / `0` LVS / `0` antennas, **`+1.1083 ns`** slow setup slack (~64.5 MHz est. max), **`+0.0968 ns`** fast hold slack, **`7.81 mW` typ** (`6.24 mW` slow, `−43.4%` vs. v0.6), **`0.183/0.187 mV`** worst IR drop, **`39.1%` total** / `20.4%` stdcell / `18.54%` routing utilization, `680,986 µm` wire length, `1,166` FFs (`12,737` cells excl. fill/tap). **v1.2** adds `pattern_timer.v` (`0x9D..0xA3`); re-confirm `gds.yaml` after pushing. The `fpga` workflow badge shows `no status` because `.github/workflows/fpga.yaml` is set to `branches: none` by default (manual `workflow_dispatch` only).
