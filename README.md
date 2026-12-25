![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L)

A general-purpose, reprogrammable protocol emulator ASIC designed for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on Tiny Tapeout (`8x4` tiles, IHP 130 nm CMOS5L).

- [Project Datasheet / Architecture Details](docs/info.md)
- [Simulation & Testbench Instructions](test/README.md)

## Repository Layout

- `src/project.v` — Tiny Tapeout top-level wrapper, IHP `256x16` SRAM macro & arbiter
- `src/sram_bb.v` — Blackbox declaration for `RM_IHPSG13_1P_256x16_c2_bm_bist` (synthesis/lint)
- `src/host_spi_loader.v` — Synchronized 24-bit SPI Mode 0 host loader, status/IRQ & config controller
- `src/crc_engine.v` — Configurable 1..32-bit serial CRC/LFSR engine (USB CRC-5/16, Ethernet CRC-32, CAN, SMBus)
- `src/sync_fifo.v` — 16 x 8-bit FWFT synchronous FIFO (TX and RX)
- `src/proto_engine.v` — Engine 0: bit-count `OUT`/`IN`, auto-push/pull, 2-FF sync, edge resync, NRZI/Manchester, bit-stuffer & gapless auto-CRC
- `src/aux_engine.v` — Engine 1: compact concurrent protocol engine sharing the `256x16` SRAM macro
- `librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `src/pdn_cfg.tcl` — Custom CMOS5L SRAM power-stripe extension (from `TinyTapeout/ttihp-cmos5l-sram-example`)
- `tools/asm.py` — Two-pass Python assembler for the 16-bit ISA
- `programs/` — Example microcode (`spi.asm`, `uart.asm`, `i2c.asm`, `usb_ls_tx.asm`, `eth_10baset_tx.asm`) and assembled `.hex` files
- `test/` — cocotb testbench (`test.py`) and 7 standalone self-checking testbenches (incl. 60 MHz sim-only USB LS & 10BASE-T TX)

## Quick Start

Assemble an example program:

```sh
python tools/asm.py programs/spi.asm -o programs/spi.hex
python tools/asm.py programs/uart.asm -o programs/uart.hex
python tools/asm.py programs/i2c.asm -o programs/i2c.hex
```

Run tests with cocotb + Icarus Verilog (see [test/README.md](test/README.md) for Vivado `xsim` commands):

```sh
cd test
make clean && make
```

> Note: The `fpga` workflow badge shows `no status` because `.github/workflows/fpga.yaml` is set to `branches: none` by default in the Tiny Tapeout template (manual `workflow_dispatch` only).
