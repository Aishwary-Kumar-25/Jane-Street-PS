![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L)

A general-purpose, reprogrammable protocol emulator ASIC designed for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on Tiny Tapeout (`8x4` tiles, IHP 130 nm CMOS5L).

- [Project Datasheet / Architecture Details](docs/info.md)
- [Simulation & Testbench Instructions](test/README.md)

## Repository Layout

- `src/project.v` — Tiny Tapeout top-level wrapper
- `src/host_spi_loader.v` — Synchronized 24-bit SPI Mode 0 host loader
- `src/proto_engine.v` — 16-bit PIO-inspired programmable protocol engine
- `tools/asm.py` — Two-pass Python assembler for the 16-bit ISA
- `programs/` — Example microcode (`spi.asm`, `uart.asm`, `i2c.asm`) and assembled `.hex` files
- `test/` — cocotb testbench (`test.py`) and standalone SPI/UART/I2C self-checking testbenches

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
