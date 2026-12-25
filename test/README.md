# Testbenches

This directory contains:

1. **`test.py` + `tb.v`** — Tiny Tapeout cocotb testbench (runs in RTL and gate-level simulation in CI).
2. **`tb_spi_xsim.sv`, `tb_uart_xsim.sv`, `tb_i2c_xsim.sv`** — Standalone self-checking SystemVerilog testbenches for SPI Mode 0 (TX + RX + safe `0xFF` readback), UART TX (8N1, ~115.74 kbaud at 50 MHz with `clk_div=53`), and I2C master write (open-drain START/data/ACK/STOP). They run in both **Icarus Verilog** (used by `.github/workflows/test.yaml`) and **Vivado `xsim`**.

## Running cocotb (Icarus Verilog)

```sh
make -B
```

To run gate-level simulation after hardening, copy `../runs/wokwi/results/final/verilog/gl/<top_module>.v` to `gate_level_netlist.v` and run:

```sh
make -B GATES=yes
```

To view waveforms:

```sh
gtkwave tb.fst tb.gtkw
# or
surfer tb.fst
```

## Running the protocol regression testbenches

### With Icarus Verilog

```sh
for protocol in spi uart i2c; do
  tb="tb_${protocol}_xsim"
  iverilog -g2012 -s "$tb" -o "/tmp/${tb}.vvp" \
    ../src/project.v ../src/host_spi_loader.v ../src/proto_engine.v "${tb}.sv"
  vvp "/tmp/${tb}.vvp"
done
```

### With Vivado Simulator (`xsim`)

From a Vivado Command Prompt in `test\`:

```bat
xvlog -sv ..\src\project.v ..\src\host_spi_loader.v ..\src\proto_engine.v tb_spi_xsim.sv tb_uart_xsim.sv tb_i2c_xsim.sv
xelab work.tb_spi_xsim -s tb_spi_xsim
xsim tb_spi_xsim -runall
xelab work.tb_uart_xsim -s tb_uart_xsim
xsim tb_uart_xsim -runall
xelab work.tb_i2c_xsim -s tb_i2c_xsim
xsim tb_i2c_xsim -runall
```

Note: The standalone `tb_*_xsim.sv` testbenches inspect internal registers via hierarchical references, so they are for RTL simulation only (not gate-level netlists).
