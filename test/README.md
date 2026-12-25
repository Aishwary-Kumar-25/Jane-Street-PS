# Testbenches

This directory contains:

1. **`test.py` + `tb.v`** — Tiny Tapeout cocotb testbench (runs in RTL and gate-level simulation in CI).
2. **`tb_spi_xsim.sv`, `tb_uart_xsim.sv`, `tb_i2c_xsim.sv`, `tb_fifo_sync_xsim.sv`, `tb_coder_crc_xsim.sv`, `tb_v04_xsim.sv`, `tb_usb_eth_xsim.sv`** — Standalone self-checking SystemVerilog testbenches covering SPI, UART, I2C, FIFOs/IRQ/2-FF sync/resync, line coding + CRC, v0.4 (256x16 IMEM, `OUT 8`/`IN 8`, auto-push/pull, dual engine), and end-to-end **60 MHz USB Low-Speed (1.5 Mbps)** + **10BASE-T Ethernet (10 Mbps Manchester + concurrent NLP)** packet verification. They run in both **Icarus Verilog** (CI) and **Vivado `xsim`**.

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
for protocol in spi uart i2c fifo_sync coder_crc v04 usb_eth; do
  tb="tb_${protocol}_xsim"
  iverilog -g2012 -DFUNCTIONAL -DSIM -s "$tb" -o "/tmp/${tb}.vvp" \
    sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v \
    sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
    ../src/project.v ../src/sram_bb.v ../src/host_spi_loader.v ../src/crc_engine.v ../src/sync_fifo.v ../src/proto_engine.v ../src/aux_engine.v "${tb}.sv"
  vvp "/tmp/${tb}.vvp"
done
```

### With Vivado Simulator (`xsim`)

From a Vivado Command Prompt in `test\`:

```bat
xvlog -sv -d FUNCTIONAL -d SIM sram_model\RM_IHPSG13_1P_256x16_c2_bm_bist.v sram_model\RM_IHPSG13_1P_core_behavioral_bm_bist.v ..\src\project.v ..\src\sram_bb.v ..\src\host_spi_loader.v ..\src\crc_engine.v ..\src\sync_fifo.v ..\src\proto_engine.v ..\src\aux_engine.v tb_spi_xsim.sv tb_uart_xsim.sv tb_i2c_xsim.sv tb_fifo_sync_xsim.sv tb_coder_crc_xsim.sv tb_v04_xsim.sv tb_usb_eth_xsim.sv
xelab work.tb_spi_xsim -s tb_spi_xsim
xsim tb_spi_xsim -runall
xelab work.tb_uart_xsim -s tb_uart_xsim
xsim tb_uart_xsim -runall
xelab work.tb_i2c_xsim -s tb_i2c_xsim
xsim tb_i2c_xsim -runall
xelab work.tb_fifo_sync_xsim -s tb_fifo_sync_xsim
xsim tb_fifo_sync_xsim -runall
xelab work.tb_coder_crc_xsim -s tb_coder_crc_xsim
xsim tb_coder_crc_xsim -runall
xelab work.tb_v04_xsim -s tb_v04_xsim
xsim tb_v04_xsim -runall
xelab work.tb_usb_eth_xsim -s tb_usb_eth_xsim
xsim tb_usb_eth_xsim -runall
```

Note: The standalone `tb_*_xsim.sv` testbenches inspect internal registers via hierarchical references, so they are for RTL simulation only (not gate-level netlists). Also note that Vivado `xsim` can return process exit code `0` even when `$fatal` fires—always check simulator output for `Fatal:` or `ERROR:`.

The `tb_usb_eth_xsim.sv` bench runs at a **60 MHz simulation clock** (project timing in `info.yaml` / `src/config.json` is still **50 MHz** / 20 ns until 60 MHz closes timing in `gds.yaml`).
