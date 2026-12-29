# Testbenches

This directory contains:

1. **`test.py` + `tb.v`** — Tiny Tapeout cocotb **60 MHz** testbench (external pins/SPI only; runs in both RTL and CI gate-level simulation `gl_test`). Covers SPI Mode 0 (`0xA5`), `sram_tx` 12-bit count (`read_mode=110`), IEEE 802.3 CRC-32 (`0xCBF43926`) via `host_step`, internal loopback `e1->e0` (`0x9A`) byte transfer (`0xC3`) + sync-word lock (`0xA5`, `read_mode=011`), single-step (`dbg_halt`/`dbg_step`) + telemetry (`0x9B`), and 60 MHz `sram_trace` capture/readback (`0x98..0x99`).
2. **13 standalone self-checking SystemVerilog testbenches** (RTL-only, hierarchical checks): `tb_spi_xsim.sv`, `tb_uart_xsim.sv`, `tb_i2c_xsim.sv`, `tb_fifo_sync_xsim.sv`, `tb_coder_crc_xsim.sv`, `tb_v04_xsim.sv`, `tb_usb_eth_xsim.sv`, `tb_ble_eth64_xsim.sv`, `tb_sram2k_xsim.sv`, `tb_v08_proto_xsim.sv` (CAN 2.0 bidir stuffing + CRC-15, USB `SE0`, 3-sample glitch filter, `JMP Y--` in both engines), `tb_v09_trace_dbg_xsim.sv` (512x16 60 MHz trace buffer triggers, internal loopback crossbar `e1->e0`/`e0->e1`, single-step & all 8 telemetry muxes), `tb_gen_xsim.sv` (generalized 7-bit LFSR poly `0x9C`, 2-pin state match `0x97[10:9]`, `rx_sync_seed_stuff` `0x95[8]`, and `arb_lost` `0x97[11]`), and `tb_v12_pat_tmr_xsim.sv` (1..4B masked RX pattern matcher `0x9D..0xA1`, 24-bit protocol timer/watchdog `0xA2..0xA3`, `trig_mode=7` trace trigger, `dbg_ext_sel`).

## Running cocotb (Icarus Verilog)

```sh
make -B
```

To run gate-level simulation after hardening, copy the generated gate-level netlist (`../runs/wokwi/final/nl/<top_module>.nl.v`, handled automatically in CI by `gl_test`) to `gate_level_netlist.v` and run:

```sh
make -B GATES=yes
```

## Running the protocol regression testbenches

### With Icarus Verilog

```sh
for protocol in spi uart i2c fifo_sync coder_crc v04 usb_eth ble_eth64 sram2k v08_proto v09_trace_dbg gen v12_pat_tmr; do
  tb="tb_${protocol}_xsim"
  iverilog -g2012 -DFUNCTIONAL -DSIM -s "$tb" -o "/tmp/${tb}.vvp" \
    sram_model/RM_IHPSG13_1P_1024x16_c2_bm_bist.v \
    sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
    sram_model/RM_IHPSG13_1P_512x32_c2_bm_bist.v \
    sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
    ../src/project.v ../src/sram_bb.v ../src/host_spi_loader.v ../src/crc_engine.v \
    ../src/sram_fifo_2k.v ../src/trace_buffer.v ../src/pattern_timer.v ../src/proto_engine.v ../src/aux_engine.v "${tb}.sv"
  vvp "/tmp/${tb}.vvp"
done
```

### With Vivado Simulator (`xsim`)

From a Vivado Command Prompt in `test\`:

```bat
xvlog -sv -d FUNCTIONAL -d SIM sram_model\RM_IHPSG13_1P_1024x16_c2_bm_bist.v sram_model\RM_IHPSG13_1P_512x16_c2_bm_bist.v sram_model\RM_IHPSG13_1P_512x32_c2_bm_bist.v sram_model\RM_IHPSG13_1P_core_behavioral_bm_bist.v ..\src\project.v ..\src\sram_bb.v ..\src\host_spi_loader.v ..\src\crc_engine.v ..\src\sram_fifo_2k.v ..\src\trace_buffer.v ..\src\pattern_timer.v ..\src\proto_engine.v ..\src\aux_engine.v tb_spi_xsim.sv tb_uart_xsim.sv tb_i2c_xsim.sv tb_fifo_sync_xsim.sv tb_coder_crc_xsim.sv tb_v04_xsim.sv tb_usb_eth_xsim.sv tb_ble_eth64_xsim.sv tb_sram2k_xsim.sv tb_v08_proto_xsim.sv tb_v09_trace_dbg_xsim.sv tb_gen_xsim.sv tb_v12_pat_tmr_xsim.sv
```

Then `xelab` + `xsim <snap> -runall` each testbench, scanning stdout for `Fatal:`/`ERROR:`/`FAIL` (Vivado `xsim` can return exit code `0` even on `$fatal`).
