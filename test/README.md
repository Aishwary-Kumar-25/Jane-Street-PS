# Sample testbench for a Tiny Tapeout project

This is a sample testbench for a Tiny Tapeout project. It uses [cocotb](https://docs.cocotb.org/en/stable/) to drive the DUT and check the outputs.
See below to get started or for more information, check the [website](https://tinytapeout.com/hdl/testing/).

## Setting up

1. Edit [Makefile](Makefile) and modify `PROJECT_SOURCES` to point to your Verilog files.
2. Edit [tb.v](tb.v) and replace `tt_um_example` with your module name.

## How to run

To run the RTL simulation:

```sh
make -B
```

## Running the SPI self-check with Vivado

The `tb_spi_xsim.sv` testbench is a standalone, self-checking test that can be run with Vivado Simulator. From a Vivado Command Prompt, run:

```bat
cd test
xvlog -sv ..\src\project.v ..\src\host_spi_loader.v ..\src\proto_engine.v tb_spi_xsim.sv
xelab -debug typical work.tb_spi_xsim -s tb_spi_xsim
xsim tb_spi_xsim -runall
```

The test checks host-SPI instruction writes (including address `0x3F`), control and clock-divider configuration, transmission of `0xA5`, and reception of a known byte (`0x96`) through the engine and back to the host. A passing run prints a `PASS` message with both byte values.

## Running the UART self-check with Vivado

From a Vivado Command Prompt, run:

```bat
cd test
xvlog -sv ..\src\project.v ..\src\host_spi_loader.v ..\src\proto_engine.v tb_uart_xsim.sv
xelab -debug typical work.tb_uart_xsim -s tb_uart_xsim
xsim tb_uart_xsim -runall
```

The test transmits `0x65` and checks the start bit, LSB-first data, stop bit, and exact 8-engine-tick bit intervals. With a 50 MHz input clock and divider 53, it runs at approximately 115.74 kbaud (close to the standard 115200 baud). A passing run prints `PASS: UART transmitted 0x65 LSB-first at ~115.74 kbaud`.

## Running the I2C self-check with Vivado

From a Vivado Command Prompt, run:

```bat
cd test
xvlog -sv ..\src\project.v ..\src\host_spi_loader.v ..\src\proto_engine.v tb_i2c_xsim.sv
xelab -debug typical work.tb_i2c_xsim -s tb_i2c_xsim
xsim tb_i2c_xsim -runall
```

The test models open-drain SCL/SDA lines with pull-ups and a slave ACK. It checks the transmitted byte, eight data clocks, ACK, START/STOP conditions, and that both bus lines are released after STOP. A passing run prints a `PASS` message with the transmitted byte.

To run gatelevel simulation, first harden your project and copy `../runs/wokwi/results/final/verilog/gl/{your_module_name}.v` to `gate_level_netlist.v`.

Then run:

```sh
make -B GATES=yes
```

If you wish to save the waveform in VCD format instead of FST format, edit tb.v to use `$dumpfile("tb.vcd");` and then run:

```sh
make -B FST=
```

This will generate `tb.vcd` instead of `tb.fst`.

## How to view the waveform file

Using GTKWave

```sh
gtkwave tb.fst tb.gtkw
```

Using Surfer

```sh
surfer tb.fst
```
