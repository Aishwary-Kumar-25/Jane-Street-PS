## How it works

This project is a general-purpose, programmable protocol emulator ASIC targeting IHP 130 nm CMOS5L on Tiny Tapeout (`8x4` tiles, 50 MHz nominal clock). It is built around a 16-bit PIO-inspired execution engine (`proto_engine`) paired with a synchronized SPI Mode 0 host loader (`host_spi_loader`).

### Architecture (v0.1)

- **`host_spi_loader`**: Receives 24-bit SPI Mode 0 frames (`{cmd[7:0], data[15:0]}`) from the host MCU (e.g., RP2350) through 2-FF/3-FF synchronizers. Loads instruction memory, configures control/divider registers, writes `tx_data` into the OSR, and clocks out `rx_data` (ISR) on `uo[0]`.
- **`proto_engine`**: Executes a 64 x 16-bit instruction memory with a 16-bit clock divider, 3-bit per-instruction delay counter (`[0..7]`), 1-bit side-set on `uio[0]`, 8-bit scratch registers (`X`, `Y`), and 8-bit shift registers (`OSR`, `ISR`).

### Pinout

| Pin | Direction | Function |
| --- | --- | --- |
| `ui[0]` | Input | `HOST_CS_N` (active low) |
| `ui[1]` | Input | `HOST_SCLK` (SPI Mode 0) |
| `ui[2]` | Input | `HOST_MOSI` |
| `uo[0]` | Output | `HOST_MISO` (clocks out `rx_data` MSB-first) |
| `uio[7:0]` | Bidir | Protocol I/O bus (e.g., `uio[0]=SCK/SCL`, `uio[1]=MOSI/TX/SDA`, `uio[2]=CS_N`, `uio[3]=MISO/RX`) |

Unused pins (`ui[7:3]`, `uo[7:1]`) are reserved for future upgrades (IRQs, extra channels, FIFOs).

### Host SPI Command Map (24-bit frames: `{cmd[7:0], data[15:0]}`)

| `cmd` | Action |
| --- | --- |
| `0x00`..`0x3F` | Write `data[15:0]` to instruction memory address `cmd[5:0]` |
| `0x80` | `CTRL`: `[0]=en`, `[1]=shift_lsb`, `[2]=side_pindirs`, `[5:3]=out_pin_sel`, `[8:6]=in_pin_sel`, `[11:9]=jmp_pin_sel` |
| `0x81` | `CLK_DIV`: 16-bit divider (1 engine tick every `clk_div + 1` system clocks) |
| `0x82` | `TX_DATA`: load `data[7:0]` into `OSR` |
| `0xFF` (or other unmapped) | NOP: safely clocks out `rx_data` on `HOST_MISO` without modifying state |

### Instruction Set (16-bit)

`[15:13] opcode | [12:10] delay (0..7) | [9] side_en | [8] side_val | [7:0] operand`

- `JMP` (`000`): unconditional, `X--`, `!PIN`, or `PIN` jump to 6-bit target (`0..63`)
- `WAIT` (`001`): stall until `uio_in[idx] == pol`
- `IN` (`010`): shift 1 bit from `uio_in[in_pin_sel]` into `ISR`
- `OUT` (`011`): shift 1 bit from `OSR` to `uio_out[out_pin_sel]` (or open-drain `uio_oe[out_pin_sel]` with `PINDIRS`)
- `SET` (`101`): write 5-bit immediate to `X`, `Y`, `uio_out[4:0]`, or `uio_oe[4:0]`
- `NOP`/`IRQ` (`111`): no-op / reserved (`HOST_IRQ` not yet connected)

Opcodes `100` (`FIFO`) and `110` (`MOV`) are reserved and not yet implemented.

## How to test

1. Assemble a protocol program:
   ```sh
   python tools/asm.py programs/spi.asm -o programs/spi.hex
   ```
2. Run the cocotb testbench (Icarus Verilog):
   ```sh
   cd test && make
   ```
3. Run the standalone SPI, UART, and I2C regression testbenches using Icarus Verilog or Vivado `xsim` (see `test/README.md`).

Note: On ASIC silicon, instruction memory flip-flops are uninitialized at reset; always load the program via SPI while `en=0` before enabling the engine.
