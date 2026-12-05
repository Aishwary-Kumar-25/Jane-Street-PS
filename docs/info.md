## How it works

This project is a general-purpose, programmable protocol emulator ASIC built around a 16-bit micro-architecture inspired by the RP2040 PIO. It supports cycle-accurate pin control, side-set clock toggling, and bidirectional I/O for emulating protocols such as SPI, UART, and I2C in firmware.

## How to test

Load a compiled microcode program into the instruction memory via the host SPI interface, configure the output shift register, and enable the engine. Verify the protocol waveforms on the `uio` pins using a logic analyzer or the included simulation testbenches.
