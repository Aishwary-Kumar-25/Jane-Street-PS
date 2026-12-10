# SPDX-FileCopyrightText: © 2026 Electronics Club IITK
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def spi_send_24(dut, cmd, data):
    """Send one 24-bit SPI Mode 0 frame {cmd[7:0], data[15:0]} to host_spi_loader."""
    frame = ((cmd & 0xFF) << 16) | (data & 0xFFFF)

    # Assert CS_N = 0 (ui_in[0]=0, SCLK=0, MOSI=0)
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 4)

    for bit_idx in range(23, -1, -1):
        mosi = (frame >> bit_idx) & 1
        # SCLK = 0, drive MOSI
        dut.ui_in.value = (mosi << 2)
        await ClockCycles(dut.clk, 4)
        # SCLK = 1 (rising edge)
        dut.ui_in.value = (mosi << 2) | 0x02
        await ClockCycles(dut.clk, 4)

    # SCLK = 0, then deassert CS_N = 1
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 4)
    dut.ui_in.value = 0x01
    await ClockCycles(dut.clk, 4)


@cocotb.test()
async def test_spi_via_host_loader(dut):
    dut._log.info("Start Protocol Emulator Host-Loader + SPI Test")

    # 50 MHz clock (20 ns period)
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset (CS_N idle HIGH on ui_in[0])
    dut.ena.value = 1
    dut.ui_in.value = 0x01
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # Compiled programs/spi.asm microcode
    spi_prog = [
        0xA067,  # SET PINDIRS, 0b00111
        0xA044,  # SET PINS,    0b00100 (CS_N=1)
        0xA040,  # SET PINS,    0b00000 (CS_N=0)
        0xA007,  # SET X,       7
        0x6200,  # OUT          side 0
        0x4300,  # IN           side 1
        0x0244,  # JMP X--, 4   side 0
        0xA044,  # SET PINS,    0b00100 (CS_N=1)
        0x0008,  # JMP 8        (halt)
    ]

    # 1. Load instructions via Host SPI Loader
    for addr, word in enumerate(spi_prog):
        await spi_send_24(dut, addr, word)

    # 2. Configure CLK_DIV = 0 and load TX_DATA = 0xA5
    await spi_send_24(dut, 0x81, 0x0000)
    await spi_send_24(dut, 0x82, 0x00A5)

        # 3. Start monitoring uio_out BEFORE enabling the engine
    captured = 0
    bits_seen = 0

    async def monitor_spi():
        nonlocal captured, bits_seen
        prev_sck = 0
        for _ in range(350):
            await ClockCycles(dut.clk, 1)
            uio = int(dut.uio_out.value)
            sck = uio & 1
            mosi = (uio >> 1) & 1
            cs_n = (uio >> 2) & 1

            if cs_n == 0 and prev_sck == 0 and sck == 1:
                captured = ((captured << 1) | mosi) & 0xFF
                bits_seen += 1
            prev_sck = sck

    mon_task = cocotb.start_soon(monitor_spi())

    # 4. Enable engine: en=1, out_pin=1, in_pin=3, jmp_pin=3 -> 0x06C9
    await spi_send_24(dut, 0x80, 0x06C9)
    await mon_task

    dut._log.info(f"Captured {bits_seen} bits over SPI MOSI: 0x{captured:02X}")
    assert bits_seen == 8, f"Expected 8 SCK edges, saw {bits_seen}"
    assert captured == 0xA5, f"Expected 0xA5 on MOSI, got 0x{captured:02X}"

