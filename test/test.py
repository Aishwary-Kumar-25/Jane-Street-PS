# SPDX-FileCopyrightText: © 2026 Electronics Club IITK
# SPDX-License-Identifier: Apache-2.0
#
# Gate-level & RTL cocotb tests @ 60 MHz (16.666 ns period).
# Strictly external-pin / SPI only (zero hierarchical references) so CI gl_test
# runs cleanly against both RTL and the post-PnR gate-level netlist.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def spi_xfer_24(dut, cmd, data, half_cycles=4):
    """Send one 24-bit SPI Mode 0 frame {cmd[7:0], data[15:0]} and return (d, s, c)."""
    frame = ((cmd & 0xFF) << 16) | (data & 0xFFFF)
    rx = 0

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, half_cycles)

    for bit_idx in range(23, -1, -1):
        mosi = (frame >> bit_idx) & 1
        dut.ui_in.value = mosi << 2
        await ClockCycles(dut.clk, half_cycles)
        dut.ui_in.value = (mosi << 2) | 0x02
        await ClockCycles(dut.clk, half_cycles)
        rx = ((rx << 1) | (int(dut.uo_out.value) & 1)) & 0xFFFFFF

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, half_cycles)
    dut.ui_in.value = 0x01
    await ClockCycles(dut.clk, half_cycles)
    return (rx >> 16) & 0xFF, (rx >> 8) & 0xFF, rx & 0xFF


async def spi_send_24(dut, cmd, data, half_cycles=4):
    await spi_xfer_24(dut, cmd, data, half_cycles=half_cycles)


async def reset_dut(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0x01
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)


@cocotb.test()
async def test_spi_via_host_loader(dut):
    """Original SPI Mode 0 smoke test @ 60 MHz: verifies 0xA5 shifted out on uio_out[1]."""
    dut._log.info("Start Protocol Emulator Host-Loader + SPI Test @ 60 MHz")
    clock = Clock(dut.clk, 16666, unit="ps")
    cocotb.start_soon(clock.start())
    await reset_dut(dut)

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

    for addr, word in enumerate(spi_prog):
        await spi_send_24(dut, addr, word)

    await spi_send_24(dut, 0x81, 0x0000)
    await spi_send_24(dut, 0x82, 0x00A5)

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
    await spi_send_24(dut, 0x80, 0x06C9)  # en=1, out_pin=1, in_pin=3, jmp_pin=3
    await mon_task

    dut._log.info(f"Captured {bits_seen} bits over SPI MOSI: 0x{captured:02X}")
    assert bits_seen == 8, f"Expected 8 SCK edges, saw {bits_seen}"
    assert captured == 0xA5, f"Expected 0xA5 on MOSI, got 0x{captured:02X}"


@cocotb.test()
async def test_gl_sram_crc_loopback_trace(dut):
    """v1.0 external-pin gate-level suite @ 60 MHz:
    1) sram_tx 12-bit count (read_mode=110)
    2) CRC-32 check value 0xCBF43926 via host_step
    3) Internal loopback (0x9A) e1->e0 byte transfer + rx_sync_locked (0x93..0x95)
    4) 60 MHz sram_trace capture/readback (0x98..0x99, read_mode=111)
    5) Single-step halt/step & telemetry mux readback (0x9B)
    """
    clock = Clock(dut.clk, 16666, unit="ps")
    cocotb.start_soon(clock.start())
    await reset_dut(dut)
    hc = 3  # 3 clk cycles per half-SCLK (10 MHz SPI @ 60 MHz sysclk, >2-FF sync margin)

    # 1) sram_tx push + 12-bit count readback (read_mode=110 -> 0x3000)
    for b in (0xDE, 0xAD, 0xBE, 0xEF):
        await spi_send_24(dut, 0x83, b, half_cycles=hc)
    await spi_send_24(dut, 0x8A, 0x3000, half_cycles=hc)
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    tx_cnt = ((d << 8) | s) & 0x0FFF
    assert tx_cnt == 4, f"Expected sram_tx count 4, got {tx_cnt}"
    await spi_send_24(dut, 0x84, 0x0001, half_cycles=hc)  # clear TX FIFO

    # 2) IEEE 802.3 CRC-32 ("123456789" -> 0xCBF43926) via host_step
    await spi_send_24(dut, 0x88, 0x8320, half_cycles=hc)
    await spi_send_24(dut, 0x89, 0xEDB8, half_cycles=hc)
    base_crc_cfg = 0x007F  # width_m1=31, lsb_first=1, crc_en=1
    await spi_send_24(dut, 0x8A, base_crc_cfg, half_cycles=hc)  # set width_m1=31 BEFORE init_strobe!
    await spi_send_24(dut, 0x87, 0x7000, half_cycles=hc)  # init_strobe|init_ones|xorout
    await spi_send_24(dut, 0x87, 0x6000, half_cycles=hc)  # release init_strobe
    for ch in b"123456789":
        for bit_i in range(8):
            bit_v = (ch >> bit_i) & 1
            await spi_send_24(dut, 0x8A, base_crc_cfg | 0x0080 | (bit_v << 8), half_cycles=hc)
    await spi_send_24(dut, 0x8A, 0x0800 | base_crc_cfg, half_cycles=hc)  # read_mode=001
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    crc_lo = (d << 8) | s
    await spi_send_24(dut, 0x8A, 0x1000 | base_crc_cfg, half_cycles=hc)  # read_mode=010
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    crc_hi = (d << 8) | s
    crc_val = (crc_hi << 16) | crc_lo
    assert crc_val == 0xCBF43926, f"Expected CRC-32 0xCBF43926, got 0x{crc_val:08X}"

    # 3) Internal loopback e1->e0 (0x9A) transferring 0xC3 with zero external wires
    await spi_send_24(dut, 0x96, 0x0000, half_cycles=hc)
    for addr, word in enumerate([0x2084, 0x4008, 0x8000, 0x0003]):  # WAIT 1,4; IN 8; PUSH; JMP 3
        await spi_send_24(dut, addr, word, half_cycles=hc)
    await spi_send_24(dut, 0x96, 0x0001, half_cycles=hc)  # bank 1 -> 0x80
    for addr, word in enumerate([0xA070, 0xA050, 0x6008, 0x0003]):  # PINDIRS 0x10; PINS 0x10; OUT 8; JMP 3
        await spi_send_24(dut, addr, word, half_cycles=hc)
    await spi_send_24(dut, 0x96, 0x0000, half_cycles=hc)
    await spi_send_24(dut, 0x9A, 0x0084, half_cycles=hc)  # loop_e1_to_e0=1, mask=0x10
    await spi_send_24(dut, 0x81, 0x0007, half_cycles=hc)  # E0 clk_div=7
    await spi_send_24(dut, 0x8D, 0x0007, half_cycles=hc)  # E1 clk_div=7
    await spi_send_24(dut, 0x8C, 0x2004, half_cycles=hc)  # E1 reset=1, out_pin_sel=4
    await spi_send_24(dut, 0x8B, 0x8000, half_cycles=hc)  # E1 start_pc=0x80
    await spi_send_24(dut, 0x8C, 0x0004, half_cycles=hc)  # release E1 reset
    await spi_send_24(dut, 0x8E, 0xC310, half_cycles=hc)  # load E1 tx=0xC3 AFTER reset
    await spi_send_24(dut, 0x9B, 0x0004, half_cycles=hc)  # clear telemetry counters
    await spi_send_24(dut, 0x80, 0x1101, half_cycles=hc)  # E0 sync_bypass=1, in_pin_sel=4, en=1
    await spi_send_24(dut, 0x8B, 0x8040, half_cycles=hc)  # E1 en=1
    await ClockCycles(dut.clk, 160)

    await spi_send_24(dut, 0x8A, 0x2800, half_cycles=hc)  # read_mode=101 (rx_fifo_count)
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    rx_cnt = ((d << 8) | s) & 0x0FFF
    assert rx_cnt == 1, f"Expected sram_rx count 1 after loopback, got {rx_cnt}"
    await spi_send_24(dut, 0x8A, 0x0000, half_cycles=hc)  # read_mode=000
    rx_byte, _, _ = await spi_xfer_24(dut, 0x86, 0x0000, half_cycles=hc)
    assert rx_byte == 0xC3, f"Expected loopback byte 0xC3, got 0x{rx_byte:02X}"

    # 3b) Sync-word lock check (read_mode=011) via 8-bit sync word 0xA5 on loopback
    await reset_dut(dut)
    await spi_send_24(dut, 0x96, 0x0000, half_cycles=hc)
    await spi_send_24(dut, 0x00, 0x2084, half_cycles=hc)  # WAIT 1, 4 (start bit)
    await spi_send_24(dut, 0x01, 0x4008, half_cycles=hc)  # IN 8
    await spi_send_24(dut, 0x02, 0x0002, half_cycles=hc)  # JMP 2
    await spi_send_24(dut, 0x96, 0x0001, half_cycles=hc)
    for addr, word in enumerate([0xA070, 0xA050, 0x6008, 0x0003]):
        await spi_send_24(dut, addr, word, half_cycles=hc)
    await spi_send_24(dut, 0x96, 0x0000, half_cycles=hc)
    await spi_send_24(dut, 0x9A, 0x0084, half_cycles=hc)  # loop_e1_to_e0=1, mask=0x10
    await spi_send_24(dut, 0x81, 0x0007, half_cycles=hc)  # E0 clk_div=7
    await spi_send_24(dut, 0x8D, 0x0007, half_cycles=hc)  # E1 clk_div=7
    await spi_send_24(dut, 0x93, 0x00A5, half_cycles=hc)  # 8-bit sync word 0xA5
    await spi_send_24(dut, 0x95, 0x0067, half_cycles=hc)  # len_m1=7, en=1, reset=1
    await spi_send_24(dut, 0x95, 0x0027, half_cycles=hc)  # release reset
    await spi_send_24(dut, 0x8C, 0x2004, half_cycles=hc)
    await spi_send_24(dut, 0x8B, 0x8000, half_cycles=hc)
    await spi_send_24(dut, 0x8C, 0x0004, half_cycles=hc)
    await spi_send_24(dut, 0x8E, 0xA510, half_cycles=hc)
    await spi_send_24(dut, 0x80, 0x1101, half_cycles=hc)  # enable E0 (hunting 0xA5)
    await spi_send_24(dut, 0x8B, 0x8040, half_cycles=hc)  # enable E1 (sends 0xA5)
    await ClockCycles(dut.clk, 160)
    await spi_send_24(dut, 0x8A, 0x1800, half_cycles=hc)  # read_mode=011
    d, _, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    assert (d & 0x02) == 0x02, f"Expected rx_sync_locked=1 on 0xA5 loopback, flags=0x{d:02X}"

    # Reset cleanly before trace + single-step test
    await reset_dut(dut)

    # 4) 60 MHz sram_trace capture (immediate trigger) + readback (read_mode=111, bit6=0)
    await spi_send_24(dut, 0x96, 0x0000, half_cycles=hc)
    for addr, word in enumerate([0xA012, 0xA02B, 0xA041, 0xA040, 0x0002]):  # SET X,0x12; SET Y,0x0B; toggle
        await spi_send_24(dut, addr, word, half_cycles=hc)
    await spi_send_24(dut, 0x81, 0x0000, half_cycles=hc)
    await spi_send_24(dut, 0x9B, 0x0042, half_cycles=hc)  # dbg_halt=1, read_dbg_not_trace=1
    await spi_send_24(dut, 0x80, 0x0001, half_cycles=hc)  # en=1 while halted -> PC stays 0
    await ClockCycles(dut.clk, 12)

    # 5) Single-step 2 instructions & verify mux 0 (e0_pc=2) and mux 2 ({X,Y}=0x120B)
    for _ in range(2):
        await spi_send_24(dut, 0x9B, 0x0043, half_cycles=hc)  # dbg_step=1, dbg_halt=1
        await ClockCycles(dut.clk, 4)
    await spi_send_24(dut, 0x8A, 0x3800, half_cycles=hc)  # read_mode=111
    await spi_send_24(dut, 0x9B, 0x0042, half_cycles=hc)  # mux 0 (e0_pc)
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    assert ((d << 8) | s) == 2, f"Expected single-step e0_pc=2, got {(d << 8) | s}"
    await spi_send_24(dut, 0x9B, 0x0052, half_cycles=hc)  # mux 2 ({X,Y})
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    assert ((d << 8) | s) == 0x120B, f"Expected {{X,Y}}=0x120B, got 0x{((d << 8) | s):04X}"

    # Release halt and run 60 MHz trace buffer immediate capture
    await spi_send_24(dut, 0x9B, 0x0040, half_cycles=hc)  # dbg_halt=0
    await spi_send_24(dut, 0x98, 0x0001, half_cycles=hc)  # arm immediate @ 60 MHz
    await ClockCycles(dut.clk, 530)
    await spi_send_24(dut, 0x9B, 0x0078, half_cycles=hc)  # mux 7 (trace status)
    d, s, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
    tr_stat = (d << 8) | s
    assert (tr_stat & 0x0800) and ((tr_stat & 0x03FF) == 512), f"Trace not done: 0x{tr_stat:04X}"
    await spi_send_24(dut, 0x9B, 0x0000, half_cycles=hc)  # read_dbg_not_trace=0
    samples = []
    # Full 6-cycle loop period (0..5) + last word (511) guarantees hitting a 1 regardless of phase
    for addr in (0, 1, 2, 3, 4, 5, 511):
        await spi_send_24(dut, 0x99, addr, half_cycles=hc)
        dw, sw, _ = await spi_xfer_24(dut, 0xFF, 0x0000, half_cycles=hc)
        samples.append((dw << 8) | sw)
    assert any((w & 1) == 1 for w in samples[:6]), f"Expected toggling uio_out[0] in trace[0..5], got {[hex(x) for x in samples]}"
    dut._log.info(
        f"v1.0 GL suite PASS: tx_cnt={tx_cnt}, crc32=0x{crc_val:08X}, "
        f"loopback=0x{rx_byte:02X}, trace[0..5,511]={[hex(x) for x in samples]}"
    )
