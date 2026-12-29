# SPDX-FileCopyrightText: (c) 2026 Electronics Club IITK
# SPDX-License-Identifier: Apache-2.0
"""
Ready-to-run RP2350 / MicroPython demo scripts for tt_um_electronics_club_iitk (v1.1).

Demos included:
  1. demo_self_test(asic)        - Zero-wire internal loopback (e1 -> e0) + 60 MHz trace + single-step
  2. demo_eth_1518b_tx(asic)     - Full 1,518-byte max IEEE 802.3 Ethernet MTU frame (1,522B in sram_tx + 4B FCS)
  3. demo_ble_adv_tx(asic)       - BLE 1M advertising packet TX (digital baseband @ 1.000 Mbps, ch 37)
  4. demo_can_2_0_tx(asic)       - CAN 2.0 standard frame TX (bidir 0/1 stuffing + CRC-15 + arb_lost check)
  5. demo_pattern_watchdog(asic) - v1.2 EtherType wildcard filter (0x08xx) + trace trigger + idle watchdog

On RP2350 (MicroPython):
    from proto_host import ProtoHost, make_rp2350_spi
    import demos
    asic = ProtoHost(*make_rp2350_spi(spi_id=0, sck=2, mosi=3, miso=4, cs_n=5))
    print(demos.demo_self_test(asic))
    print(demos.demo_eth_1518b_tx(asic))

On PC (verify all 4 demos against mock SPI):
    python host/demos.py --self-test
"""

from proto_host import (
    DBG_E0_PC,
    DBG_XY,
    MODE_NRZ,
    TRIG_EXT,
    TRIG_PIN_RISE,
    ProtoHost,
)


def crc32_ieee(data):
    """Reflected IEEE 802.3 CRC-32 (poly 0xEDB88320, init 0xFFFFFFFF, xorout 0xFFFFFFFF)."""
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xEDB88320) if (crc & 1) else (crc >> 1)
    return (~crc) & 0xFFFFFFFF


def can_crc15(bits):
    """CAN 2.0 CRC-15 (MSB-first, poly 0x4599, init 0x0000) over a sequence of 0/1 ints."""
    crc = 0
    for bit in bits:
        fb = ((crc >> 14) & 1) ^ (bit & 1)
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return crc


def _build_can_std_frame_bits(arb_id, payload):
    """Build unstuffed CAN 2.0A standard data frame bits (SOF .. CRC-15) for payload (0..8B)."""
    if not (0 <= arb_id <= 0x7FF):
        raise ValueError("CAN standard ID must be 11-bit (0..0x7FF)")
    if not (0 <= len(payload) <= 8):
        raise ValueError("CAN payload must be 0..8 bytes")

    bits = [0]  # SOF (dominant 0)
    for shift in range(10, -1, -1):
        bits.append((arb_id >> shift) & 1)
    bits.extend([0, 0, 0])  # RTR=0, IDE=0, r0=0
    dlc = len(payload)
    for shift in range(3, -1, -1):
        bits.append((dlc >> shift) & 1)
    for b in payload:
        for shift in range(7, -1, -1):
            bits.append((b >> shift) & 1)
    crc = can_crc15(bits)
    return bits, crc


def demo_self_test(asic, tx_byte=0xC3):
    """Zero-wire silicon self-test:
    - Engine 1 (addr 0x80) shifts tx_byte out on uio[4]
    - Internal loopback crossbar (0x9A) routes e1 -> e0 on uio[4] (no jumper wires!)
    - 60 MHz trace buffer (sram_trace) captures the waveform on pin 4 rising edge
    - Single-step debug (0x9B) verifies halt/step/PC & XY readback
    """
    asic.configure_engine(en=False)
    asic.configure_engine1(en=False)
    asic.fifo_irq_ctrl(tx_clear=True, rx_clear=True, irq_sw_clr=True)

    # Engine 0 @ 0x00: wait for start pulse on uio[4], capture 8 bits, push, halt
    # (exact sequence verified on post-PnR gate-level netlist in test/test.py)
    e0_prog = [
        0x2084,  # WAIT 1, 4
        0x4008,  # IN 8
        0x8000,  # PUSH (NOBLOCK)
        0x0003,  # halt: JMP 3
    ]
    # Engine 1 @ 0x80: drive uio[4] high (start edge), shift 8 bits out, halt
    e1_prog = [
        0xA070,  # SET PINDIRS, 0x10 (uio[4] output)
        0xA050,  # SET PINS, 0x10 (start edge on uio[4])
        0x6008,  # OUT 8
        0x0003,  # halt: JMP 3 (in page 2 -> 0x83)
    ]
    asic.load_words(e0_prog, start_addr=0x00)
    asic.load_words(e1_prog, start_addr=0x80)

    # Route Engine 1 output directly into Engine 0 input on pin 4 (bit mask 0x10)
    asic.set_loopback(e1_to_e0=True, pin_mask=0x10)

    # Arm 512x16 logic analyzer @ full 60 MHz on rising edge of pin 4
    asic.trace_arm(trig_mode=TRIG_PIN_RISE, trig_pin=4, div=0)

    # Reset Engine 1 FIRST, release reset, load tx_byte AFTER reset (reset clears OSR)
    asic.configure_engine1(en=False, start_pc=0x80, clk_div=7, out_pin=4, pin_mask=0x10, tx_data=0, reset=True)
    asic.configure_engine1(en=False, start_pc=0x80, clk_div=7, out_pin=4, pin_mask=0x10, tx_data=tx_byte, reset=False)
    # Enable Engine 0 FIRST (WAITing on pin 4), then Engine 1 (sends start edge + tx_byte)
    asic.configure_engine(en=True, out_pin=0, in_pin=4, jmp_pin=4, sync_bypass=True, clk_div=7)
    asic.configure_engine1(en=True, start_pc=0x80, clk_div=7, out_pin=4, pin_mask=0x10, tx_data=tx_byte, reset=False)

    rx_count = asic.rx_fifo_count()
    rx_bytes = asic.rx_fifo_read(1) if rx_count else b""
    trace_head = asic.trace_dump(start=0, count=16)

    # Verify debug single-step telemetry muxes (halt -> step -> read PC & XY)
    asic.dbg_set_halt(True)
    pc_val = asic.dbg_read(DBG_E0_PC)
    xy_val = asic.dbg_read(DBG_XY)
    asic.dbg_step()
    asic.dbg_set_halt(False)

    return {
        "tx_byte": tx_byte,
        "rx_count": rx_count,
        "rx_bytes": rx_bytes,
        "trace_head_len": len(trace_head),
        "dbg_pc": pc_val,
        "dbg_xy": xy_val,
    }


def demo_eth_1518b_tx(
    asic,
    dst_mac=b"\x00\x11\x22\x33\x44\x55",
    src_mac=b"\x02\x4A\x53\x00\x15\x18",
    ethertype=b"\x08\x00",
    payload=None,
):
    """Preload a full 1,518-byte max IEEE 802.3 Ethernet MTU frame (14B hdr + 1,500B payload + 4B auto-FCS).

    Preloads 1,522 bytes (7B preamble + 1B SFD + 1,514B body) into the 2 KB sram_tx FIFO
    and configures 10BASE-T Manchester TX (clk_div=2 @ 60 MHz -> 50 ns half-bit) with
    gapless hardware CRC-32 FCS append.
    """
    if payload is None:
        payload = bytes(((i * 0x13) ^ (i >> 3) ^ 0xC7) & 0xFF for i in range(1500))
    if len(dst_mac) != 6 or len(src_mac) != 6 or len(ethertype) != 2:
        raise ValueError("MAC header fields must be 6B dst, 6B src, 2B EtherType")
    if not (46 <= len(payload) <= 1500):
        raise ValueError("IEEE 802.3 payload must be 46..1500 bytes")

    body = dst_mac + src_mac + ethertype + payload
    frame_bytes = (b"\x55" * 7) + b"\xD5" + body
    exp_fcs = crc32_ieee(body)

    asic.configure_engine(en=False)
    asic.fifo_irq_ctrl(tx_clear=True, rx_clear=True, irq_sw_clr=True)

    # Compact loop microcode (same pattern verified in test/tb_sram2k_xsim.sv)
    prog = [
        0xA063,  # SET PINDIRS, 0b00011 (uio[0]=TX+, uio[1]=TX-)
        0xA040,  # SET PINS, 0
        0x8081,  # PULL BLOCK
        0x6008,  # tx_loop: OUT 8
        0x0003,  # JMP tx_loop
    ]
    asic.load_words(prog, start_addr=0)
    asic.tx_fifo_write(frame_bytes)
    queued = asic.tx_fifo_count()

    asic.preset_ethernet_10baset(diff_tx=True, skip_bytes=8, tx_crc=True)
    asic.set_engine_auto_cfg(auto_pull=True)
    asic.configure_engine(en=True, shift_lsb=True, out_pin=0, in_pin=2, jmp_pin=2, clk_div=2)

    return {
        "preload_bytes": len(frame_bytes),
        "queued_count": queued,
        "mac_frame_bytes_with_fcs": len(body) + 4,
        "expected_fcs": exp_fcs,
    }


def demo_ble_adv_tx(
    asic,
    hex_path="programs/ble_adv_tx.hex",
    channel=37,
    pdu=b"\x02\x09\xAA\xBB\xCC\xDD\xEE\xFF\x02\x01\x06",
):
    """BLE 1M digital advertising packet TX (1.000 Mbps @ 60 MHz, clk_div=59).

    NOTE: Digital link-layer baseband only; requires an external 2.4 GHz GFSK RF front-end
    for wireless transmission.
    """
    if len(pdu) != 11:
        raise ValueError("programs/ble_adv_tx.hex expects an 11-byte ADV_IND PDU")

    pkt = b"\xAA\xD6\xBE\x89\x8E" + pdu  # 1B preamble + 4B AA (0x8E89BED6 LSB-first) + 11B PDU
    asic.configure_engine(en=False)
    asic.fifo_irq_ctrl(tx_clear=True, rx_clear=True, irq_sw_clr=True)
    n_words = asic.load_hex(hex_path, start_addr=0)
    asic.tx_fifo_write(pkt)

    asic.set_whiten_poly(0x44)  # x^7 + x^4 + 1 (BLE standard; programmable via 0x9C)
    asic.preset_ble_1m(channel=channel, skip_bytes=5, tx_crc=True, rx_crc=False)
    asic.set_engine_auto_cfg(auto_pull=True)
    asic.configure_engine(en=True, shift_lsb=True, out_pin=1, in_pin=3, jmp_pin=3, clk_div=59)

    return {
        "channel": channel,
        "words_loaded": n_words,
        "preload_bytes": len(pkt),
        "wire_bytes_with_crc24": len(pkt) + 3,
    }


def demo_can_2_0_tx(asic, arb_id=0x123, payload=b"\xDE\xAD\xBE\xEF", clk_div=59):
    """CAN 2.0 standard data frame TX with bidirectional 0/1 bit-stuffing, CRC-15 & arb_lost check.

    clk_div=59 @ 60 MHz -> 1.000 Mbps nominal CAN bit rate (requires external CAN transceiver).
    """
    bits, crc15 = _build_can_std_frame_bits(arb_id, payload)
    # Append 15-bit CRC (MSB-first) + CRC delimiter (1) + ACK slot (1) + ACK delim (1) + EOF (7x 1)
    crc_bits = [(crc15 >> s) & 1 for s in range(14, -1, -1)]
    tail_bits = [1, 1, 1] + ([1] * 7)
    full_bits = bits + crc_bits + tail_bits
    # Pack MSB-first into bytes for TX FIFO
    pad = (-len(full_bits)) % 8
    padded = full_bits + ([1] * pad)
    tx_bytes = bytes(
        sum(padded[i + b] << (7 - b) for b in range(8))
        for i in range(0, len(padded), 8)
    )

    asic.configure_engine(en=False)
    asic.fifo_irq_ctrl(tx_clear=True, rx_clear=True, irq_sw_clr=True)

    prog = [
        0xA061,  # SET PINDIRS, 0b00001 (uio[0] = TX)
        0xA041,  # SET PINS, 1 (recessive idle)
        0x8081,  # PULL BLOCK
        0x6008,  # tx_loop: OUT 8
        0x0003,  # JMP tx_loop
    ]
    asic.load_words(prog, start_addr=0)
    asic.tx_fifo_write(tx_bytes)

    # Enable CAN bidirectional 0/1 stuffing (thresh=5), glitch filter, and arb_lost check
    asic.preset_can_2_0(tx_crc=True, rx_crc=False)
    asic.configure_coder(
        line_mode=MODE_NRZ,
        bit_stuff=True,
        stuff_thresh=5,
        stuff_bidir=True,
        glitch_filter=True,
        arb_check=True,
    )
    asic.set_engine_auto_cfg(auto_pull=True)
    asic.configure_engine(en=True, shift_lsb=False, out_pin=0, in_pin=1, jmp_pin=1, clk_div=clk_div)
    flags = asic.read_flags()

    return {
        "arb_id": arb_id,
        "crc15": crc15,
        "tx_bytes": len(tx_bytes),
        "frame_bits_unstuffed": len(full_bits),
        "arb_lost": flags["arb_lost"],
    }


def demo_pattern_watchdog(asic, value=0x0800, mask=0xFF00, length_bytes=2, timeout_us=100, clk_hz=60_000_000):
    """Arm the v1.2 hardware frame filter (e.g., EtherType 0x08xx) + 24-bit idle watchdog.

    - Matching RX bytes set sticky pat_hit, increment pat_match_cnt, raise HOST_IRQ,
      and trigger the 60 MHz sram_trace logic analyzer via trig_mode=7 (TRIG_EXT).
    - The 24-bit timer reloads on every rx_push | tx_byte_done and asserts timer_done
      + HOST_IRQ if the bus stays idle for timeout_us microseconds.
    """
    reload_ticks = int((timeout_us * clk_hz) // 1_000_000)
    if not (0 <= reload_ticks <= 0xFFFFFF):
        raise ValueError("timeout_us exceeds 24-bit timer range (~279,620 us @ 60 MHz)")

    # Clear prior match/timer state before arming external trace trigger (trig_mode=7)
    asic.configure_pattern_match(value=value, mask=mask, length_bytes=length_bytes, enable=False, clear=True)
    asic.configure_timer(reload_ticks=reload_ticks, enable=False, start=False, clear=True)
    asic.trace_arm(trig_mode=TRIG_EXT, trig_pin=0, div=0)

    # Enable masked pattern matcher (IRQ + trace trigger) & activity-reset watchdog
    asic.configure_pattern_match(
        value=value,
        mask=mask,
        length_bytes=length_bytes,
        enable=True,
        clear=False,
        irq_en=True,
        trig_en=True,
    )
    asic.configure_timer(
        reload_ticks=reload_ticks,
        enable=True,
        start=True,
        auto_reload=False,
        rst_on_act=True,
        irq_en=True,
        trig_en=False,
    )

    flags = asic.read_flags()
    ext = asic.read_pat_timer_ext()
    return {
        "pattern_value": value,
        "pattern_mask": mask,
        "length_bytes": length_bytes,
        "timeout_ticks": reload_ticks,
        "flags": flags,
        "ext": ext,
    }


def _self_test():
    import os

    frames = []
    mock_rx = [0x00, 0x00, 0x00]

    def fake_xfer(tx):
        cmd = tx[0]
        data = (tx[1] << 8) | tx[2]
        frames.append((cmd, data))
        return bytes(mock_rx)

    # Reference check: IEEE 802.3 CRC-32("123456789") == 0xCBF43926
    assert crc32_ieee(b"123456789") == 0xCBF43926

    # Demo 1: Zero-wire self-test
    asic = ProtoHost(None, xfer_fn=fake_xfer)
    r1 = demo_self_test(asic, tx_byte=0xC3)
    assert (0x9A, 0x0084) in frames  # e1->e0 loopback on pin 4
    assert r1["trace_head_len"] == 16

    # Demo 2: Full 1,518B max Ethernet MTU
    frames.clear()
    r2 = demo_eth_1518b_tx(asic)
    assert r2["preload_bytes"] == 1522 and r2["mac_frame_bytes_with_fcs"] == 1518
    assert sum(1 for c, _ in frames if c == 0x83) == 1522

    # Demo 3: BLE 1M advertising TX (resolve repo-relative hex path cleanly)
    frames.clear()
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ble_hex = os.path.join(repo_root, "programs", "ble_adv_tx.hex")
    r3 = demo_ble_adv_tx(asic, hex_path=ble_hex, channel=37)
    assert r3["preload_bytes"] == 16 and r3["wire_bytes_with_crc24"] == 19
    assert (0x9C, 0x0044) in frames

    # Demo 4: CAN 2.0 TX
    frames.clear()
    r4 = demo_can_2_0_tx(asic, arb_id=0x123, payload=b"\xDE\xAD\xBE\xEF")
    assert 0 <= r4["crc15"] <= 0x7FFF and r4["tx_bytes"] > 0
    assert any(c == 0x97 and (d & 0x0803) == 0x0803 for c, d in frames)  # bidir + glitch + arb_check

    # Demo 5: v1.2 pattern matcher + idle watchdog + TRIG_EXT
    frames.clear()
    mock_rx[:] = [0x02, 0x05, 0x00]
    r5 = demo_pattern_watchdog(asic, value=0x0800, mask=0xFF00, length_bytes=2, timeout_us=100)
    assert r5["timeout_ticks"] == 6000
    assert (0x98, 0x001D) in frames  # arm=1, trig_mode=7 (TRIG_EXT)
    assert (0xA1, 0x0033) in frames  # pat_en=1, len=2B, pat_irq_en=1, pat_trig_en=1
    assert (0xA2, 6000) in frames and (0xA3, 0x2B00) in frames  # irq_en|rst_on_act|start|en
    assert r5["ext"]["pat_match_cnt"] == 2 and r5["ext"]["timer_running"] is True

    print(
        "PASS: host/demos.py self-test "
        "(self_test, eth_1518b FCS=0x%08X, ble_adv %d words, can_2_0 CRC-15=0x%04X, pat_wdg=%d ticks)"
        % (r2["expected_fcs"], r3["words_loaded"], r4["crc15"], r5["timeout_ticks"])
    )


if __name__ == "__main__":
    _self_test()
