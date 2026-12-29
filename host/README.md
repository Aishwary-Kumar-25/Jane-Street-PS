# RP2350 Host Driver (`host/proto_host.py`)

MicroPython / CPython driver for controlling `tt_um_electronics_club_iitk` (**v1.2**, 60 MHz nominal clock) over 24-bit SPI Mode 0 (`ui[0]=HOST_CS_N`, `ui[1]=HOST_SCLK`, `ui[2]=HOST_MOSI`, `uo[0]=HOST_MISO`).

## Quick Start (RP2350 / Tiny Tapeout Demo Board)

Copy `host/proto_host.py` and your assembled `.hex` files (e.g. `programs/spi.hex`) onto the RP2350 flash, then:

```python
from proto_host import ProtoHost, make_rp2350_spi, TRIG_PIN_RISE, DBG_XY

asic = ProtoHost(*make_rp2350_spi(spi_id=0, sck=2, mosi=3, miso=4, cs_n=5))
asic.load_hex("programs/spi.hex")
asic.tx_fifo_write([0xDE, 0xAD, 0xBE, 0xEF])
asic.configure_engine(en=True, out_pin=1, in_pin=3, jmp_pin=3, clk_div=0)
```

### Built-in Presets & Debug

- `asic.preset_usb_ls()` — 1.5 Mbps USB Low-Speed (NRZI, diff TX, 6-bit 1s-stuffing, CRC-16)
- `asic.preset_ethernet_10baset()` — 10BASE-T Manchester, CRC-32 auto-append
- `asic.preset_ble_1m(channel=37)` — BLE 1M whitening (`0x40 | ch`), CRC-24 (`seed=0x00AAAAAA`), Access Address `0x8E89BED6`
- `asic.preset_can_2_0()` — CAN 2.0 bidirectional 0/1 bit-stuffing (`stuff_thresh=5`), CRC-15 (`0x4599`)
- `asic.set_loopback(e1_to_e0=True, pin_mask=0x10)` — internal crossbar (no external jumper wires)
- `asic.trace_arm(TRIG_PIN_RISE, trig_pin=2, div=0)` + `asic.trace_dump()` — 512×16 logic analyzer @ 60 MHz
- `asic.dbg_set_halt(True)` / `asic.dbg_step()` / `asic.dbg_read(DBG_XY)` — single-step & telemetry

## Ready-to-Run Demos (`host/demos.py`)

- `demo_self_test(asic)` — zero-wire internal loopback (`e1 -> e0`), 60 MHz `sram_trace` capture, and single-step debug readback
- `demo_eth_1518b_tx(asic)` — full 1,518-byte max IEEE 802.3 Ethernet MTU frame (`1,522B` in `sram_tx` + gapless 4B CRC-32 FCS)
- `demo_ble_adv_tx(asic)` — BLE 1M digital advertising packet TX (ch 37, whitening `0x9C` = `0x44`, CRC-24)
- `demo_can_2_0_tx(asic)` — CAN 2.0 standard frame TX (bidir 0/1 stuffing, CRC-15 `0x4599`, glitch filter, `arb_lost` check)
- `demo_pattern_watchdog(asic)` — **v1.2** masked EtherType `0x08xx` frame filter (`0x9D..0xA1`) triggering `sram_trace` (`TRIG_EXT`) + 24-bit idle watchdog (`0xA2..0xA3`)

## Self-Test (PC)

```sh
python host/proto_host.py --self-test
python host/demos.py --self-test
```
