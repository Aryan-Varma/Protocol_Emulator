# SPDX-FileCopyrightText: © 2026 Aryan Varma
# SPDX-License-Identifier: Apache-2.0
"""
Full-chip cocotb verification suite for tt_um_protocol_emulator_aryan_varma.
Drives the design strictly through Tiny Tapeout's 24 pins using sw/ toolchain.

Local tip (if ROS 2 Humble adds incompatible pytest plugins on PYTHONPATH):
  (cd test && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 make -B)
"""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sw.asm import assemble_lines
from sw.host_spi import (
    pkt_rd_imem,
    pkt_rd_regs,
    pkt_rd_rx_fifo,
    pkt_wr_imem,
    pkt_wr_regs,
    pkt_wr_tx_fifo,
    unpack_imem,
)
from sw.pe_config import (
    CMD_SOFT_RST,
    CMD_START,
    FLAG_DONE,
    FLAG_FRAMING_ERR,
    FLAG_USER,
    PIN_NONE,
    PIN_UIO,
    REG,
    calc_i2c,
    calc_uart,
    pace_regs,
    pack_pin_cfg,
    pack_shift_cfg,
    spi0_duplex_crc8_regs,
)

# ~60.002 MHz (exact integer ps period for 1ns/1ps timescale)
CLK_PERIOD_PS = 16666


def crc8_smbus(data: bytes | list[int]) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _set_host(dut, cs_n: int, sck: int, mosi: int) -> None:
    proto_in = int(dut.ui_in.value) & 0xF8
    dut.ui_in.value = proto_in | ((mosi & 1) << 2) | ((sck & 1) << 1) | (cs_n & 1)


def _set_uio_in_bit(dut, bit: int, val: int) -> None:
    cur = int(dut.uio_in.value)
    if val:
        cur |= 1 << bit
    else:
        cur &= ~(1 << bit)
    dut.uio_in.value = cur


async def reset_dut(dut) -> None:
    clock = Clock(dut.clk, CLK_PERIOD_PS, unit="ps")
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 0x01  # HOST_CS_N idle high
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)


async def host_xfer(dut, tx_bytes: bytes, half_clks: int = 6) -> bytes:
    """SPI Mode 0 host transfer on ui_in[2:0] / uo_out[0] (~5 MHz at 60 MHz clk)."""
    rx = bytearray(len(tx_bytes))

    await FallingEdge(dut.clk)
    _set_host(dut, cs_n=0, sck=0, mosi=0)
    await ClockCycles(dut.clk, half_clks)

    for i, tx_b in enumerate(tx_bytes):
        val = 0
        for bit in range(7, -1, -1):
            await FallingEdge(dut.clk)
            _set_host(dut, cs_n=0, sck=0, mosi=(tx_b >> bit) & 1)
            await ClockCycles(dut.clk, half_clks)
            await FallingEdge(dut.clk)
            _set_host(dut, cs_n=0, sck=1, mosi=(tx_b >> bit) & 1)
            await ClockCycles(dut.clk, half_clks)
            miso = int(dut.uo_out.value) & 1
            val = (val << 1) | miso
        await FallingEdge(dut.clk)
        _set_host(dut, cs_n=0, sck=0, mosi=0)
        rx[i] = val

    await ClockCycles(dut.clk, half_clks)
    await FallingEdge(dut.clk)
    _set_host(dut, cs_n=1, sck=0, mosi=0)
    await ClockCycles(dut.clk, half_clks)
    return bytes(rx)


async def wr_reg(dut, addr: int, val: int) -> None:
    await host_xfer(dut, pkt_wr_regs(addr, (val,)))


async def wr_regs(dut, addr: int, data: bytes | list[int]) -> None:
    await host_xfer(dut, pkt_wr_regs(addr, data))


async def wr_reg_map(dut, regs: dict[int, int]) -> None:
    for addr in sorted(regs):
        await wr_reg(dut, addr, regs[addr])


async def rd_regs(dut, addr: int, count: int = 1) -> bytes:
    return (await host_xfer(dut, pkt_rd_regs(addr, count)))[2:]


async def rd_reg(dut, addr: int) -> int:
    return (await rd_regs(dut, addr, 1))[0]


async def wr_tx_fifo(dut, data: bytes | list[int]) -> None:
    await host_xfer(dut, pkt_wr_tx_fifo(data))


async def rd_rx_fifo(dut, count: int = 1) -> bytes:
    return (await host_xfer(dut, pkt_rd_rx_fifo(count)))[2:]


async def wr_imem(dut, addr: int, words: list[int]) -> None:
    await host_xfer(dut, pkt_wr_imem(addr, words))


async def rd_imem(dut, addr: int, count: int = 1) -> list[int]:
    return unpack_imem((await host_xfer(dut, pkt_rd_imem(addr, count)))[2:])


async def load_asm(dut, filename: str) -> list[int]:
    path = REPO_ROOT / "sw" / "programs" / filename
    words = [w for _, w, _ in assemble_lines(path.read_text(encoding="utf-8").splitlines())]
    await wr_imem(dut, 0, words)
    return words


async def wait_irq(dut, max_cycles: int = 5000) -> bool:
    """Wait for HOST_IRQ (uo_out[1]) high, sampling on FallingEdge to avoid delta races."""
    seen_busy = False
    for _ in range(max_cycles):
        await FallingEdge(dut.clk)
        uo = int(dut.uo_out.value)
        if uo & 0x04:
            seen_busy = True
        if uo & 0x02:
            return seen_busy
    raise AssertionError(f"Timed out waiting for HOST_IRQ after {max_cycles} cycles")


@cocotb.test()
async def test_reset_and_host_spi(dut):
    """Reset defaults, burst reg/IMEM R/W, spare-bit masking, abort recovery, SOFT_RESET."""
    await reset_dut(dut)

    assert int(dut.uo_out.value) == 0x00, f"uo_out={int(dut.uo_out.value):#x}"
    assert int(dut.uio_oe.value) == 0x00, f"uio_oe={int(dut.uio_oe.value):#x}"
    assert int(dut.uio_out.value) == 0x00, f"uio_out={int(dut.uio_out.value):#x}"

    assert await rd_reg(dut, REG["STATUS"]) == 0x16
    assert await rd_reg(dut, REG["FLAGS"]) == 0x00
    assert await rd_reg(dut, REG["FIFO_POLICY"]) == 0x01
    assert await rd_reg(dut, REG["PIN_CFG_TX"]) == 0x10
    assert await rd_reg(dut, REG["PIN_OE_INIT"]) == 0x00

    # Burst write/read divider regs and check spare-bit masking on FILT_CFG (0x17)
    await wr_regs(dut, REG["DIV_INT_LO"], [0x34, 0x12, 0x8D])
    assert await rd_regs(dut, REG["DIV_INT_LO"], 3) == bytes([0x34, 0x12, 0x8D])
    await wr_reg(dut, REG["FILT_CFG"], 0xFE)
    assert await rd_reg(dut, REG["FILT_CFG"]) == 0x02

    # IMEM single-line patch/readback at line 42
    await wr_imem(dut, 42, [0x3374])
    assert await rd_imem(dut, 42, 1) == [0x3374]

    # Mid-byte CS_N abort (only 3 bits clocked) must recover cleanly
    await FallingEdge(dut.clk)
    _set_host(dut, cs_n=0, sck=0, mosi=1)
    for _ in range(3):
        await ClockCycles(dut.clk, 6)
        await FallingEdge(dut.clk)
        _set_host(dut, cs_n=0, sck=1, mosi=1)
        await ClockCycles(dut.clk, 6)
        await FallingEdge(dut.clk)
        _set_host(dut, cs_n=0, sck=0, mosi=1)
    await ClockCycles(dut.clk, 6)
    await FallingEdge(dut.clk)
    _set_host(dut, cs_n=1, sck=0, mosi=0)
    await ClockCycles(dut.clk, 6)

    assert await rd_reg(dut, REG["STATUS"]) == 0x16

    # SOFT_RESET must preserve IMEM and config registers
    await wr_reg(dut, REG["CMD"], CMD_SOFT_RST)
    await ClockCycles(dut.clk, 4)
    assert await rd_imem(dut, 42, 1) == [0x3374]
    assert await rd_regs(dut, REG["DIV_INT_LO"], 3) == bytes([0x34, 0x12, 0x8D])


@cocotb.test()
async def test_spi0_burst_crc8(dut):
    """3-byte SPI Mode 0 full-duplex burst with continuous CS_N and CRC-8/SMBUS."""
    await reset_dut(dut)

    tx_data = [0xA5, 0x5A, 0x3C]
    rx_data = [0xC3, 0x99, 0x0F]
    expected_crc = crc8_smbus(tx_data)

    await wr_reg_map(dut, spi0_duplex_crc8_regs(sclk_hz=5_000_000))
    prog = await load_asm(dut, "spi0_burst.asm")
    assert await rd_imem(dut, 0, len(prog)) == prog
    await wr_tx_fifo(dut, tx_data)

    # Background SPI Mode 0 slave driving uio_in[2] (MISO)
    state = {"run": True, "mosi": [], "rises": 0, "cs_glitches": 0}
    _set_uio_in_bit(dut, 2, (rx_data[0] >> 7) & 1)

    async def spi_slave():
        prev_sclk = 0
        byte_idx = 0
        bit_idx = 7
        cur_mosi = 0
        seen_cs_low = False
        while state["run"]:
            await FallingEdge(dut.clk)
            cs_n = (int(dut.uo_out.value) >> 3) & 1
            sclk_oe = (int(dut.uio_oe.value) >> 1) & 1
            sclk = (int(dut.uio_out.value) >> 1) & 1
            mosi = int(dut.uio_out.value) & 1

            if cs_n == 0:
                seen_cs_low = True
            elif seen_cs_low and byte_idx < len(tx_data):
                state["cs_glitches"] += 1

            if cs_n == 0 and sclk_oe == 1:
                if sclk == 1 and prev_sclk == 0:
                    cur_mosi = (cur_mosi << 1) | mosi
                    state["rises"] += 1
                    bit_idx -= 1
                elif sclk == 0 and prev_sclk == 1:
                    if bit_idx < 0:
                        state["mosi"].append(cur_mosi)
                        cur_mosi = 0
                        byte_idx += 1
                        bit_idx = 7
                    if byte_idx < len(rx_data):
                        _set_uio_in_bit(dut, 2, (rx_data[byte_idx] >> bit_idx) & 1)
                    else:
                        _set_uio_in_bit(dut, 2, 0)
                prev_sclk = sclk

    slave_task = cocotb.start_soon(spi_slave())
    await wr_reg(dut, REG["CMD"], CMD_START)
    seen_busy = await wait_irq(dut, max_cycles=1000)
    state["run"] = False
    await slave_task

    assert seen_busy, "STAT_BUSY never asserted"
    assert state["cs_glitches"] == 0, f"CS_N glitched high mid-burst ({state['cs_glitches']}x)"
    assert state["rises"] == 24, f"Expected 24 SCLK rises, got {state['rises']}"
    assert state["mosi"] == tx_data, f"MOSI got {state['mosi']}, exp {tx_data}"
    assert (int(dut.uo_out.value) >> 3) & 1 == 1, "CS_N did not release high"
    assert await rd_reg(dut, REG["STATUS"]) == 0x46  # IRQ_PENDING | TX_EMPTY | HALTED
    assert await rd_reg(dut, REG["FLAGS"]) == FLAG_DONE
    assert await rd_reg(dut, REG["FIFO_LEVEL"]) == 0x30  # rx=3, tx=0
    assert list(await rd_rx_fifo(dut, 3)) == rx_data
    assert await rd_reg(dut, REG["CRC_RES_LO"]) == expected_crc

    await wr_reg(dut, REG["FLAGS"], FLAG_DONE)
    await ClockCycles(dut.clk, 3)
    await FallingEdge(dut.clk)
    assert ((int(dut.uo_out.value) >> 1) & 1) == 0, "HOST_IRQ did not clear"


@cocotb.test()
async def test_uart_8n1_tx(dut):
    """2-byte UART 8N1 TX at 1 Mbps (16x oversampling) on uio_out[0]."""
    await reset_dut(dut)

    tx_data = [0x55, 0xB3]
    u = calc_uart(1_000_000, oversample=16)
    regs = {
        REG["IRQ_MASK"]:     FLAG_DONE,
        **pace_regs(u),
        REG["SHIFT_CFG"]:    pack_shift_cfg(lsb_first=True),
        REG["LINE_CFG"]:     0x00,
        REG["PIN_CFG_TX"]:   pack_pin_cfg(data_sel=PIN_UIO[0], clk_sel=PIN_NONE),
        REG["PIN_OUT_INIT"]: 0x01,
        REG["PIN_OE_INIT"]:  0x01,
    }
    await wr_reg_map(dut, regs)
    await load_asm(dut, "uart_8n1_tx.asm")
    await wr_tx_fifo(dut, tx_data)

    bit_clks = 60  # 60 MHz / 1 Mbps = 60 clocks per bit
    captured = []
    mon = {"run": True}

    async def uart_rx_mon():
        prev = 1
        while len(captured) < len(tx_data) and mon["run"]:
            await FallingEdge(dut.clk)
            line = int(dut.uio_out.value) & 1 if (int(dut.uio_oe.value) & 1) else 1
            if prev == 1 and line == 0:
                await ClockCycles(dut.clk, bit_clks // 2)
                await FallingEdge(dut.clk)
                assert (int(dut.uio_out.value) & 1) == 0, "START bit did not stay low"
                byte = 0
                for b in range(8):
                    await ClockCycles(dut.clk, bit_clks)
                    await FallingEdge(dut.clk)
                    byte |= (int(dut.uio_out.value) & 1) << b
                await ClockCycles(dut.clk, bit_clks)
                await FallingEdge(dut.clk)
                assert (int(dut.uio_out.value) & 1) == 1, f"STOP bit low on byte {len(captured)}"
                captured.append(byte)
                prev = 1
            else:
                prev = line

    mon_task = cocotb.start_soon(uart_rx_mon())
    await wr_reg(dut, REG["CMD"], CMD_START)
    await wait_irq(dut, max_cycles=3000)
    await ClockCycles(dut.clk, 10)
    mon["run"] = False
    await mon_task

    assert captured == tx_data, f"UART TX captured {[hex(x) for x in captured]}, exp {[hex(x) for x in tx_data]}"
    assert await rd_reg(dut, REG["FLAGS"]) == FLAG_DONE


@cocotb.test()
async def test_uart_8n1_rx_and_framing_err(dut):
    """2-byte UART 8N1 RX at 1 Mbps: byte 0 valid STOP=1, byte 1 bad STOP=0 sets FRAMING_ERR."""
    await reset_dut(dut)

    _set_uio_in_bit(dut, 2, 1)  # idle high
    u = calc_uart(1_000_000, oversample=16)
    regs = {
        REG["IRQ_MASK"]:    FLAG_DONE,
        **pace_regs(u),
        REG["SHIFT_CFG"]:   pack_shift_cfg(lsb_first=True),
        REG["LINE_CFG"]:    0x00,
        REG["PIN_CFG_RX"]:  pack_pin_cfg(data_sel=PIN_UIO[2], clk_sel=PIN_NONE),
        REG["LOOP_INIT"]:   1,  # receive LOOP_INIT + 1 = 2 bytes
        REG["PIN_OE_INIT"]: 0x00,
    }
    await wr_reg_map(dut, regs)
    await load_asm(dut, "uart_8n1_rx.asm")

    bit_clks = 60

    async def send_uart_byte(val: int, stop_bit: int):
        await FallingEdge(dut.clk)
        _set_uio_in_bit(dut, 2, 0)  # START
        await ClockCycles(dut.clk, bit_clks)
        for b in range(8):
            await FallingEdge(dut.clk)
            _set_uio_in_bit(dut, 2, (val >> b) & 1)
            await ClockCycles(dut.clk, bit_clks)
        await FallingEdge(dut.clk)
        _set_uio_in_bit(dut, 2, stop_bit)
        await ClockCycles(dut.clk, bit_clks)
        await FallingEdge(dut.clk)
        _set_uio_in_bit(dut, 2, 1)  # back to idle high
        await ClockCycles(dut.clk, bit_clks)

    await wr_reg(dut, REG["CMD"], CMD_START)
    await ClockCycles(dut.clk, 10)
    await send_uart_byte(0xA3, stop_bit=1)
    await send_uart_byte(0x5C, stop_bit=0)

    await wait_irq(dut, max_cycles=3000)
    assert await rd_reg(dut, REG["FLAGS"]) == (FLAG_FRAMING_ERR | FLAG_DONE)
    assert await rd_reg(dut, REG["STATUS"]) == 0xC6  # ERR_ANY | IRQ_PENDING | TX_EMPTY | HALTED
    assert list(await rd_rx_fifo(dut, 2)) == [0xA3, 0x5C]


@cocotb.test()
async def test_i2c_open_drain_stretch_ack_nack(dut):
    """I2C 400 kHz open-drain write: wired-AND bus, SCL clock-stretch, ACK byte 0, NACK byte 1."""
    await reset_dut(dut)

    p = calc_i2c(400_000)
    regs = {
        REG["IRQ_MASK"]:     FLAG_DONE,
        **pace_regs(p),
        REG["SHIFT_CFG"]:    0x00,  # MSB-first, CPOL=0, CPHA=0
        REG["LINE_CFG"]:     0x00,
        REG["PIN_CFG_TX"]:   pack_pin_cfg(data_sel=PIN_UIO[0], clk_sel=PIN_UIO[1]),
        REG["PIN_CFG_RX"]:   pack_pin_cfg(data_sel=PIN_UIO[0], clk_sel=PIN_UIO[1]),
        REG["PIN_OUT_INIT"]: 0x00,
        REG["PIN_OE_INIT"]:  0x00,
    }
    await wr_reg_map(dut, regs)
    await load_asm(dut, "i2c_write_ack.asm")
    await wr_tx_fifo(dut, [0xA0, 0x55])

    bus = {
        "run": True,
        "start_seen": False,
        "stop_seen": False,
        "captured": [],
        "stretch_released_clks": 0,
        "stretch_violated": False,
        "od_violation": False,
    }

    async def i2c_slave():
        prev_sda = 1
        prev_scl = 1
        in_frame = False
        ack_phase = False
        bit_idx = 7
        byte_idx = 0
        cur = 0
        sda_low = False
        scl_low = False
        stretch_done = False
        stretch_left = 0
        saw_scl_release = False

        while bus["run"]:
            await FallingEdge(dut.clk)
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            if (oe & 0x03) and ((out & oe) & 0x03):
                bus["od_violation"] = True

            master_sda = (out & 1) if (oe & 1) else 1
            master_scl = ((out >> 1) & 1) if (oe & 2) else 1
            eff_sda = 0 if (master_sda == 0 or sda_low) else 1
            eff_scl = 0 if (master_scl == 0 or scl_low) else 1
            dut.uio_in.value = (eff_scl << 1) | eff_sda

            # Track active clock-stretch hold
            if stretch_left > 0:
                if ((oe >> 1) & 1) == 0:
                    saw_scl_release = True
                    bus["stretch_released_clks"] += 1
                elif saw_scl_release:
                    bus["stretch_violated"] = True
                stretch_left -= 1
                if stretch_left == 0:
                    scl_low = False

            # Detect START / STOP when SCL stays high
            if prev_scl == 1 and eff_scl == 1:
                if prev_sda == 1 and eff_sda == 0:
                    bus["start_seen"] = True
                    in_frame = True
                    ack_phase = False
                    bit_idx = 7
                    cur = 0
                elif prev_sda == 0 and eff_sda == 1:
                    bus["stop_seen"] = True
                    in_frame = False
                    sda_low = False
                    scl_low = False
            elif in_frame:
                if prev_scl == 0 and eff_scl == 1:
                    if not ack_phase:
                        cur = (cur << 1) | eff_sda
                        bit_idx -= 1
                elif prev_scl == 1 and eff_scl == 0:
                    if not ack_phase:
                        if bit_idx < 0:
                            bus["captured"].append(cur)
                            ack_phase = True
                            sda_low = (byte_idx == 0)  # ACK byte 0, NACK byte 1
                            byte_idx += 1
                        elif byte_idx == 0 and bit_idx == 4 and not stretch_done:
                            # Hold SCL low across ~250 clk (>1 pace period) to test stretching
                            stretch_done = True
                            scl_low = True
                            stretch_left = 250
                            saw_scl_release = False
                    else:
                        sda_low = False
                        ack_phase = False
                        bit_idx = 7
                        cur = 0

            prev_sda = eff_sda
            prev_scl = eff_scl

    slave_task = cocotb.start_soon(i2c_slave())
    await wr_reg(dut, REG["CMD"], CMD_START)
    await wait_irq(dut, max_cycles=5000)
    await ClockCycles(dut.clk, 10)
    bus["run"] = False
    await slave_task

    assert not bus["od_violation"], "Master drove a logic 1 in open-drain mode"
    assert bus["start_seen"], "I2C START condition not detected"
    assert bus["stop_seen"], "I2C STOP condition not detected"
    assert bus["captured"] == [0xA0, 0x55], f"I2C got {[hex(x) for x in bus['captured']]}"
    assert bus["stretch_released_clks"] >= 100, f"Expected SCL stretch pause, got {bus['stretch_released_clks']} clks"
    assert not bus["stretch_violated"], "Master drove SCL low while slave stretched it"
    assert await rd_reg(dut, REG["FLAGS"]) == (FLAG_USER | FLAG_DONE)
    assert (int(dut.uio_oe.value) & 0x03) == 0x00, "SDA/SCL not released after STOP"
