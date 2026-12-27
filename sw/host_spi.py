#!/usr/bin/env python3
"""
SPI Mode 0 host-bridge packet builders and client wrapper matching src/pe_host_spi.v.
Uses Python standard library only so the same module drives Phase 6 cocotb tests
and host-side scripting for the RP2350.

Header byte (Byte 1, MSB first):
  [7] RW      : 0=Write, 1=Read
  [6] IS_IMEM : 1=Instruction memory ([5:0]=line 0..63, high byte first)
  [5] IS_FIFO : (when IS_IMEM=0) 0=Register ([4:0]=0x00..0x1F), 1=FIFO
Reads insert 1 dummy turnaround byte (0x00) after the header.
"""

from typing import Callable, Sequence

try:
    from sw.pe_config import (
        CMD_CLR_RX,
        CMD_CLR_TX,
        CMD_SOFT_RST,
        CMD_START,
        CMD_STOP,
        REG,
    )
except ImportError:
    from pe_config import (
        CMD_CLR_RX,
        CMD_CLR_TX,
        CMD_SOFT_RST,
        CMD_START,
        CMD_STOP,
        REG,
    )

HDR_WR_TX_FIFO = 0x20
HDR_RD_RX_FIFO = 0xA0


def _check_range(val: int, lo: int, hi: int, name: str) -> None:
    if not (lo <= val <= hi):
        raise ValueError(f"{name}={val} out of range [{lo}..{hi}]")


def _to_bytes(data: Sequence[int] | bytes, name: str = "data") -> bytes:
    buf = bytes(data)
    if not buf:
        raise ValueError(f"{name} must not be empty")
    return buf


def pkt_wr_regs(addr: int, data: Sequence[int] | bytes) -> bytes:
    _check_range(addr, 0, 31, "reg addr")
    return bytes([addr & 0x1F]) + _to_bytes(data, "reg data")


def pkt_rd_regs(addr: int, count: int = 1) -> bytes:
    _check_range(addr, 0, 31, "reg addr")
    _check_range(count, 1, 256, "count")
    return bytes([0x80 | (addr & 0x1F), 0x00]) + bytes(count)


def pkt_wr_tx_fifo(data: Sequence[int] | bytes) -> bytes:
    return bytes([HDR_WR_TX_FIFO]) + _to_bytes(data, "tx fifo data")


def pkt_rd_rx_fifo(count: int = 1) -> bytes:
    _check_range(count, 1, 256, "count")
    return bytes([HDR_RD_RX_FIFO, 0x00]) + bytes(count)


def pkt_wr_imem(addr: int, words: Sequence[int]) -> bytes:
    _check_range(addr, 0, 63, "imem addr")
    if not words:
        raise ValueError("imem words must not be empty")
    payload = bytearray()
    for w in words:
        _check_range(w, 0, 0xFFFF, "imem word")
        payload.extend(((w >> 8) & 0xFF, w & 0xFF))
    return bytes([0x40 | (addr & 0x3F)]) + bytes(payload)


def pkt_rd_imem(addr: int, count: int = 1) -> bytes:
    _check_range(addr, 0, 63, "imem addr")
    _check_range(count, 1, 64, "count")
    return bytes([0xC0 | (addr & 0x3F), 0x00]) + bytes(count * 2)


def unpack_imem(raw: bytes) -> list[int]:
    if len(raw) % 2 != 0:
        raise ValueError(f"IMEM payload length {len(raw)} must be even")
    return [(raw[i] << 8) | raw[i + 1] for i in range(0, len(raw), 2)]


class HostSpiClient:
    """Register, FIFO, and IMEM client built over a single CS_N transaction callback.

    xfer(tx_bytes) must drive CS_N low, clock out tx_bytes in SPI Mode 0 while
    sampling MISO, release CS_N high, and return bytes of equal length.
    """

    def __init__(self, xfer: Callable[[bytes], bytes]):
        self._xfer = xfer

    def _call(self, tx: bytes) -> bytes:
        rx = bytes(self._xfer(tx))
        if len(rx) != len(tx):
            raise ValueError(f"xfer returned {len(rx)} bytes, expected {len(tx)}")
        return rx

    def wr_regs(self, addr: int, data: Sequence[int] | bytes) -> None:
        self._call(pkt_wr_regs(addr, data))

    def wr_reg(self, addr: int, val: int) -> None:
        self.wr_regs(addr, (val,))

    def wr_reg_map(self, regs: dict[int, int]) -> None:
        for addr in sorted(regs):
            self.wr_reg(addr, regs[addr])

    def rd_regs(self, addr: int, count: int = 1) -> bytes:
        return self._call(pkt_rd_regs(addr, count))[2:]

    def rd_reg(self, addr: int) -> int:
        return self.rd_regs(addr, 1)[0]

    def wr_tx_fifo(self, data: Sequence[int] | bytes) -> None:
        self._call(pkt_wr_tx_fifo(data))

    def rd_rx_fifo(self, count: int = 1) -> bytes:
        return self._call(pkt_rd_rx_fifo(count))[2:]

    def wr_imem(self, addr: int, words: Sequence[int]) -> None:
        self._call(pkt_wr_imem(addr, words))

    def rd_imem(self, addr: int, count: int = 1) -> list[int]:
        return unpack_imem(self._call(pkt_rd_imem(addr, count))[2:])

    def cmd(self, mask: int) -> None:
        self.wr_reg(REG["CMD"], mask)

    def start(self) -> None:
        self.cmd(CMD_START)

    def stop(self) -> None:
        self.cmd(CMD_STOP)

    def soft_reset(self) -> None:
        self.cmd(CMD_SOFT_RST)

    def clear_fifos(self, tx: bool = True, rx: bool = True) -> None:
        mask = (CMD_CLR_TX if tx else 0) | (CMD_CLR_RX if rx else 0)
        if mask:
            self.cmd(mask)

    def read_status(self) -> int:
        return self.rd_reg(REG["STATUS"])

    def read_flags(self) -> int:
        return self.rd_reg(REG["FLAGS"])

    def clear_flags(self, mask: int = 0xFF) -> None:
        self.wr_reg(REG["FLAGS"], mask)

    def read_fifo_level(self) -> tuple[int, int]:
        """Return (tx_count, rx_count)."""
        val = self.rd_reg(REG["FIFO_LEVEL"])
        return val & 0x0F, (val >> 4) & 0x0F

    def read_crc(self) -> int:
        lo, hi = self.rd_regs(REG["CRC_RES_LO"], 2)
        return lo | (hi << 8)


def _self_test() -> None:
    # Exact packet checks matching tb/tb_pe_host_spi.v and tb/tb_project.v
    assert pkt_wr_regs(0x00, [0x11, 0x22, 0x33]) == bytes([0x00, 0x11, 0x22, 0x33])
    assert pkt_rd_regs(0x1F, 3) == bytes([0x9F, 0x00, 0x00, 0x00, 0x00])
    assert pkt_wr_tx_fifo([0xDE, 0xAD, 0xBE]) == bytes([0x20, 0xDE, 0xAD, 0xBE])
    assert pkt_rd_rx_fifo(1) == bytes([0xA0, 0x00, 0x00])
    assert pkt_wr_imem(42, [0x3374]) == bytes([0x6A, 0x33, 0x74])
    assert pkt_rd_imem(3, 1) == bytes([0xC3, 0x00, 0x00, 0x00])

    # Tiny mock mirroring src/pe_host_spi.v transaction rules
    regs = bytearray(32)
    imem = [0] * 64
    tx_fifo = bytearray()
    rx_fifo = bytearray([0x12, 0x34, 0x56])

    def mock_xfer(tx: bytes) -> bytes:
        rx = bytearray(len(tx))
        hdr = tx[0]
        rw = (hdr >> 7) & 1
        is_imem = (hdr >> 6) & 1
        is_fifo = (not is_imem) and bool((hdr >> 5) & 1)
        addr = (hdr & 0x3F) if is_imem else (hdr & 0x1F)
        imem_hi = True
        hi_buf = 0

        if rw == 0:
            for b in tx[1:]:
                if is_imem:
                    if imem_hi:
                        hi_buf = b
                        imem_hi = False
                    else:
                        imem[addr] = (hi_buf << 8) | b
                        addr = (addr + 1) & 0x3F
                        imem_hi = True
                elif is_fifo:
                    tx_fifo.append(b)
                else:
                    regs[addr] = b
                    addr = (addr + 1) & 0x1F
        else:
            for i in range(2, len(tx)):
                if is_imem:
                    rx[i] = ((imem[addr] >> 8) & 0xFF) if imem_hi else (imem[addr] & 0xFF)
                    if imem_hi:
                        imem_hi = False
                    else:
                        imem_hi = True
                        addr = (addr + 1) & 0x3F
                elif is_fifo:
                    rx[i] = rx_fifo.pop(0) if rx_fifo else 0
                else:
                    rx[i] = regs[addr]
                    addr = (addr + 1) & 0x1F
        return bytes(rx)

    client = HostSpiClient(mock_xfer)
    client.wr_regs(0x1F, [0x7E, 0x11, 0x22])
    assert client.rd_regs(0x1F, 3) == bytes([0x7E, 0x11, 0x22])
    assert regs[0x1F] == 0x7E and regs[0x00] == 0x11 and regs[0x01] == 0x22

    client.wr_tx_fifo([0xA5, 0x5A])
    assert bytes(tx_fifo) == bytes([0xA5, 0x5A])
    assert client.rd_rx_fifo(1) == bytes([0x12])
    assert client.rd_rx_fifo(2) == bytes([0x34, 0x56])

    client.wr_imem(0, [0x7100, 0x1A01, 0x4000, 0x3B70])
    assert client.rd_imem(0, 4) == [0x7100, 0x1A01, 0x4000, 0x3B70]
    client.wr_imem(63, [0x1234, 0x5678])
    assert imem[63] == 0x1234 and imem[0] == 0x5678

    regs[REG["FIFO_LEVEL"]] = 0x32
    assert client.read_fifo_level() == (2, 3)
    regs[REG["CRC_RES_LO"]] = 0xB1
    regs[REG["CRC_RES_HI"]] = 0x29
    assert client.read_crc() == 0x29B1

    print("PASS: all sw/host_spi.py packet and client checks passed!")


if __name__ == "__main__":
    _self_test()
