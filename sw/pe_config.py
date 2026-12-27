#!/usr/bin/env python3
"""
Timing divider calculator and register config helpers for the
Hybrid Protocol Emulator ASIC (60 MHz single clock domain).
Matches src/pe_pace.v and src/pe_regfile_imem.v.
"""

from dataclasses import dataclass

DEFAULT_CLK_HZ = 60_000_000

# Register map (0x00..0x1A) matching src/pe_regfile_imem.v
REG = {
    "CMD":          0x00,
    "STATUS":       0x01,  # RO
    "FLAGS":        0x02,  # W1C
    "IRQ_MASK":     0x03,
    "FIFO_LEVEL":   0x04,  # RO: {rx_count[3:0], tx_count[3:0]}
    "PC_READ":      0x05,  # RO
    "DIV_INT_LO":   0x06,
    "DIV_INT_HI":   0x07,
    "DIV_FRAC":     0x08,
    "SAMPLE_CFG":   0x09,  # [3:0] os_cfg, [7:4] rx_delay
    "SHIFT_CFG":    0x0A,  # [0]lsb [1]cpol [2]cpha [3]tx_idle [4]dup [5]drv_tx_rx
    "LINE_CFG":     0x0B,  # [1:0]mode [2]inv [3]stuff_en [6:4]stuff_len [7]nrzi_init
    "CHECK_CFG":    0x0C,  # [0]p_en [1]p_odd [2]c_en [3]c_16 [4]c_ref
    "CRC_POLY_LO":  0x0D,
    "CRC_POLY_HI":  0x0E,
    "CRC_INIT_LO":  0x0F,
    "CRC_INIT_HI":  0x10,
    "CRC_RES_LO":   0x11,  # RO
    "CRC_RES_HI":   0x12,  # RO
    "PIN_CFG_TX":   0x13,  # [3:0] tx_sel, [7:4] sclk_sel
    "PIN_CFG_RX":   0x14,  # [3:0] rx_sel, [7:4] sclk_in_sel
    "FIFO_POLICY":  0x15,  # [0]tx_stall [1]rx_stall [2]irq_rx_ne [3]irq_tx_lo
    "LOOP_INIT":    0x16,
    "FILT_CFG":     0x17,  # [1:0] glitch filter length
    "PIN_OUT_INIT": 0x18,
    "PIN_OE_INIT":  0x19,
    "PIN_MON_IO":   0x1A,  # RO
}

# CMD (0x00) bits
CMD_START    = 1 << 0
CMD_STOP     = 1 << 1
CMD_SOFT_RST = 1 << 2
CMD_CLR_TX   = 1 << 3
CMD_CLR_RX   = 1 << 4

# FLAGS (0x02) / IRQ_MASK (0x03) bits
FLAG_DONE        = 1 << 0
FLAG_TIMEOUT     = 1 << 1
FLAG_TX_UNDER    = 1 << 2
FLAG_RX_OVER     = 1 << 3
FLAG_PARITY_ERR  = 1 << 4
FLAG_CRC_ERR     = 1 << 5
FLAG_FRAMING_ERR = 1 << 6
FLAG_USER        = 1 << 7

# Pin selector codes (0..7 = uio[7:0], 8..12 = PROTO_OUT/IN[4:0], 15 = disabled)
PIN_UIO = tuple(range(8))
PIN_PROTO = tuple(range(8, 13))
PIN_NONE = 15


@dataclass(frozen=True)
class PaceResult:
    div_int: int
    div_frac: int
    os_cfg: int
    actual_pace_hz: float
    actual_rate_hz: float
    err_pct: float

    @property
    def div_int_lo(self) -> int:
        return self.div_int & 0xFF

    @property
    def div_int_hi(self) -> int:
        return (self.div_int >> 8) & 0xFF


def _check_range(val: int, lo: int, hi: int, name: str) -> None:
    if not (lo <= val <= hi):
        raise ValueError(f"{name}={val} out of range [{lo}..{hi}]")


def calc_pace(pace_hz: float, clk_hz: float = DEFAULT_CLK_HZ, os_cfg: int = 0) -> PaceResult:
    """Compute DIV_INT and DIV_FRAC for a target pace_tick frequency."""
    if pace_hz <= 0 or clk_hz <= 0:
        raise ValueError("pace_hz and clk_hz must be positive")
    _check_range(os_cfg, 0, 15, "os_cfg")

    ideal_period = clk_hz / pace_hz
    if ideal_period < 1.0:
        raise ValueError(f"Requested pace_hz={pace_hz} exceeds clk_hz={clk_hz}")

    # Scale fractional excess into 1/256-clock units; divmod carries 256 -> div_int+1
    units = round((ideal_period - 1.0) * 256.0)
    div_int, div_frac = divmod(units, 256)
    _check_range(div_int, 0, 65535, "div_int")

    actual_period = (div_int + 1) + (div_frac / 256.0)
    actual_pace_hz = clk_hz / actual_period
    err_pct = 100.0 * (actual_pace_hz - pace_hz) / pace_hz
    return PaceResult(div_int, div_frac, os_cfg, actual_pace_hz, actual_pace_hz, err_pct)


def calc_spi(sclk_hz: float, clk_hz: float = DEFAULT_CLK_HZ) -> PaceResult:
    """SPI clock divider (2 pace ticks per SCLK cycle)."""
    res = calc_pace(2.0 * sclk_hz, clk_hz=clk_hz, os_cfg=0)
    actual_sclk = res.actual_pace_hz / 2.0
    err_pct = 100.0 * (actual_sclk - sclk_hz) / sclk_hz
    return PaceResult(res.div_int, res.div_frac, 0, res.actual_pace_hz, actual_sclk, err_pct)


def calc_i2c(scl_hz: float, clk_hz: float = DEFAULT_CLK_HZ, ticks_per_scl: int = 2) -> PaceResult:
    """I2C clock divider (default 2 pace ticks per SCL cycle)."""
    if ticks_per_scl < 2:
        raise ValueError("ticks_per_scl must be >= 2")
    res = calc_pace(ticks_per_scl * scl_hz, clk_hz=clk_hz, os_cfg=0)
    actual_scl = res.actual_pace_hz / ticks_per_scl
    err_pct = 100.0 * (actual_scl - scl_hz) / scl_hz
    return PaceResult(res.div_int, res.div_frac, 0, res.actual_pace_hz, actual_scl, err_pct)


def calc_uart(baud: float, oversample: int = 16, clk_hz: float = DEFAULT_CLK_HZ) -> PaceResult:
    """UART divider with oversample ticks per bit (1..16 -> os_cfg = 0..15)."""
    _check_range(oversample, 1, 16, "oversample")
    res = calc_pace(oversample * baud, clk_hz=clk_hz, os_cfg=oversample - 1)
    actual_baud = res.actual_pace_hz / oversample
    err_pct = 100.0 * (actual_baud - baud) / baud
    return PaceResult(res.div_int, res.div_frac, oversample - 1, res.actual_pace_hz, actual_baud, err_pct)


def pack_sample_cfg(os_cfg: int = 0, rx_delay: int = 0) -> int:
    _check_range(os_cfg, 0, 15, "os_cfg")
    _check_range(rx_delay, 0, 15, "rx_delay")
    return ((rx_delay & 0xF) << 4) | (os_cfg & 0xF)


def pack_shift_cfg(
    lsb_first: bool = False,
    cpol: bool = False,
    cpha: bool = False,
    tx_idle: bool = False,
    duplex_en: bool = False,
    drive_tx_on_rx: bool = False,
) -> int:
    return (
        (int(lsb_first) << 0)
        | (int(cpol) << 1)
        | (int(cpha) << 2)
        | (int(tx_idle) << 3)
        | (int(duplex_en) << 4)
        | (int(drive_tx_on_rx) << 5)
    )


def pack_line_cfg(
    mode: int = 0,
    invert: bool = False,
    stuff_en: bool = False,
    stuff_len: int = 0,
    nrzi_init: bool = False,
) -> int:
    _check_range(mode, 0, 3, "mode")
    _check_range(stuff_len, 0, 7, "stuff_len")
    return (
        (mode & 0x3)
        | (int(invert) << 2)
        | (int(stuff_en) << 3)
        | ((stuff_len & 0x7) << 4)
        | (int(nrzi_init) << 7)
    )


def pack_check_cfg(
    parity_en: bool = False,
    parity_odd: bool = False,
    crc_en: bool = False,
    crc_16: bool = False,
    crc_ref: bool = False,
) -> int:
    return (
        (int(parity_en) << 0)
        | (int(parity_odd) << 1)
        | (int(crc_en) << 2)
        | (int(crc_16) << 3)
        | (int(crc_ref) << 4)
    )


def pack_pin_cfg(data_sel: int, clk_sel: int = PIN_NONE) -> int:
    _check_range(data_sel, 0, 15, "data_sel")
    _check_range(clk_sel, 0, 15, "clk_sel")
    return ((clk_sel & 0xF) << 4) | (data_sel & 0xF)


def pack_fifo_policy(
    tx_stall_en: bool = True,
    rx_stall_en: bool = False,
    irq_on_rx_ne: bool = False,
    irq_on_tx_lo: bool = False,
) -> int:
    return (
        (int(tx_stall_en) << 0)
        | (int(rx_stall_en) << 1)
        | (int(irq_on_rx_ne) << 2)
        | (int(irq_on_tx_lo) << 3)
    )


def pace_regs(res: PaceResult, rx_delay: int = 0) -> dict[int, int]:
    return {
        REG["DIV_INT_LO"]: res.div_int_lo,
        REG["DIV_INT_HI"]: res.div_int_hi,
        REG["DIV_FRAC"]:   res.div_frac,
        REG["SAMPLE_CFG"]: pack_sample_cfg(res.os_cfg, rx_delay),
    }


def spi0_duplex_crc8_regs(sclk_hz: float = 5_000_000) -> dict[int, int]:
    """Register preset matching tb/tb_project.v (SPI Mode 0 + CRC-8/SMBUS)."""
    p = calc_spi(sclk_hz)
    return {
        REG["IRQ_MASK"]:    FLAG_DONE,
        REG["DIV_INT_LO"]:  p.div_int_lo,
        REG["DIV_INT_HI"]:  p.div_int_hi,
        REG["DIV_FRAC"]:    p.div_frac,
        REG["CHECK_CFG"]:   pack_check_cfg(crc_en=True),
        REG["CRC_POLY_LO"]: 0x07,
        REG["CRC_POLY_HI"]: 0x00,
        REG["PIN_CFG_TX"]:  pack_pin_cfg(data_sel=PIN_UIO[0], clk_sel=PIN_UIO[1]),
        REG["PIN_CFG_RX"]:  pack_pin_cfg(data_sel=PIN_UIO[2], clk_sel=PIN_UIO[1]),
        REG["PIN_OE_INIT"]: 0x03,
    }


def _self_test() -> None:
    rows = [
        ("SPI  10 MHz",       calc_spi(10_000_000)),
        ("SPI   5 MHz",       calc_spi(5_000_000)),
        ("SPI   1 MHz",       calc_spi(1_000_000)),
        ("I2C 400 kHz (2t)",  calc_i2c(400_000)),
        ("I2C 100 kHz (2t)",  calc_i2c(100_000)),
        ("UART   9600 (16x)", calc_uart(9_600, 16)),
        ("UART 115200 (16x)", calc_uart(115_200, 16)),
        ("UART  1 Mbps(16x)", calc_uart(1_000_000, 16)),
        ("UART  2 Mbps(16x)", calc_uart(2_000_000, 16)),
    ]

    print(f"{'Profile':<18} {'DIV_INT':>7} {'DIV_FRAC':>10} {'OS':>3} {'Actual Hz':>12} {'Err %':>9}")
    print("-" * 64)
    for name, r in rows:
        print(
            f"{name:<18} {r.div_int:>7d} 0x{r.div_frac:02X} ({r.div_frac:>3d}) "
            f"{r.os_cfg:>3d} {r.actual_rate_hz:>12.2f} {r.err_pct:>+8.4f}%"
        )

    # Exact verification checks
    assert (calc_spi(5_000_000).div_int, calc_spi(5_000_000).div_frac) == (5, 0)
    assert (calc_i2c(400_000).div_int, calc_i2c(400_000).div_frac) == (74, 0)
    assert (calc_i2c(100_000).div_int, calc_i2c(100_000).div_frac) == (299, 0)
    u115 = calc_uart(115_200, 16)
    assert (u115.div_int, u115.div_frac, u115.os_cfg) == (31, 0x8D, 15)
    u1m = calc_uart(1_000_000, 16)
    assert (u1m.div_int, u1m.div_frac, u1m.os_cfg) == (2, 0xC0, 15)
    u96 = calc_uart(9_600, 16)
    assert (u96.div_int, u96.div_frac, u96.os_cfg) == (389, 0xA0, 15)

    # Rounding carry check: 32.999 clocks rounds cleanly to (div_int=32, div_frac=0)
    carry = calc_pace(DEFAULT_CLK_HZ / 32.999)
    assert (carry.div_int, carry.div_frac) == (32, 0)

    # Preset check against tb/tb_project.v
    preset = spi0_duplex_crc8_regs()
    assert preset[REG["DIV_INT_LO"]] == 0x05
    assert preset[REG["CHECK_CFG"]] == 0x04
    assert preset[REG["CRC_POLY_LO"]] == 0x07
    assert preset[REG["PIN_CFG_TX"]] == 0x10
    assert preset[REG["PIN_CFG_RX"]] == 0x12
    assert preset[REG["PIN_OE_INIT"]] == 0x03

    print("\nPASS: all sw/pe_config.py divider and preset checks passed!")


if __name__ == "__main__":
    _self_test()
