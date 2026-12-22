# Protocol Emulator ASIC — Architecture Specification (v1.0)

Target: **Jane Street x Tiny Tapeout Protocol Emulator Competition**  
Process / Footprint: **IHP 130nm CMOS5L**, **8x4 tiles** (~1.00 mm²), **3.3 V I/O**, **1.2 V core**  
Top Module: `tt_um_protocol_emulator_aryan_varma`  
Target Clock: **60 MHz** (~16.67 ns period; single clock domain on `clk`)

---

## 1. Architecture Summary
- **Microarchitecture:** Option 3 — **Hybrid** (tiny 16-bit instruction runner + dedicated hardware helper blocks).
- **On-Chip Storage:** **Flip-flops only** (no SRAM macro):
  - Instruction memory: **64 lines x 16 bits** (~1,024 FFs)
  - TX FIFO: **8 bytes** (~64 FFs)
  - RX FIFO: **8 bytes** (~64 FFs)
  - Helpers, timers, sync, pins, and config registers: ~250–350 FFs
  - Rough total: **~1,400–1,500 FFs** (actual area to be verified in Yosys/LibreLane)
- **External Hardware Assumptions:** See `pmod/README.md`.

---

## 2. 24-Pin Map
All outputs come from flip-flops (`pin_out_reg` / `pin_oe_reg`). All inputs pass through 2-FF synchronizers (`FF1 -> FF2`) before internal logic reads them.

| Pin(s) | Signal | Direction | Role |
| :--- | :--- | :--- | :--- |
| `ui_in[0]` | `HOST_CS_N` | In | Active-low chip select from RP2350 |
| `ui_in[1]` | `HOST_SCK` | In | Sampled SPI Mode 0 clock (~5 MHz target; not an internal clock) |
| `ui_in[2]` | `HOST_MOSI` | In | Host-to-chip data |
| `ui_in[7:3]` | `PROTO_IN[4:0]` | In | Protocol inputs (e.g., UART RX, SPI MISO, trigger) |
| `uo_out[0]` | `HOST_MISO` | Out | Chip-to-host data |
| `uo_out[1]` | `HOST_IRQ` | Out | Active-high alert to RP2350 |
| `uo_out[2]` | `STAT_BUSY` | Out | `1` while script runs, `0` when halted |
| `uo_out[7:3]` | `PROTO_OUT[4:0]` | Out | Push-pull protocol outputs (e.g., UART TX, SPI CS) |
| `uio[7:0]` | `PROTO_IO[7:0]` | Bidir | 8 identical two-way pins (individual `out` and `oe` FFs) |

System pins (outside the 24 user pins): `clk`, `rst_n` (active-low reset), `ena`.  
After `rst_n`: engine stays halted (`STAT_BUSY = 0`) and all `uio_oe` bits default to `0` (listen-only).

---

## 3. Timing Budget & Reference Speeds (60 MHz)
- **Internal STA:** `t_clk->q + t_logic + t_wire <= ~16.67 ns - t_setup`
- **External round trip (e.g., SPI `SCLK` out -> `MISO` back):**
  - `t_total = t_clk->q + t_pad/mux (~10 ns est.) + t_wires + t_ext + t_setup`
  - Earliest safe read tick: `N_safe = ceil(t_total / 16.67 ns) + 1` (the `+1` waits for `FF2`)
  - Half-cycle read limit: `f_max = 60 MHz / (2 * N_safe)`
- **Reference base targets:** UART 115.2 kbit/s – 1 Mbit/s, I2C 100/400 kHz (external pull-ups), SPI up to ~5 MHz, `HOST_SCK` ~5 MHz.

---

## 4. Host Message Frame (SPI Mode 0)
- `HOST_CS_N = 0` starts a message; `HOST_CS_N = 1` ends it and resets the host parser to idle.
- **Byte 1 (Header Byte):**
  - `[7]` `RW`: `0` = Write, `1` = Read
  - `[6]` `IS_IMEM`: `1` = Instruction Memory (`[5:0]` = line `0–63`, 2 bytes per line, high byte first); `0` = Register or FIFO
  - `[5]` `IS_FIFO` (when `IS_IMEM = 0`): `0` = Register (`[4:0]` = addr `0x00–0x1F`), `1` = FIFO (`[4:0]` ignored)
  - Multi-byte bursts auto-increment the target address (or repeat FIFO push/pop).
- **Read Turnaround:** Every Read message inserts **1 dummy byte** after the header so the sampled host bridge has time to fetch the data before shifting it onto `HOST_MISO`.
- **Examples:** `0x00` write reg `0x00`; `0x81` read `STATUS`; `0x20` write TX FIFO; `0xA0` read RX FIFO; `0x40` write IMEM from line `0`; `0x6A` write IMEM line `42`; `0xC0` read IMEM from line `0`.

---

## 5. Register Map (`0x00`–`0x1F`, 8-bit)

| Addr | Name | Access | Description |
| :--- | :--- | :--- | :--- |
| `0x00` | `CMD` | W | Strobe bits (write `1`): `[0]` `START`, `[1]` `STOP`, `[2]` `SOFT_RESET`, `[3]` `CLR_TX`, `[4]` `CLR_RX` |
| `0x01` | `STATUS` | R | Live: `[0]` `BUSY`, `[1]` `HALTED`, `[2]` `TX_EMPTY`, `[3]` `TX_FULL`, `[4]` `RX_EMPTY`, `[5]` `RX_FULL`, `[6]` `IRQ_PENDING`, `[7]` `ERR_ANY` |
| `0x02` | `FLAGS` | R / W1C | Sticky latches: `[0]` `DONE`, `[1]` `TIMEOUT`, `[2]` `TX_UNDERFLOW`, `[3]` `RX_OVERFLOW`, `[4]` `PARITY_ERR`, `[5]` `CRC_ERR`, `[6]` `FRAMING_ERR`, `[7]` `USER_FLAG` |
| `0x03` | `IRQ_MASK` | R/W | Enables which `FLAGS` bits assert `HOST_IRQ` |
| `0x04` | `FIFO_LEVEL` | R | `[7:4]` RX count (`0–8`), `[3:0]` TX count (`0–8`) |
| `0x05` | `PC_READ` | R | Current instruction line (`0–63`) |
| `0x06`–`0x07` | `DIV_INT_LO/HI` | R/W | 16-bit pace-maker integer divider |
| `0x08` | `DIV_FRAC` | R/W | 8-bit fractional divider nudge |
| `0x09` | `SAMPLE_CFG` | R/W | `[3:0]` ticks per bit (oversampling), `[7:4]` RX sample delay ticks |
| `0x0A` | `SHIFT_CFG` | R/W | Bit order (LSB/MSB), idle polarity, clock edge/phase, duplex enable |
| `0x0B` | `LINE_CFG` | R/W | Line coding (`NRZ`, `NRZI`, `Manchester`, invert) + bit-stuffing enable/run length |
| `0x0C` | `CHECK_CFG` | R/W | Parity enable (even/odd), CRC enable, CRC width (8/16-bit), bit reflection |
| `0x0D`–`0x0E` | `CRC_POLY_LO/HI` | R/W | Custom CRC polynomial |
| `0x0F`–`0x10` | `CRC_INIT_LO/HI` | R/W | Starting CRC seed |
| `0x11`–`0x12` | `CRC_RES_LO/HI` | R | Live CRC register readout |
| `0x13`–`0x14` | `PIN_CFG_TX/RX` | R/W | Pin routing selectors for shifter TX, RX, and SCLK |
| `0x15` | `FIFO_POLICY` | R/W | `[0]` `TX_STALL_EN` (default `1`), `[1]` `RX_STALL_EN` (default `0`), `[2]` `IRQ_ON_RX_NE`, `[3]` `IRQ_ON_TX_LOW` |
| `0x16` | `LOOP_INIT` | R/W | Starting repeat count for `LOOP` |
| `0x17` | `FILT_CFG` | R/W | Input glitch-filter length (off / 2 / 3 / 4 matching ticks) |
| `0x18` | `PIN_OUT_INIT` | R/W | Safe starting output values for `uio[7:0]` |
| `0x19` | `PIN_OE_INIT` | R/W | Safe starting direction bits (`0`=in, `1`=out) for `uio[7:0]` |
| `0x1A` | `PIN_MON_IO` | R | Live synchronized reading of `uio_in[7:0]` |
| `0x1B`–`0x1F` | *Spare* | — | Reserved |

*(W1C = Write-1-to-Clear.)*

---

## 6. 16-Bit Instruction Set (`[15:12]` = Opcode, `10–15` Spare)

| Op | Name | `[11:0]` Bitfields | Behavior |
| :--- | :--- | :--- | :--- |
| `0000` (`0`) | `DELAY` | `[11]` `CLK_SEL`, `[10:0]` `COUNT` | Wait `COUNT + 1` ticks (`1–2048`). `CLK_SEL=0`: pace tick; `1`: raw 60 MHz `clk`. |
| `0001` (`1`) | `SET` | `[11:10]` `BANK`, `[9:8]` `OP`, `[7:0]` `VAL` | `BANK`: `00`=`uio_out`, `01`=`uio_oe`, `10`=`PROTO_OUT[4:0]`, `11`=spare. `OP`: `00`=assign, `01`=set 1s, `10`=clear to 0, `11`=toggle. |
| `0010` (`2`) | `WAIT` | `[11:8]` `SRC`, `[7:6]` `MODE`, `[5]` `TOUT_EN`, `[4:0]` `TOUT_VAL` | `SRC`: `0–7`=`uio_in`, `8–12`=`PROTO_IN`, `13`=`TX_NOT_EMPTY`, `14`=`RX_NOT_FULL`, `15`=`PACE_TICK`. `MODE`: `00`=low, `01`=high, `10`=rise, `11`=fall. Timeout: `(TOUT_VAL+1)*8` pace ticks. |
| `0011` (`3`) | `SHIFT` | `[11:10]` `DIR`, `[9]` `DRV_CLK`, `[8]` `USE_CHK`, `[7:4]` `CNT`, `[3]` `OVERSAMP`, `[2]` `OPEN_DRN`, `[1:0]` `00` | `DIR`: `00`=TX, `01`=RX, `10`=duplex. Moves `CNT+1` bits (`1–16`). `OPEN_DRN=1`: drive `0`, release (`oe=0`) for `1`. |
| `0100` (`4`) | `FIFO` | `[11:10]` `OP`, `[9:8]` `00`, `[7:0]` `IMM` | `OP`: `00`=TX->shifter, `01`=shifter->RX, `10`=load `IMM`->shifter, `11`=spare. |
| `0101` (`5`) | `LOOP` | `[11:7]` `00000`, `[6]` `RELOAD`, `[5:0]` `TARGET` | If `loop_cnt > 0`: decrement and jump to `TARGET`. Else advance (`RELOAD=1` refills from `0x16`). |
| `0110` (`6`) | `BR` | `[11:8]` `COND`, `[7]` `INV`, `[6]` `0`, `[5:0]` `TARGET` | `COND`: `0`=always, `1`=`TX_EMPTY`, `2`=`TX_FULL`, `3`=`RX_EMPTY`, `4`=`RX_FULL`, `5`=`TIMEOUT`, `6`=`PARITY_ERR`, `7`=`CRC_ZERO`, `8`=`LAST_RX_BIT`, `9`=`RX_PIN_LIVE`, `10`=`USER_FLAG`. `INV=1` flips condition. |
| `0111` (`7`) | `CTRL` | `[11:8]` `ACTION`, `[7:0]` `IMM` | `0`=NOP, `1`=`CLR_CRC`, `2`=`CLR_PARITY`, `3`=`CHK_PARITY`, `4`=`CHK_CRC`, `5`=`RST_DIV`, `6`=`LOAD_LOOP_REG`, `7`=`CLR_TIMEOUT`, `8`=`FLUSH_SHIFTER`, `9`=`CLR_STUFF`, `10`=`LOAD_LOOP_IMM`. |
| `1000` (`8`) | `FLAG` | `[11:8]` `OP`, `[7:0]` `MASK` | `OP=0000`: set `FLAGS` bits; `OP=0001`: clear `FLAGS` bits. |
| `1001` (`9`) | `HALT` | `[11]` `SET_DONE`, `[10:0]` `0` | Stops engine (`running <= 0`), holds pins steady; `SET_DONE=1` latches `FLAGS[0]`. |

### Encoding Sanity Examples
- Pull SPI `CS` low (`PROTO_OUT[0]`): `0x1A01` (`SET`, `BANK=10`, `OP=10`, `VAL=0x01`)
- Transmit 8 bits in I2C open-drain with checks: `0x3374` (`SHIFT`, `DIR=00`, `DRV_CLK=1`, `USE_CHK=1`, `CNT=7`, `OVERSAMP=0`, `OPEN_DRN=1`)
