# Pmod & External Hardware Assumptions

This ASIC is a **digital-only** Tiny Tapeout design (IHP 130nm CMOS5L, **3.3 V I/O**, **1.2 V core**).
Anything requiring analog circuitry, voltage conversion, differential signaling, or external pull-up resistors lives **off-chip** on a Pmod or test bench.

## 1. Power & Voltage Rules
- All 24 user pins (`ui_in[7:0]`, `uo_out[7:0]`, `uio[7:0]`) operate at **3.3 V CMOS logic**.
- Do **not** connect 5 V or negative-voltage devices directly to the chip; place an external level shifter on the Pmod first.
- Keep jumper wires short to reduce stray capacitance and keep round-trip delays inside the 60 MHz timing budget.

## 2. Host Link (RP2350 Demo Board — No Pmod Required)
| Tiny Tapeout Pin | Signal | Direction | Assumption |
| :--- | :--- | :--- | :--- |
| `ui_in[0]` | `HOST_CS_N` | In | Active-low chip select from RP2350 (3.3 V) |
| `ui_in[1]` | `HOST_SCK` | In | Sampled SPI-style clock (~5 MHz target; kept well below 60 MHz `clk`) |
| `ui_in[2]` | `HOST_MOSI` | In | Host-to-chip data (3.3 V) |
| `uo_out[0]` | `HOST_MISO` | Out | Chip-to-host data (3.3 V) |
| `uo_out[1]` | `HOST_IRQ` | Out | Active-high interrupt/alert to RP2350 |
| `uo_out[2]` | `STAT_BUSY` | Out | High while script runs; optional LED or scope probe |

## 3. Protocol Pins & Bench Conventions
| Tiny Tapeout Pin | Signal | Direction | Typical Off-Chip Hardware |
| :--- | :--- | :--- | :--- |
| `uio[7:0]` | `PROTO_IO[7:0]` | Bidir | All 8 pins are identical in silicon. Suggested bench wiring: removable **~2.2 kΩ–4.7 kΩ pull-up resistors to 3.3 V** on `uio[1:0]` for open-drain buses (e.g., I2C `SDA`/`SCL`), left open for push-pull buses (e.g., SPI). |
| `ui_in[7:3]` | `PROTO_IN[4:0]` | In | Direct 3.3 V logic inputs (e.g., UART RX, SPI MISO, triggers). Optional ~22–100 Ω series damping resistors. |
| `uo_out[7:3]` | `PROTO_OUT[4:0]` | Out | Direct 3.3 V push-pull outputs (e.g., UART TX, SPI CS, debug markers). Optional ~22–100 Ω series damping resistors. |

## 4. Reset / Idle Safety
- After `rst_n`, all `uio_oe` bits default to `0` (listen-only) and the engine stays halted (`STAT_BUSY = 0`), preventing bus fights with external devices during reload.

## 5. Out-of-Scope Electrical Layers (Need an External Transceiver)
Our chip emulates **digital framing, timing, line coding, and error checks**. Physical-layer conversion for these protocols requires an external Pmod IC:
- **5 V / 1.8 V targets:** bidirectional level shifter
- **Differential buses (RS-485, CAN, LVDS):** external line transceiver
- **Analog / RF / high-speed PHYs (e.g., Ethernet transformers, USB analog pull-ups/termination):** dedicated PHY or resistor network

## 6. Reference Base Speed Targets (at 60 MHz Core Clock)
- **UART:** 115.2 kbit/s – 1 Mbit/s
- **I2C:** 100 kHz / 400 kHz (requires external pull-ups)
- **SPI:** up to ~5 MHz (limited by Tiny Tapeout ~10 ns pad/mux round trip + 2-FF input synchronizer + PCB wires)
