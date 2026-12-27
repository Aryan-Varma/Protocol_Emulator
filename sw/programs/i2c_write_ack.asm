; I2C Open-Drain Master Write + ACK check (sends 1..8 queued TX FIFO bytes)
; Config: SHIFT_CFG=0x00 (MSB-first, CPOL=0, CPHA=0), LINE_CFG=0x00 (NRZ),
;         PIN_CFG_TX=0x10 (SCL=uio[1], SDA=uio[0]),
;         PIN_CFG_RX=0x10 (sclk_in=uio[1] stretch, rx=uio[0] ACK),
;         PIN_OUT_INIT=0x00, PIN_OE_INIT=0x00 (external pull-ups required!),
;         DIV_INT/DIV_FRAC from pe_config.calc_i2c(scl_hz); optional rx_delay in SAMPLE_CFG[7:4].
; Sets USER_FLAG (FLAGS[7] = 0x80) on NACK and always finishes with a clean STOP.

        SET   UIO_OE SET 0x01         ; START: pull SDA low while SCL is released high
        DELAY 1 PACE                  ; tHD;STA hold (half SCL period)
        SET   UIO_OE SET 0x02         ; pull SCL low
        DELAY 1 PACE                  ; tLOW prep before MSB
byte_loop:
        FIFO  TX_SHF                  ; pop next byte (7-bit addr+W, then data)
        SHIFT TX 8 CLK OD             ; 8 bits MSB-first, open-drain + stretch-aware
        SET   UIO_OE CLR 0x01         ; release SDA so slave can drive ACK/NACK
        SHIFT RX 1 CLK OD             ; 9th SCL pulse, sample ACK(0)/NACK(1)
        BR    LAST_RX i2c_nack        ; branch on NACK (SDA=1)
        BR    !TX_E byte_loop         ; send next queued byte if TX FIFO non-empty
        BR    ALWAYS i2c_stop         ; all bytes ACKed -> send STOP
i2c_nack:
        FLAG  SET 0x80                ; record NACK in USER_FLAG (FLAGS[7])
i2c_stop:
        SET   UIO_OE SET 0x01         ; pull SDA low while SCL is low
        DELAY 1 PACE                  ; half-period low
        SET   UIO_OE CLR 0x02         ; release SCL high (SDA still low)
        DELAY 1 PACE                  ; tSU;STO hold
        SET   UIO_OE CLR 0x01         ; STOP: release SDA high while SCL is high
        DELAY 1 PACE                  ; tBUF bus-free time
        HALT  DONE
