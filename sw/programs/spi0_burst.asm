; SPI Mode 0 variable-length full-duplex burst (1..8 bytes) with CRC-8/SMBUS
; Keeps CS_N (PROTO_OUT[0]) low across all queued TX FIFO bytes.
; Config: pe_config.spi0_duplex_crc8_regs() (sclk=uio[1], mosi=uio[0], miso=uio[2])

        CTRL  CLR_CRC
        SET   PROTO_OUT CLR 0x01      ; assert CS_N low
byte_loop:
        FIFO  TX_SHF                  ; pop next byte -> shifter
        SHIFT DUPLEX 8 CLK CHK        ; 8 bits MSB-first, drive SCLK, feed CRC
        FIFO  SHF_RX                  ; push received byte -> RX FIFO
        BR    !TX_E byte_loop         ; repeat while TX FIFO is non-empty
        SET   PROTO_OUT SET 0x01      ; release CS_N high
        HALT  DONE
