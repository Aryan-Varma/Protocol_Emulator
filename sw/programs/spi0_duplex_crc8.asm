; SPI Mode 0 full-duplex 1-byte transfer with CRC-8/SMBUS
; Matches tb/tb_project.v word-for-word

        CTRL  CLR_CRC
        SET   PROTO_OUT CLR 0x01      ; assert CS_N low
        FIFO  TX_SHF                  ; pop TX FIFO -> shifter
        SHIFT DUPLEX 8 CLK CHK        ; 8 bits, drive SCLK, feed CRC helper
        FIFO  SHF_RX                  ; push received byte -> RX FIFO
        SET   PROTO_OUT SET 0x01      ; release CS_N high
        HALT  DONE
