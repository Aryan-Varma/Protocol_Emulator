; UART 8N1 RX (receives LOOP_INIT + 1 bytes into RX FIFO; default 1 byte)
; Config: SHIFT_CFG=0x01 (LSB-first), LINE_CFG=0x00 (NRZ),
;         PIN_CFG_RX=0xF2 (rx=uio[2], no clk), PIN_OE_INIT=0x00 (listen-only),
;         DIV_INT/DIV_FRAC/SAMPLE_CFG from pe_config.calc_uart(baud, 16).
; Sets FRAMING_ERR (FLAGS[6] = 0x40) if STOP bit samples low at 9.5 bit times.

rx_loop:
        WAIT  UIO2 F                  ; wait for falling edge of START bit
        CTRL  RST_DIV                 ; align 16x oversampler to START edge
        DELAY 8 PACE                  ; advance to 0.5 bit (midpoint of START)
        BR    RX_LIVE rx_loop         ; reject false glitch if line bounced high
        DELAY 8 PACE                  ; finish START bit (1.0 bit total)
        SHIFT RX 8 OS                 ; sample D0..D7 at 1.5..8.5 bits (LSB-first)
        FIFO  SHF_RX                  ; push captured byte -> RX FIFO
        DELAY 16 PACE                 ; advance to 9.5 bits (midpoint of STOP)
        BR    RX_LIVE stop_ok         ; STOP bit should be high (1)
        FLAG  SET 0x40                ; set FRAMING_ERR (FLAGS[6])
stop_ok:
        LOOP  rx_loop                 ; receive LOOP_INIT + 1 bytes total
        HALT  DONE
