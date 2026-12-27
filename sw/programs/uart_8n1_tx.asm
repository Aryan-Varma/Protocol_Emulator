; UART 8N1 TX (variable length: drains TX FIFO, then halts DONE)
; Config: SHIFT_CFG=0x01 (LSB-first), LINE_CFG=0x00 (NRZ),
;         PIN_CFG_TX=0xF0 (tx=uio[0], no clk), PIN_OUT_INIT=0x01, PIN_OE_INIT=0x01,
;         DIV_INT/DIV_FRAC/SAMPLE_CFG from pe_config.calc_uart(baud, 16).
; Note: Keeping base_uio_out[0]=0 gives a clean START->D0 edge; if D7=1,
;       uio_out[0] dips low for 2 clk (~33 ns @ 60 MHz) before STOP goes high.

tx_loop:
        FIFO  TX_SHF                  ; load next TX byte (stalls idle-high if empty)
        SET   UIO_OUT CLR 0x01        ; drive START bit (0)
        CTRL  RST_DIV                 ; align 16x pace counter to START edge
        DELAY 16 PACE                 ; hold START bit (16 ticks = 1 bit)
        SHIFT TX 8 OS                 ; transmit D0..D7 LSB-first (16 ticks/bit)
        SET   UIO_OUT SET 0x01        ; drive STOP bit (1)
        DELAY 16 PACE                 ; hold STOP bit (16 ticks = 1 bit)
        BR    !TX_E tx_loop           ; transmit next byte if queued
        HALT  DONE
