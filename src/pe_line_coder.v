/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Line coder / decoder and bit stuffer / de-stuffer.
 * Matches register LINE_CFG (0x0B):
 *   [1:0] mode:      00=NRZ, 01=NRZI, 10=Manchester (IEEE 802.3), 11=raw bypass
 *   [2]   invert:    1=invert wire level (ignored in raw bypass)
 *   [3]   stuff_en:  1=enable bit stuffing/de-stuffing (NRZ/NRZI only)
 *   [6:4] stuff_len: max consecutive '1's before stuffed '0' minus 1 (1..8)
 *   [7]   nrzi_init: initial/idle NRZI level loaded on rst_n or clear
 */

`default_nettype none

module pe_line_coder (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,         // 1-tick strobe (CLR_STUFF / start of frame)
    input  wire [1:0] mode,
    input  wire       invert,
    input  wire       stuff_en,
    input  wire [2:0] stuff_len,
    input  wire       nrzi_init,

    // Transmit side (connects to pe_shifter -> pin_out_reg)
    input  wire       tx_step,       // 1-tick strobe when launching a TX bit / half-bit
    input  wire       tx_bit_in,     // Next serial data bit from shifter
    input  wire       tx_half_sel,   // Manchester phase: 0=first half, 1=second half
    output wire       tx_stuff_req,  // 1=insert stuffed '0' this slot (hold shifter)
    output reg        tx_bit_out,    // Encoded level ready to latch into pin_out_reg

    // Receive side (connects from pe_sync -> pe_shifter)
    input  wire       rx_step,       // 1-tick strobe when sampling an RX bit / half-bit
    input  wire       rx_bit_in,     // Synchronized wire bit from pe_sync
    input  wire       rx_half_sel,   // Manchester phase: 0=first half, 1=second half
    output reg        rx_bit_out,    // Decoded data bit for shifter
    output reg        rx_bit_valid,  // 1=rx_bit_out holds a real data bit
    output wire       rx_stuff_skip, // 1=current RX slot is a stuffed bit slot
    output reg        rx_stuff_err,  // 1-tick pulse: missing stuffed '0' (run violation)
    output reg        rx_manch_err   // 1-tick pulse: no mid-bit Manchester transition
);

    localparam [1:0] MODE_NRZ    = 2'b00;
    localparam [1:0] MODE_NRZI   = 2'b01;
    localparam [1:0] MODE_MANCH  = 2'b10;

    reg       tx_nrzi_state;
    reg [3:0] tx_ones_cnt;

    reg       rx_nrzi_prev;
    reg       rx_manch_first;
    reg [3:0] rx_ones_cnt;

    // 4-bit run limit holds values 1..8 cleanly (stuff_len=4 -> 5 ones, 5 -> 6 ones).
    wire [3:0] run_lim      = {1'b0, stuff_len} + 4'd1;
    wire       stuff_active = stuff_en && ((mode == MODE_NRZ) || (mode == MODE_NRZI));

    // ---- Transmit combinational encode ----
    assign tx_stuff_req = stuff_active && (tx_ones_cnt == run_lim);
    wire   tx_data_eff  = tx_stuff_req ? 1'b0 : tx_bit_in;
    wire   tx_nrzi_next = tx_nrzi_state ^ ~tx_data_eff;  // '0' flips, '1' holds

    always @(*) begin
        case (mode)
            MODE_NRZ:    tx_bit_out = tx_data_eff ^ invert;
            MODE_NRZI:   tx_bit_out = tx_nrzi_next ^ invert;
            MODE_MANCH:  tx_bit_out = (~(tx_bit_in ^ tx_half_sel)) ^ invert;
            default:     tx_bit_out = tx_bit_in;  // MODE_BYPASS: raw untouched
        endcase
    end

    // ---- Receive combinational decode ----
    wire rx_adj      = rx_bit_in ^ invert;
    wire rx_nrzi_dec = ~(rx_adj ^ rx_nrzi_prev);
    wire rx_manch_ok = (rx_adj != rx_manch_first);

    assign rx_stuff_skip = stuff_active && (rx_ones_cnt == run_lim);

    always @(*) begin
        case (mode)
            MODE_NRZ: begin
                rx_bit_out   = rx_adj;
                rx_bit_valid = !rx_stuff_skip;
            end
            MODE_NRZI: begin
                rx_bit_out   = rx_nrzi_dec;
                rx_bit_valid = !rx_stuff_skip;
            end
            MODE_MANCH: begin
                // On IEEE 802.3 Manchester, the second half matches the data bit.
                rx_bit_out   = rx_adj;
                rx_bit_valid = rx_half_sel && rx_manch_ok;
            end
            default: begin
                rx_bit_out   = rx_bit_in;  // MODE_BYPASS: raw untouched
                rx_bit_valid = 1'b1;
            end
        endcase
    end

    // ---- Registered state and 1-tick error strobes ----
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            tx_nrzi_state  <= nrzi_init;
            tx_ones_cnt    <= 4'd0;
            rx_nrzi_prev   <= nrzi_init;
            rx_manch_first <= 1'b0;
            rx_ones_cnt    <= 4'd0;
            rx_stuff_err   <= 1'b0;
            rx_manch_err   <= 1'b0;
        end else begin
            rx_stuff_err <= 1'b0;
            rx_manch_err <= 1'b0;

            // Update transmit state on each launched bit.
            if (tx_step) begin
                if (mode == MODE_NRZI) begin
                    tx_nrzi_state <= tx_nrzi_next;
                end

                if (stuff_active) begin
                    if (tx_stuff_req || !tx_bit_in) begin
                        tx_ones_cnt <= 4'd0;
                    end else begin
                        tx_ones_cnt <= tx_ones_cnt + 4'd1;
                    end
                end
            end

            // Update receive state on each sampled bit / half-bit.
            if (rx_step) begin
                if (mode == MODE_NRZI) begin
                    rx_nrzi_prev <= rx_adj;
                end

                if (mode == MODE_MANCH) begin
                    if (!rx_half_sel) begin
                        rx_manch_first <= rx_adj;
                    end else if (!rx_manch_ok) begin
                        rx_manch_err <= 1'b1;
                    end
                end

                if (stuff_active) begin
                    if (rx_stuff_skip) begin
                        // Expect a stuffed '0'; flag an error if a '1' arrives.
                        rx_ones_cnt <= 4'd0;
                        if (rx_bit_out) begin
                            rx_stuff_err <= 1'b1;
                        end
                    end else if (!rx_bit_out) begin
                        rx_ones_cnt <= 4'd0;
                    end else begin
                        rx_ones_cnt <= rx_ones_cnt + 4'd1;
                    end
                end
            end
        end
    end

endmodule
