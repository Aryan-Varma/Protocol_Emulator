/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bit-serial Parity and programmable 8/16-bit CRC helper.
 * Processes one bit whenever bit_en is asserted (typically by pe_shifter).
 *   - Parity: tracks running XOR of bits; parity_bit gives TX check bit,
 *             parity_err flags RX mismatch after data + parity bit pass through.
 *   - CRC:    supports 8-bit or 16-bit width, custom polynomial and init seed,
 *             and normal (MSB-first) or reflected (LSB-first) processing.
 */

`default_nettype none

module pe_crc_parity (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr_parity,  // 1-tick strobe: reset parity accumulator to 0
    input  wire        clr_crc,     // 1-tick strobe: load crc_init into CRC register
    input  wire        bit_en,      // 1-tick strobe: feed data_bit into active checkers
    input  wire        data_bit,    // Serial bit from shifter (TX or RX)
    input  wire        parity_en,   // Enable parity checker/generator
    input  wire        parity_odd,  // 0 = even parity, 1 = odd parity
    input  wire        crc_en,      // Enable CRC engine
    input  wire        crc_16,      // 0 = 8-bit CRC, 1 = 16-bit CRC
    input  wire        crc_ref,     // 0 = normal (MSB-first), 1 = reflected (LSB-first)
    input  wire [15:0] crc_poly,    // Polynomial in normal form (low byte used in 8-bit mode)
    input  wire [15:0] crc_init,    // Starting seed (low byte used in 8-bit mode)
    output wire        parity_bit,  // Parity bit to append on TX
    output wire        parity_err,  // 1 if parity check fails after data + parity bit
    output wire [15:0] crc_res,     // Live CRC result (upper byte 0 in 8-bit mode)
    output wire        crc_zero     // 1 when active CRC result equals 0 (valid residual)
);

    reg        parity_acc;
    reg [15:0] crc_reg;

    // Bit-reversed polynomials for reflected (LSB-first) CRCs (pure wiring, 0 gates).
    wire [7:0] poly_rev8 = {
        crc_poly[0], crc_poly[1], crc_poly[2], crc_poly[3],
        crc_poly[4], crc_poly[5], crc_poly[6], crc_poly[7]
    };

    wire [15:0] poly_rev16 = {
        crc_poly[0],  crc_poly[1],  crc_poly[2],  crc_poly[3],
        crc_poly[4],  crc_poly[5],  crc_poly[6],  crc_poly[7],
        crc_poly[8],  crc_poly[9],  crc_poly[10], crc_poly[11],
        crc_poly[12], crc_poly[13], crc_poly[14], crc_poly[15]
    };

    // Next-state CRC candidates (all 16 bits wide).
    wire        fb_16_norm   = crc_reg[15] ^ data_bit;
    wire [15:0] next_16_norm = {crc_reg[14:0], 1'b0} ^ (fb_16_norm ? crc_poly : 16'd0);

    wire        fb_16_ref    = crc_reg[0] ^ data_bit;
    wire [15:0] next_16_ref  = {1'b0, crc_reg[15:1]} ^ (fb_16_ref ? poly_rev16 : 16'd0);

    wire        fb_8_norm    = crc_reg[7] ^ data_bit;
    wire [15:0] next_8_norm  = {8'd0, {crc_reg[6:0], 1'b0} ^ (fb_8_norm ? crc_poly[7:0] : 8'd0)};

    wire        fb_8_ref     = crc_reg[0] ^ data_bit;
    wire [15:0] next_8_ref   = {8'd0, {1'b0, crc_reg[7:1]} ^ (fb_8_ref ? poly_rev8 : 8'd0)};

    reg [15:0] crc_next;
    always @(*) begin
        case ({crc_16, crc_ref})
            2'b00:   crc_next = next_8_norm;
            2'b01:   crc_next = next_8_ref;
            2'b10:   crc_next = next_16_norm;
            default: crc_next = next_16_ref;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            parity_acc <= 1'b0;
            crc_reg    <= 16'd0;
        end else begin
            // Parity path (clr_parity wins if asserted with bit_en).
            if (clr_parity) begin
                parity_acc <= 1'b0;
            end else if (bit_en && parity_en) begin
                parity_acc <= parity_acc ^ data_bit;
            end

            // CRC path (clr_crc wins if asserted with bit_en).
            if (clr_crc) begin
                crc_reg <= crc_16 ? crc_init : {8'd0, crc_init[7:0]};
            end else if (bit_en && crc_en) begin
                crc_reg <= crc_next;
            end
        end
    end

    // One shared XOR identity handles both TX generation and RX checking:
    //   even (parity_odd=0): TX appends parity_acc; RX wants total XOR == 0.
    //   odd  (parity_odd=1): TX appends ~parity_acc; RX wants total XOR == 1.
    wire parity_val = parity_odd ? ~parity_acc : parity_acc;

    assign parity_bit = parity_val;
    assign parity_err = parity_en && parity_val;
    assign crc_res    = crc_reg;
    assign crc_zero   = crc_16 ? (crc_reg == 16'd0) : (crc_reg[7:0] == 8'd0);

endmodule
