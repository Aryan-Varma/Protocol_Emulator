/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synchronous circular FIFO buffer (flip-flop storage, no SRAM).
 * First-Word Fall-Through (FWFT): rd_data presents the front byte whenever
 * !empty, so the reader can capture it on the same clock tick.
 */

`default_nettype none

module pe_fifo #(
    parameter integer DATA_W = 8,
    parameter integer ADDR_W = 3   // >= 2; buffer depth is 2**ADDR_W (default 8)
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear,    // 1-tick strobe to empty the buffer
    input  wire              wr_en,    // Push wr_data when !full
    input  wire [DATA_W-1:0] wr_data,
    input  wire              rd_en,    // Pop front byte when !empty
    output wire [DATA_W-1:0] rd_data,  // Front byte (0 when empty)
    output wire              full,
    output wire              empty,
    output wire [ADDR_W:0]   count     // 0 to DEPTH (4 bits when ADDR_W=3)
);

    localparam integer DEPTH = (1 << ADDR_W);

    // Pre-sized constants keep bit widths exact for strict linting.
    localparam [ADDR_W-1:0] PTR_ONE   = {{(ADDR_W-1){1'b0}}, 1'b1};
    localparam [ADDR_W:0]   CNT_ZERO  = {(ADDR_W+1){1'b0}};
    localparam [ADDR_W:0]   CNT_ONE   = {{ADDR_W{1'b0}}, 1'b1};
    localparam [ADDR_W:0]   DEPTH_VAL = {1'b1, {ADDR_W{1'b0}}};

    // Flip-flop array + circular pointers + occupancy counter.
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;
    reg [ADDR_W:0]   cnt;

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            cnt    <= CNT_ZERO;
        end else begin
            if (do_wr) begin
                mem[wr_ptr] <= wr_data;
                wr_ptr      <= wr_ptr + PTR_ONE;
            end

            if (do_rd) begin
                rd_ptr <= rd_ptr + PTR_ONE;
            end

            case ({do_wr, do_rd})
                2'b10:   cnt <= cnt + CNT_ONE;
                2'b01:   cnt <= cnt - CNT_ONE;
                default: cnt <= cnt;
            endcase
        end
    end

    assign empty   = (cnt == CNT_ZERO);
    assign full    = (cnt == DEPTH_VAL);
    assign count   = cnt;
    assign rd_data = empty ? {DATA_W{1'b0}} : mem[rd_ptr];

endmodule
