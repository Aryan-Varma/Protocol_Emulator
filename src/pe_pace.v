/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Fractional pace maker and oversampler.
 * Converts the 60 MHz system clock into registered 1-tick enable strobes:
 *   - pace_tick:   average period = (div_int + 1) + (div_frac / 256) clocks
 *   - sample_tick: midpoint of each (os_cfg + 1) pace-tick bit window
 *   - bit_tick:    end of each (os_cfg + 1) pace-tick bit window
 */

`default_nettype none

module pe_pace (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,           // Run divider when 1; pause counters when 0
    input  wire        rst_div,      // 1-tick strobe: reload phase to 0 (align to start bit)
    input  wire [15:0] div_int,      // Integer divider (base period = div_int + 1 clocks)
    input  wire [7:0]  div_frac,     // Fractional nudge (div_frac / 256 extra clock avg)
    input  wire [3:0]  os_cfg,       // Oversample ticks per bit minus 1 (0..15 -> 1..16 ticks)
    output reg         pace_tick,    // 1-clock pulse every pace interval
    output reg         sample_tick,  // 1-clock pulse at midpoint of bit window
    output reg         bit_tick      // 1-clock pulse at end of bit window
);

    // 17-bit countdown safely holds div_int=65535 plus a +1 fractional carry.
    reg [16:0] int_cnt;
    reg [7:0]  frac_acc;
    reg [3:0]  os_cnt;

    wire [8:0]  frac_sum   = {1'b0, frac_acc} + {1'b0, div_frac};
    wire [16:0] reload_val = {1'b0, div_int} + {16'd0, frac_sum[8]};
    wire        tick_hit   = (int_cnt == 17'd0);
    wire [3:0]  mid_idx    = {1'b0, os_cfg[3:1]};

    always @(posedge clk) begin
        if (!rst_n) begin
            int_cnt     <= 17'd0;
            frac_acc    <= 8'd0;
            os_cnt      <= 4'd0;
            pace_tick   <= 1'b0;
            sample_tick <= 1'b0;
            bit_tick    <= 1'b0;
        end else if (rst_div) begin
            int_cnt     <= {1'b0, div_int};
            frac_acc    <= 8'd0;
            os_cnt      <= 4'd0;
            pace_tick   <= 1'b0;
            sample_tick <= 1'b0;
            bit_tick    <= 1'b0;
        end else begin
            pace_tick   <= 1'b0;
            sample_tick <= 1'b0;
            bit_tick    <= 1'b0;

            if (en) begin
                if (tick_hit) begin
                    pace_tick <= 1'b1;
                    frac_acc  <= frac_sum[7:0];
                    int_cnt   <= reload_val;

                    if (os_cnt == mid_idx) begin
                        sample_tick <= 1'b1;
                    end

                    if (os_cnt == os_cfg) begin
                        bit_tick <= 1'b1;
                        os_cnt   <= 4'd0;
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end else begin
                    int_cnt <= int_cnt - 17'd1;
                end
            end
        end
    end

endmodule
