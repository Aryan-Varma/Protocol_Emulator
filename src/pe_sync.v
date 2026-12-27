/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Input synchronizer (2-FF) + configurable glitch filter + edge detector.
 * Turns raw external pins into clean single-clock-domain signals.
 */

`default_nettype none

module pe_sync #(
    parameter integer WIDTH = 1
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] in_raw,     // Raw pin from Tiny Tapeout mux/pad
    input  wire [1:0]       filt_len,   // 0=off, 1=2 ticks, 2=3 ticks, 3=4 ticks
    output wire [WIDTH-1:0] out_clean,  // Synchronized (+ optionally filtered) level
    output wire [WIDTH-1:0] out_rise,   // 1-tick pulse on 0 -> 1 edge
    output wire [WIDTH-1:0] out_fall    // 1-tick pulse on 1 -> 0 edge
);

    // Two flip-flops in series absorb asynchronous timing transitions.
    reg [WIDTH-1:0] ff1;
    reg [WIDTH-1:0] ff2;

    // Glitch filter state per pin bit.
    reg [WIDTH-1:0] filt_state;
    reg [1:0]       match_cnt [0:WIDTH-1];

    // Previous output sample used to spot edges.
    reg [WIDTH-1:0] prev_clean;

    // Bypass glitch filter completely when filt_len == 0 (no extra tick added).
    wire [WIDTH-1:0] stage_out = (filt_len == 2'd0) ? ff2 : filt_state;

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            ff1        <= {WIDTH{1'b0}};
            ff2        <= {WIDTH{1'b0}};
            filt_state <= {WIDTH{1'b0}};
            prev_clean <= {WIDTH{1'b0}};
            for (i = 0; i < WIDTH; i = i + 1) begin
                match_cnt[i] <= 2'd0;
            end
        end else begin
            ff1 <= in_raw;
            ff2 <= ff1;

            for (i = 0; i < WIDTH; i = i + 1) begin
                if (filt_len == 2'd0) begin
                    // Track ff2 quietly so turning the filter on later won't glitch.
                    filt_state[i] <= ff2[i];
                    match_cnt[i]  <= 2'd0;
                end else if (ff2[i] == filt_state[i]) begin
                    // Matches current clean state: reset noise counter.
                    match_cnt[i] <= 2'd0;
                end else begin
                    // Differs: wait until it holds steady for (filt_len + 1) ticks.
                    if (match_cnt[i] >= filt_len) begin
                        filt_state[i] <= ff2[i];
                        match_cnt[i]  <= 2'd0;
                    end else begin
                        match_cnt[i] <= match_cnt[i] + 2'd1;
                    end
                end
            end

            prev_clean <= stage_out;
        end
    end

    assign out_clean = stage_out;
    assign out_rise  =  stage_out & ~prev_clean;
    assign out_fall  = ~stage_out &  prev_clean;

endmodule
