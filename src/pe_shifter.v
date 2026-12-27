/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Parallel <-> Serial Shift Engine (TX, RX, Full-Duplex).
 * Supports:
 *   - 1 to 16 bits (cmd_cnt + 1), LSB-first or MSB-first
 *   - Clocked mode (drv_clk=1): SPI Modes 0-3 (CPOL/CPHA) & I2C open-drain
 *     with automatic clock-stretch pause when slave holds sclk_in low
 *   - Async mode (drv_clk=0): UART (oversamp=1), NRZI/bit-stuff, Manchester
 *   - RX sample delay (0..15 raw clk ticks) to absorb pad/mux + 2-FF latency
 *   - Registered TX/SCLK outputs and output-enables (no 1-tick wire glitches)
 *
 * Note: For full-duplex (DIR=10), chk_data_bit feeds TX bits; for RX-only
 * (DIR=01), it feeds decoded RX bits.
 */

`default_nettype none

module pe_shifter (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,           // 1-tick strobe: abort active shift, release oe
    input  wire        start,           // 1-tick strobe: start SHIFT instruction
    input  wire        load_en,         // 1-tick strobe: load tx_sr[7:0] from load_data
    input  wire [7:0]  load_data,       // Byte from TX FIFO or FIFO IMM

    // SHIFT instruction fields
    input  wire [1:0]  cmd_dir,         // 00=TX, 01=RX, 10=full-duplex
    input  wire        cmd_drv_clk,     // 1=toggle SCLK, 0=async (no SCLK)
    input  wire        cmd_use_chk,     // 1=pulse chk_bit_en on real data bits
    input  wire [3:0]  cmd_cnt,         // Bit count minus 1 (0..15 -> 1..16 bits)
    input  wire        cmd_oversamp,    // 1=use bit_tick/sample_tick, 0=use pace_tick
    input  wire        cmd_open_drn,    // 1=open-drain TX & SCLK (0 drives, 1 releases)

    // Config registers (SHIFT_CFG 0x0A, SAMPLE_CFG[7:4] 0x09, LINE_CFG[1:0] 0x0B)
    input  wire        lsb_first,       // 0=MSB-first, 1=LSB-first
    input  wire        cpol,            // Idle SCLK level (0 or 1)
    input  wire        cpha,            // 0=sample leading / launch trailing, 1=reverse
    input  wire        duplex_en,       // 1=also shift RX during DIR=00 TX
    input  wire        drive_tx_on_rx,  // 1=keep TX oe asserted during RX-only
    input  wire [3:0]  rx_delay,        // Extra raw clk ticks after sample edge (0..15)
    input  wire [1:0]  lc_mode,         // LINE_CFG[1:0] (2'b10 = Manchester)

    // Timing strobes from pe_pace
    input  wire        pace_tick,
    input  wire        sample_tick,
    input  wire        bit_tick,

    // Synchronized external clock pin (for I2C clock-stretch detection)
    input  wire        sclk_in,

    // Handshake with pe_line_coder
    output reg         lc_tx_step,
    output wire        lc_tx_bit_in,
    output reg         lc_tx_half_sel,
    input  wire        lc_tx_stuff_req,
    input  wire        lc_tx_bit_out,

    output reg         lc_rx_step,
    output reg         lc_rx_half_sel,
    input  wire        lc_rx_bit_out,
    input  wire        lc_rx_bit_valid,
    input  wire        lc_rx_stuff_skip,

    // Handshake with pe_crc_parity
    output reg         chk_bit_en,
    output reg         chk_data_bit,

    // Registered pin drive (muxed into pin_out_reg / pin_oe_reg in pe_core)
    output reg         tx_out,
    output reg         tx_oe,
    output wire        tx_active,
    output reg         sclk_out,
    output reg         sclk_oe,
    output wire        sclk_active,

    // Status and captured data
    output reg         busy,
    output reg         done,            // 1-tick pulse when SHIFT completes
    output wire [7:0]  rx_data,
    output wire [15:0] rx_word,
    output reg         last_rx_bit
);

    // Shift registers & bit-index counters
    reg [15:0] tx_sr;
    reg [15:0] rx_sr;
    reg [3:0]  tx_idx;
    reg [3:0]  rx_idx;
    reg [3:0]  tx_left;
    reg [3:0]  rx_left;

    // Latched command options for the active SHIFT
    reg [1:0]  r_dir;
    reg        r_drv_clk;
    reg        r_use_chk;
    reg        r_oversamp;
    reg        r_open_drn;
    reg        r_do_tx;
    reg        r_do_rx;

    // Engine progress flags
    reg        phase;           // Clocked mode: 0=wait leading edge, 1=wait trailing edge
    reg        sclk_level;      // Logical SCLK level (before open-drain mapping)
    reg        tx_last_hold;    // Async TX: holding final bit for 1 full period
    reg        tx_done;
    reg        rx_done;
    reg        clk_done;
    reg        rx_dly_pending;
    reg [3:0]  rx_dly_cnt;

    wire       is_start      = start && !busy;
    wire       is_manch      = (lc_mode == 2'b10);
    wire       start_do_tx   = (cmd_dir == 2'b00) || (cmd_dir == 2'b10);
    wire       start_do_rx   = (cmd_dir == 2'b01) || (cmd_dir == 2'b10) ||
                               ((cmd_dir == 2'b00) && duplex_en);

    wire [1:0] eff_dir       = is_start ? cmd_dir      : r_dir;
    wire       eff_use_chk   = is_start ? cmd_use_chk  : r_use_chk;
    wire       eff_open_drn  = is_start ? cmd_open_drn : r_open_drn;
    wire [3:0] eff_tx_idx    = is_start ? (lsb_first ? 4'd0 : cmd_cnt) : tx_idx;

    wire       tx_tick       = r_oversamp ? bit_tick    : pace_tick;
    wire       rx_tick       = r_oversamp ? sample_tick : pace_tick;

    // Clock-stretch: pause pace_tick while open-drain SCLK is released high but held low externally.
    wire       sclk_stretch  = r_open_drn && r_drv_clk && sclk_level && !sclk_in;
    wire       eff_pace_tick = pace_tick && !sclk_stretch;

    assign lc_tx_bit_in = tx_sr[eff_tx_idx];
    assign tx_active    = (busy && r_do_tx) || (is_start && start_do_tx);
    assign sclk_active  = (busy && r_drv_clk) || (is_start && cmd_drv_clk);
    assign rx_data      = rx_sr[7:0];
    assign rx_word      = rx_sr;

    // Combinational event planner (drives line coder, CRC/parity, and next-state flags).
    reg tx_fire;
    reg tx_real_bit;
    reg rx_sample_req;
    reg rx_sample_fire;
    reg rx_real_bit;
    reg next_sclk_lvl;
    reg next_phase;
    reg next_tx_done;
    reg next_rx_done;
    reg next_tx_last_hold;
    reg next_rx_dly_pending;
    reg next_clk_done;
    reg finish_now;

    always @(*) begin
        tx_fire             = 1'b0;
        tx_real_bit         = 1'b0;
        rx_sample_req       = 1'b0;
        rx_sample_fire      = 1'b0;
        rx_real_bit         = 1'b0;
        lc_tx_step          = 1'b0;
        lc_rx_step          = 1'b0;
        chk_bit_en          = 1'b0;
        chk_data_bit        = 1'b0;

        next_sclk_lvl       = sclk_level;
        next_phase          = phase;
        next_tx_done        = tx_done;
        next_rx_done        = rx_done;
        next_tx_last_hold   = tx_last_hold;
        next_rx_dly_pending = rx_dly_pending;
        next_clk_done       = clk_done;
        finish_now          = 1'b0;

        if (is_start) begin
            next_tx_done        = !start_do_tx;
            next_rx_done        = !start_do_rx;
            next_tx_last_hold   = 1'b0;
            next_rx_dly_pending = 1'b0;
            next_clk_done       = !cmd_drv_clk;
            next_phase          = 1'b0;
            next_sclk_lvl       = cmd_drv_clk ? cpol : sclk_level;

            // Pre-launch bit 0 on start for CPHA=0 clocked TX and for async TX.
            if (start_do_tx && (!cmd_drv_clk || !cpha)) begin
                tx_fire = 1'b1;
                if (!lc_tx_stuff_req && (!is_manch)) begin
                    tx_real_bit = 1'b1;
                    if (cmd_cnt == 4'd0) begin
                        if (cmd_drv_clk) begin
                            next_tx_done = 1'b1;
                        end else begin
                            next_tx_last_hold = 1'b1;
                        end
                    end
                end
            end
        end else if (busy) begin
            // 1. Decide whether a TX launch or RX sample request occurs this tick.
            if (r_drv_clk) begin
                if (eff_pace_tick && !clk_done) begin
                    if (!phase) begin
                        next_sclk_lvl = ~cpol;
                        next_phase    = 1'b1;
                        if (cpha && r_do_tx && !tx_done)  tx_fire       = 1'b1;
                        if (!cpha && r_do_rx && !rx_done) rx_sample_req = 1'b1;
                    end else begin
                        next_sclk_lvl = cpol;
                        next_phase    = 1'b0;
                        if (!cpha && r_do_tx && !tx_done) tx_fire       = 1'b1;
                        if (cpha && r_do_rx && !rx_done)  rx_sample_req = 1'b1;
                    end
                end
            end else begin
                if (tx_tick && r_do_tx && !tx_done) begin
                    if (tx_last_hold) begin
                        next_tx_last_hold = 1'b0;
                        next_tx_done      = 1'b1;
                    end else begin
                        tx_fire = 1'b1;
                    end
                end
                if (rx_tick && r_do_rx && !rx_done && !rx_dly_pending) begin
                    rx_sample_req = 1'b1;
                end
            end

            // 2. Compute TX progress flags when a bit or half-bit launches.
            if (tx_fire && !lc_tx_stuff_req) begin
                if (is_manch) begin
                    if (lc_tx_half_sel) begin
                        tx_real_bit = 1'b1;
                        if (tx_left == 4'd0) begin
                            if (r_drv_clk) begin
                                next_tx_done = 1'b1;
                            end else begin
                                next_tx_last_hold = 1'b1;
                            end
                        end
                    end
                end else begin
                    tx_real_bit = 1'b1;
                    if (tx_left == 4'd0) begin
                        if (r_drv_clk) begin
                            next_tx_done = 1'b1;
                        end else begin
                            next_tx_last_hold = 1'b1;
                        end
                    end
                end
            end

            // 3. Apply optional RX sample delay (raw 60 MHz clocks).
            if (rx_sample_req) begin
                if (rx_delay == 4'd0) begin
                    rx_sample_fire = 1'b1;
                end else begin
                    next_rx_dly_pending = 1'b1;
                end
            end else if (rx_dly_pending && (rx_dly_cnt == 4'd0)) begin
                rx_sample_fire      = 1'b1;
                next_rx_dly_pending = 1'b0;
            end

            // 4. Compute RX progress flags on actual sample edge.
            if (rx_sample_fire && !lc_rx_stuff_skip) begin
                if (is_manch) begin
                    if (lc_rx_half_sel) begin
                        if (lc_rx_bit_valid) begin
                            rx_real_bit = 1'b1;
                        end
                        if (rx_left == 4'd0) begin
                            next_rx_done = 1'b1;
                        end
                    end
                end else if (lc_rx_bit_valid) begin
                    rx_real_bit = 1'b1;
                    if (rx_left == 4'd0) begin
                        next_rx_done = 1'b1;
                    end
                end
            end

            // 5. Clocked mode finishes on a trailing edge once TX & RX are done (or RX delay pending).
            if (r_drv_clk && eff_pace_tick && phase && !clk_done) begin
                if (tx_done && (next_rx_done || next_rx_dly_pending)) begin
                    next_clk_done = 1'b1;
                end
            end

            if (next_clk_done && next_tx_done && next_rx_done && !next_rx_dly_pending) begin
                finish_now = 1'b1;
            end
        end

        // Line-coder & CRC/parity strobes
        lc_tx_step = tx_fire;
        lc_rx_step = rx_sample_fire;

        if (eff_dir == 2'b01) begin
            chk_bit_en   = eff_use_chk && rx_real_bit;
            chk_data_bit = lc_rx_bit_out;
        end else begin
            chk_bit_en   = eff_use_chk && tx_real_bit;
            chk_data_bit = lc_tx_bit_in;
        end
    end

    // Registered state, shift registers, and pin flip-flops.
    always @(posedge clk) begin
        if (!rst_n) begin
            tx_sr          <= 16'd0;
            rx_sr          <= 16'd0;
            tx_idx         <= 4'd0;
            rx_idx         <= 4'd0;
            tx_left        <= 4'd0;
            rx_left        <= 4'd0;
            r_dir          <= 2'b00;
            r_drv_clk      <= 1'b0;
            r_use_chk      <= 1'b0;
            r_oversamp     <= 1'b0;
            r_open_drn     <= 1'b0;
            r_do_tx        <= 1'b0;
            r_do_rx        <= 1'b0;
            phase          <= 1'b0;
            sclk_level     <= 1'b0;
            tx_last_hold   <= 1'b0;
            tx_done        <= 1'b0;
            rx_done        <= 1'b0;
            clk_done       <= 1'b0;
            rx_dly_pending <= 1'b0;
            rx_dly_cnt     <= 4'd0;
            lc_tx_half_sel <= 1'b0;
            lc_rx_half_sel <= 1'b0;
            tx_out         <= 1'b0;
            tx_oe          <= 1'b0;
            sclk_out       <= 1'b0;
            sclk_oe        <= 1'b0;
            busy           <= 1'b0;
            done           <= 1'b0;
            last_rx_bit    <= 1'b0;
        end else if (flush) begin
            busy           <= 1'b0;
            done           <= 1'b0;
            phase          <= 1'b0;
            tx_last_hold   <= 1'b0;
            tx_done        <= 1'b0;
            rx_done        <= 1'b0;
            clk_done       <= 1'b0;
            rx_dly_pending <= 1'b0;
            rx_dly_cnt     <= 4'd0;
            lc_tx_half_sel <= 1'b0;
            lc_rx_half_sel <= 1'b0;
            tx_oe          <= 1'b0;
            sclk_oe        <= 1'b0;
        end else begin
            done <= 1'b0;

            if (load_en) begin
                tx_sr <= {8'd0, load_data};
            end

            if (is_start) begin
                busy           <= 1'b1;
                r_dir          <= cmd_dir;
                r_drv_clk      <= cmd_drv_clk;
                r_use_chk      <= cmd_use_chk;
                r_oversamp     <= cmd_oversamp;
                r_open_drn     <= cmd_open_drn;
                r_do_tx        <= start_do_tx;
                r_do_rx        <= start_do_rx;
                phase          <= next_phase;
                sclk_level     <= next_sclk_lvl;
                tx_last_hold   <= next_tx_last_hold;
                tx_done        <= next_tx_done;
                rx_done        <= next_rx_done;
                clk_done       <= next_clk_done;
                rx_dly_pending <= 1'b0;
                rx_dly_cnt     <= 4'd0;
                lc_rx_half_sel <= 1'b0;
                rx_idx         <= lsb_first ? 4'd0 : cmd_cnt;
                rx_left        <= cmd_cnt;

                // Release TX during RX-only unless drive_tx_on_rx is set.
                if (!start_do_tx && !drive_tx_on_rx) begin
                    tx_oe <= 1'b0;
                end

                if (cmd_drv_clk) begin
                    sclk_out <= cmd_open_drn ? 1'b0 : cpol;
                    sclk_oe  <= cmd_open_drn ? ~cpol : 1'b1;
                end

                if (tx_fire) begin
                    tx_out <= eff_open_drn ? 1'b0 : lc_tx_bit_out;
                    tx_oe  <= eff_open_drn ? ~lc_tx_bit_out : 1'b1;

                    if (is_manch) begin
                        lc_tx_half_sel <= 1'b1;
                        tx_idx         <= lsb_first ? 4'd0 : cmd_cnt;
                        tx_left        <= cmd_cnt;
                    end else begin
                        lc_tx_half_sel <= 1'b0;
                        if (!lc_tx_stuff_req && (cmd_cnt != 4'd0)) begin
                            tx_idx  <= lsb_first ? 4'd1 : (cmd_cnt - 4'd1);
                            tx_left <= cmd_cnt - 4'd1;
                        end else begin
                            tx_idx  <= lsb_first ? 4'd0 : cmd_cnt;
                            tx_left <= cmd_cnt;
                        end
                    end
                end else begin
                    lc_tx_half_sel <= 1'b0;
                    tx_idx         <= lsb_first ? 4'd0 : cmd_cnt;
                    tx_left        <= cmd_cnt;
                end
            end else if (busy) begin
                phase          <= next_phase;
                sclk_level     <= next_sclk_lvl;
                tx_last_hold   <= next_tx_last_hold;
                tx_done        <= next_tx_done;
                rx_done        <= next_rx_done;
                clk_done       <= next_clk_done;
                rx_dly_pending <= next_rx_dly_pending;

                if (r_drv_clk && eff_pace_tick && !clk_done) begin
                    sclk_out <= r_open_drn ? 1'b0 : next_sclk_lvl;
                    sclk_oe  <= r_open_drn ? ~next_sclk_lvl : 1'b1;
                end

                if (tx_fire) begin
                    tx_out <= r_open_drn ? 1'b0 : lc_tx_bit_out;
                    tx_oe  <= r_open_drn ? ~lc_tx_bit_out : 1'b1;

                    if (is_manch) begin
                        lc_tx_half_sel <= ~lc_tx_half_sel;
                        if (lc_tx_half_sel && (tx_left != 4'd0)) begin
                            tx_idx  <= lsb_first ? (tx_idx + 4'd1) : (tx_idx - 4'd1);
                            tx_left <= tx_left - 4'd1;
                        end
                    end else if (!lc_tx_stuff_req && (tx_left != 4'd0)) begin
                        tx_idx  <= lsb_first ? (tx_idx + 4'd1) : (tx_idx - 4'd1);
                        tx_left <= tx_left - 4'd1;
                    end
                end

                // RX delay counter updates
                if (rx_sample_req && (rx_delay != 4'd0)) begin
                    rx_dly_cnt <= rx_delay - 4'd1;
                end else if (rx_dly_pending && (rx_dly_cnt != 4'd0)) begin
                    rx_dly_cnt <= rx_dly_cnt - 4'd1;
                end

                // RX bit capture
                if (rx_sample_fire) begin
                    if (is_manch) begin
                        lc_rx_half_sel <= ~lc_rx_half_sel;
                        if (lc_rx_half_sel) begin
                            if (lc_rx_bit_valid) begin
                                rx_sr[rx_idx] <= lc_rx_bit_out;
                                last_rx_bit   <= lc_rx_bit_out;
                            end
                            if (rx_left != 4'd0) begin
                                rx_idx  <= lsb_first ? (rx_idx + 4'd1) : (rx_idx - 4'd1);
                                rx_left <= rx_left - 4'd1;
                            end
                        end
                    end else if (!lc_rx_stuff_skip && lc_rx_bit_valid) begin
                        rx_sr[rx_idx] <= lc_rx_bit_out;
                        last_rx_bit   <= lc_rx_bit_out;
                        if (rx_left != 4'd0) begin
                            rx_idx  <= lsb_first ? (rx_idx + 4'd1) : (rx_idx - 4'd1);
                            rx_left <= rx_left - 4'd1;
                        end
                    end
                end

                if (finish_now) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

endmodule
