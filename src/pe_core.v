/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Hybrid protocol emulator control core (executes all 10 locked opcodes).
 * Contains:
 *   - 6-bit Program Counter (PC) and 4/5-state instruction runner
 *   - Shared 11-bit timer for DELAY (1..2048) and WAIT timeouts (8..256 pace)
 *   - Pin routing mux (PIN_CFG_TX / PIN_CFG_RX) and final output/oe FFs
 *   - FIFO stall-vs-flag policy handling and FRAMING_ERR hookup
 */

`default_nettype none

module pe_core (
    input  wire        clk,
    input  wire        rst_n,

    // 1-tick CMD strobes from pe_regfile_imem
    input  wire        cmd_start,
    input  wire        cmd_stop,
    input  wire        cmd_soft_rst,

    // Instruction memory fetch port
    output wire [5:0]  imem_pc,
    input  wire [15:0] imem_data,

    // Status & sticky flag interface
    output wire        core_busy,
    output reg  [7:0]  core_flag_set,
    output reg  [7:0]  core_flag_clr,
    input  wire        flag_timeout,     // FLAGS[1]
    input  wire        flag_parity_err,  // FLAGS[4]
    input  wire        flag_user,        // FLAGS[7]

    // Configuration inputs from pe_regfile_imem
    input  wire [7:0]  cfg_pin_tx,       // [3:0] tx_sel, [7:4] sclk_sel
    input  wire [7:0]  cfg_pin_rx,       // [3:0] rx_sel, [7:4] sclk_in_sel
    input  wire        tx_stall_en,      // FIFO_POLICY[0]
    input  wire        rx_stall_en,      // FIFO_POLICY[1]
    input  wire [7:0]  cfg_loop_init,
    input  wire [7:0]  cfg_pin_out_init,
    input  wire [7:0]  cfg_pin_oe_init,

    // Synchronized external inputs from pe_sync
    input  wire [7:0]  uio_in_clean,
    input  wire [7:0]  uio_in_rise,
    input  wire [7:0]  uio_in_fall,
    input  wire [4:0]  proto_in_clean,
    input  wire [4:0]  proto_in_rise,
    input  wire [4:0]  proto_in_fall,

    // Pace maker interface
    input  wire        pace_tick,
    output reg         pace_rst_div,

    // TX & RX FIFO interfaces
    input  wire        tx_fifo_empty,
    input  wire        tx_fifo_full,
    input  wire [7:0]  tx_fifo_rd_data,
    output reg         tx_fifo_rd_en,
    input  wire        rx_fifo_empty,
    input  wire        rx_fifo_full,
    output wire [7:0]  rx_fifo_wr_data,
    output reg         rx_fifo_wr_en,

    // CRC / Parity interface
    input  wire        parity_err,
    input  wire        crc_zero,
    output reg         chk_clr_crc,
    output reg         chk_clr_parity,

    // Line coder interface
    output reg         lc_clear,
    input  wire        lc_rx_stuff_err,
    input  wire        lc_rx_manch_err,

    // Shifter interface
    output reg         sh_flush,
    output reg         sh_start,
    output reg         sh_load_en,
    output wire [7:0]  sh_load_data,
    output wire [1:0]  sh_cmd_dir,
    output wire        sh_cmd_drv_clk,
    output wire        sh_cmd_use_chk,
    output wire [3:0]  sh_cmd_cnt,
    output wire        sh_cmd_oversamp,
    output wire        sh_cmd_open_drn,
    output wire        sh_rx_pin,
    output wire        sh_sclk_in,
    input  wire        sh_tx_out,
    input  wire        sh_tx_oe,
    input  wire        sh_tx_active,
    input  wire        sh_sclk_out,
    input  wire        sh_sclk_oe,
    input  wire        sh_sclk_active,
    input  wire        sh_busy,
    input  wire        sh_done,
    input  wire [7:0]  sh_rx_data,
    input  wire        sh_last_rx_bit,

    // Final registered protocol pin outputs (straight to Tiny Tapeout pads)
    output reg  [7:0]  uio_out_reg,
    output reg  [7:0]  uio_oe_reg,
    output reg  [4:0]  proto_out_reg
);

    // Core states
    localparam [2:0] ST_IDLE  = 3'd0;
    localparam [2:0] ST_EXEC  = 3'd1;
    localparam [2:0] ST_DELAY = 3'd2;
    localparam [2:0] ST_WAIT  = 3'd3;
    localparam [2:0] ST_SHIFT = 3'd4;

    // 10 locked opcodes ([15:12])
    localparam [3:0] OP_DELAY = 4'd0;
    localparam [3:0] OP_SET   = 4'd1;
    localparam [3:0] OP_WAIT  = 4'd2;
    localparam [3:0] OP_SHIFT = 4'd3;
    localparam [3:0] OP_FIFO  = 4'd4;
    localparam [3:0] OP_LOOP  = 4'd5;
    localparam [3:0] OP_BR    = 4'd6;
    localparam [3:0] OP_CTRL  = 4'd7;
    localparam [3:0] OP_FLAG  = 4'd8;
    localparam [3:0] OP_HALT  = 4'd9;

    // Core state registers
    reg [2:0]  state;
    reg [5:0]  pc;
    reg [7:0]  loop_cnt;
    reg [10:0] delay_cnt;
    reg        delay_raw_clk;
    reg [3:0]  wait_src;
    reg [1:0]  wait_mode;
    reg        wait_tout_en;

    // Previous FIFO readiness flags for WAIT edge detection
    reg        prev_tx_ne;
    reg        prev_rx_nf;

    // Baseline pin registers modified by SET (and initialized on START)
    reg [7:0]  base_uio_out;
    reg [7:0]  base_uio_oe;
    reg [4:0]  base_proto_out;

    // Instruction slice aliases
    wire [3:0] op          = imem_data[15:12];
    wire       dly_clk_raw = imem_data[11];
    wire [10:0] dly_count  = imem_data[10:0];
    wire [1:0] set_bank    = imem_data[11:10];
    wire [1:0] set_op      = imem_data[9:8];
    wire [7:0] set_val     = imem_data[7:0];
    wire [3:0] wt_src_in   = imem_data[11:8];
    wire [1:0] wt_mode_in  = imem_data[7:6];
    wire       wt_tout_en  = imem_data[5];
    wire [4:0] wt_tout_val = imem_data[4:0];
    wire [1:0] fifo_op     = imem_data[11:10];
    wire [7:0] imm_byte    = imem_data[7:0];
    wire       loop_reload = imem_data[6];
    wire [5:0] target_pc   = imem_data[5:0];
    wire [3:0] br_cond     = imem_data[11:8];
    wire       br_inv      = imem_data[7];
    wire [3:0] ctrl_act    = imem_data[11:8];
    wire [3:0] flag_op     = imem_data[11:8];
    wire       halt_done   = imem_data[11];

    // Pin routing selectors (0..7 = uio, 8..12 = PROTO, 13..15 = none)
    wire [3:0] tx_pin_sel   = cfg_pin_tx[3:0];
    wire [3:0] sclk_pin_sel = cfg_pin_tx[7:4];
    wire [3:0] rx_pin_sel   = cfg_pin_rx[3:0];
    wire [3:0] sclk_in_sel  = cfg_pin_rx[7:4];

    assign imem_pc         = pc;
    assign core_busy       = (state != ST_IDLE);
    assign rx_fifo_wr_data = sh_rx_data;
    assign sh_load_data    = (fifo_op == 2'b10) ? imm_byte : tx_fifo_rd_data;

    // SHIFT fields drive pe_shifter directly (PC stays frozen during ST_SHIFT)
    assign sh_cmd_dir      = imem_data[11:10];
    assign sh_cmd_drv_clk  = imem_data[9];
    assign sh_cmd_use_chk  = imem_data[8];
    assign sh_cmd_cnt      = imem_data[7:4];
    assign sh_cmd_oversamp = imem_data[3];
    assign sh_cmd_open_drn = imem_data[2];

    // Input pin routing (idle high if selector is 13..15)
    wire [2:0] rx_idx      = rx_pin_sel[2:0];
    wire [2:0] sclk_in_idx = sclk_in_sel[2:0];
    assign sh_rx_pin  = (rx_pin_sel < 4'd8)   ? uio_in_clean[rx_idx] :
                        (rx_pin_sel <= 4'd12) ? proto_in_clean[rx_idx] : 1'b1;
    assign sh_sclk_in = (sclk_in_sel < 4'd8)   ? uio_in_clean[sclk_in_idx] :
                        (sclk_in_sel <= 4'd12) ? proto_in_clean[sclk_in_idx] : 1'b1;

    // ---- Shared WAIT condition evaluator ----
    wire tx_ne      = ~tx_fifo_empty;
    wire rx_nf      = ~rx_fifo_full;
    wire tx_ne_rise =  tx_ne & ~prev_tx_ne;
    wire tx_ne_fall = ~tx_ne &  prev_tx_ne;
    wire rx_nf_rise =  rx_nf & ~prev_rx_nf;
    wire rx_nf_fall = ~rx_nf &  prev_rx_nf;

    wire [3:0] eval_wt_src  = (state == ST_WAIT) ? wait_src  : wt_src_in;
    wire [1:0] eval_wt_mode = (state == ST_WAIT) ? wait_mode : wt_mode_in;
    wire [2:0] eval_wt_idx  = eval_wt_src[2:0];

    reg wt_lvl;
    reg wt_rise;
    reg wt_fall;
    always @(*) begin
        if (eval_wt_src < 4'd8) begin
            wt_lvl  = uio_in_clean[eval_wt_idx];
            wt_rise = uio_in_rise[eval_wt_idx];
            wt_fall = uio_in_fall[eval_wt_idx];
        end else if (eval_wt_src <= 4'd12) begin
            wt_lvl  = proto_in_clean[eval_wt_idx];
            wt_rise = proto_in_rise[eval_wt_idx];
            wt_fall = proto_in_fall[eval_wt_idx];
        end else begin
            case (eval_wt_src)
                4'd13: begin
                    wt_lvl  = tx_ne;
                    wt_rise = tx_ne_rise;
                    wt_fall = tx_ne_fall;
                end
                4'd14: begin
                    wt_lvl  = rx_nf;
                    wt_rise = rx_nf_rise;
                    wt_fall = rx_nf_fall;
                end
                default: begin  // 4'd15: PACE_TICK
                    wt_lvl  = pace_tick;
                    wt_rise = pace_tick;
                    wt_fall = pace_tick;
                end
            endcase
        end
    end

    reg wait_match;
    always @(*) begin
        if (eval_wt_src == 4'd15) begin
            wait_match = pace_tick;
        end else begin
            case (eval_wt_mode)
                2'b00:   wait_match = ~wt_lvl;
                2'b01:   wait_match =  wt_lvl;
                2'b10:   wait_match =  wt_rise;
                default: wait_match =  wt_fall;
            endcase
        end
    end

    // ---- BR condition evaluator ----
    reg br_raw;
    always @(*) begin
        case (br_cond)
            4'd0:    br_raw = 1'b1;
            4'd1:    br_raw = tx_fifo_empty;
            4'd2:    br_raw = tx_fifo_full;
            4'd3:    br_raw = rx_fifo_empty;
            4'd4:    br_raw = rx_fifo_full;
            4'd5:    br_raw = flag_timeout;
            4'd6:    br_raw = flag_parity_err || parity_err;
            4'd7:    br_raw = crc_zero;
            4'd8:    br_raw = sh_last_rx_bit;
            4'd9:    br_raw = sh_rx_pin;
            4'd10:   br_raw = flag_user;
            default: br_raw = 1'b0;
        endcase
    end
    wire br_taken = br_raw ^ br_inv;

    // ---- Combinational SET value helper ----
    reg [7:0] set_cur;
    reg [7:0] set_res;
    always @(*) begin
        case (set_bank)
            2'b00:   set_cur = base_uio_out;
            2'b01:   set_cur = base_uio_oe;
            2'b10:   set_cur = {3'b000, base_proto_out};
            default: set_cur = 8'h00;
        endcase

        case (set_op)
            2'b00:   set_res = set_val;
            2'b01:   set_res = set_cur | set_val;
            2'b10:   set_res = set_cur & ~set_val;
            default: set_res = set_cur ^ set_val;
        endcase
    end

    // ---- Combinational 1-tick strobe decoder ----
    wire exec_active = (state == ST_EXEC) && !cmd_stop && !cmd_soft_rst;

    always @(*) begin
        core_flag_set  = 8'h00;
        core_flag_clr  = 8'h00;
        pace_rst_div   = 1'b0;
        tx_fifo_rd_en  = 1'b0;
        rx_fifo_wr_en  = 1'b0;
        chk_clr_crc    = 1'b0;
        chk_clr_parity = 1'b0;
        lc_clear       = 1'b0;
        sh_flush       = 1'b0;
        sh_start       = 1'b0;
        sh_load_en     = 1'b0;

        // Line-coding violations always latch FRAMING_ERR (FLAGS[6])
        if (lc_rx_stuff_err || lc_rx_manch_err) begin
            core_flag_set[6] = 1'b1;
        end

        if (cmd_soft_rst) begin
            pace_rst_div   = 1'b1;
            chk_clr_crc    = 1'b1;
            chk_clr_parity = 1'b1;
            lc_clear       = 1'b1;
            sh_flush       = 1'b1;
        end else if (cmd_stop) begin
            sh_flush = 1'b1;
        end else if ((state == ST_IDLE) && cmd_start) begin
            pace_rst_div = 1'b1;
        end else if (exec_active) begin
            case (op)
                OP_SHIFT: begin
                    sh_start = 1'b1;
                end

                OP_FIFO: begin
                    case (fifo_op)
                        2'b00: begin  // TX FIFO -> shifter
                            if (!tx_fifo_empty) begin
                                tx_fifo_rd_en = 1'b1;
                                sh_load_en    = 1'b1;
                            end else if (!tx_stall_en) begin
                                core_flag_set[2] = 1'b1;  // TX_UNDERFLOW
                            end
                        end
                        2'b01: begin  // shifter -> RX FIFO
                            if (!rx_fifo_full) begin
                                rx_fifo_wr_en = 1'b1;
                            end else if (!rx_stall_en) begin
                                core_flag_set[3] = 1'b1;  // RX_OVERFLOW
                            end
                        end
                        2'b10: begin  // IMM -> shifter
                            sh_load_en = 1'b1;
                        end
                        default: ;
                    endcase
                end

                OP_CTRL: begin
                    case (ctrl_act)
                        4'd1: chk_clr_crc    = 1'b1;
                        4'd2: chk_clr_parity = 1'b1;
                        4'd3: if (parity_err) core_flag_set[4] = 1'b1; // PARITY_ERR
                        4'd4: if (!crc_zero)  core_flag_set[5] = 1'b1; // CRC_ERR
                        4'd5: pace_rst_div   = 1'b1;
                        4'd7: core_flag_clr[1] = 1'b1;                 // CLR_TIMEOUT
                        4'd8: sh_flush       = 1'b1;
                        4'd9: lc_clear       = 1'b1;
                        default: ;
                    endcase
                end

                OP_FLAG: begin
                    if (flag_op == 4'd0) begin
                        core_flag_set = core_flag_set | imm_byte;
                    end else if (flag_op == 4'd1) begin
                        core_flag_clr = core_flag_clr | imm_byte;
                    end
                end

                OP_HALT: begin
                    if (halt_done) begin
                        core_flag_set[0] = 1'b1;  // DONE
                    end
                end

                default: ;
            endcase
        end else if ((state == ST_WAIT) && !wait_match && wait_tout_en &&
                     pace_tick && (delay_cnt == 11'd0)) begin
            core_flag_set[1] = 1'b1;  // TIMEOUT
        end
    end

    // ---- Output pin routing mux (registered below into final pad FFs) ----
    wire tx_drv_on   = sh_busy && sh_tx_active;
    wire sclk_drv_on = sh_busy && sh_sclk_active;

    reg [7:0] next_uio_out;
    reg [7:0] next_uio_oe;
    reg [4:0] next_proto_out;
    integer j;

    always @(*) begin
        next_uio_out   = base_uio_out;
        next_uio_oe    = base_uio_oe;
        next_proto_out = base_proto_out;

        // TX pin overlay (lower priority than SCLK if misconfigured to same pin)
        if (tx_drv_on) begin
            for (j = 0; j < 8; j = j + 1) begin
                if (tx_pin_sel == j[3:0]) begin
                    next_uio_out[j] = sh_tx_out;
                    next_uio_oe[j]  = sh_tx_oe;
                end
            end
            for (j = 0; j < 5; j = j + 1) begin
                if (tx_pin_sel == (4'd8 + j[3:0])) begin
                    next_proto_out[j] = sh_tx_oe ? sh_tx_out : 1'b1;
                end
            end
        end

        // SCLK pin overlay
        if (sclk_drv_on) begin
            for (j = 0; j < 8; j = j + 1) begin
                if (sclk_pin_sel == j[3:0]) begin
                    next_uio_out[j] = sh_sclk_out;
                    next_uio_oe[j]  = sh_sclk_oe;
                end
            end
            for (j = 0; j < 5; j = j + 1) begin
                if (sclk_pin_sel == (4'd8 + j[3:0])) begin
                    next_proto_out[j] = sh_sclk_oe ? sh_sclk_out : 1'b1;
                end
            end
        end
    end

    // ---- Sequential state, counters, and pin flip-flops ----
    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            pc             <= 6'd0;
            loop_cnt       <= 8'd0;
            delay_cnt      <= 11'd0;
            delay_raw_clk  <= 1'b0;
            wait_src       <= 4'd0;
            wait_mode      <= 2'd0;
            wait_tout_en   <= 1'b0;
            prev_tx_ne     <= 1'b0;
            prev_rx_nf     <= 1'b1;
            base_uio_out   <= 8'h00;
            base_uio_oe    <= 8'h00;
            base_proto_out <= 5'h00;
            uio_out_reg    <= 8'h00;
            uio_oe_reg     <= 8'h00;
            proto_out_reg  <= 5'h00;
        end else begin
            prev_tx_ne    <= tx_ne;
            prev_rx_nf    <= rx_nf;
            uio_out_reg   <= next_uio_out;
            uio_oe_reg    <= next_uio_oe;
            proto_out_reg <= next_proto_out;

            if (cmd_soft_rst) begin
                state          <= ST_IDLE;
                pc             <= 6'd0;
                loop_cnt       <= 8'd0;
                delay_cnt      <= 11'd0;
                delay_raw_clk  <= 1'b0;
                wait_src       <= 4'd0;
                wait_mode      <= 2'd0;
                wait_tout_en   <= 1'b0;
                base_uio_out   <= 8'h00;
                base_uio_oe    <= 8'h00;
                base_proto_out <= 5'h00;
            end else if (cmd_stop) begin
                state <= ST_IDLE;
            end else begin
                case (state)
                    ST_IDLE: begin
                        if (cmd_start) begin
                            state        <= ST_EXEC;
                            pc           <= 6'd0;
                            loop_cnt     <= cfg_loop_init;
                            base_uio_out <= cfg_pin_out_init;
                            base_uio_oe  <= cfg_pin_oe_init;
                        end
                    end

                    ST_EXEC: begin
                        case (op)
                            OP_DELAY: begin
                                if (dly_clk_raw && (dly_count == 11'd0)) begin
                                    pc <= pc + 6'd1;
                                end else begin
                                    delay_cnt     <= dly_clk_raw ? (dly_count - 11'd1) : dly_count;
                                    delay_raw_clk <= dly_clk_raw;
                                    state         <= ST_DELAY;
                                end
                            end

                            OP_SET: begin
                                case (set_bank)
                                    2'b00:   base_uio_out   <= set_res;
                                    2'b01:   base_uio_oe    <= set_res;
                                    2'b10:   base_proto_out <= set_res[4:0];
                                    default: ;
                                endcase
                                pc <= pc + 6'd1;
                            end

                            OP_WAIT: begin
                                if (!wt_mode_in[1] && wait_match) begin
                                    pc <= pc + 6'd1;
                                end else begin
                                    wait_src     <= wt_src_in;
                                    wait_mode    <= wt_mode_in;
                                    wait_tout_en <= wt_tout_en;
                                    delay_cnt    <= {3'd0, wt_tout_val, 3'b111};
                                    state        <= ST_WAIT;
                                end
                            end

                            OP_SHIFT: begin
                                state <= ST_SHIFT;
                            end

                            OP_FIFO: begin
                                case (fifo_op)
                                    2'b00: begin
                                        if (!tx_fifo_empty || !tx_stall_en) begin
                                            pc <= pc + 6'd1;
                                        end
                                    end
                                    2'b01: begin
                                        if (!rx_fifo_full || !rx_stall_en) begin
                                            pc <= pc + 6'd1;
                                        end
                                    end
                                    default: pc <= pc + 6'd1;
                                endcase
                            end

                            OP_LOOP: begin
                                if (loop_cnt != 8'd0) begin
                                    loop_cnt <= loop_cnt - 8'd1;
                                    pc       <= target_pc;
                                end else begin
                                    if (loop_reload) begin
                                        loop_cnt <= cfg_loop_init;
                                    end
                                    pc <= pc + 6'd1;
                                end
                            end

                            OP_BR: begin
                                pc <= br_taken ? target_pc : (pc + 6'd1);
                            end

                            OP_CTRL: begin
                                if (ctrl_act == 4'd6) begin
                                    loop_cnt <= cfg_loop_init;
                                end else if (ctrl_act == 4'd10) begin
                                    loop_cnt <= imm_byte;
                                end
                                pc <= pc + 6'd1;
                            end

                            OP_FLAG: begin
                                pc <= pc + 6'd1;
                            end

                            OP_HALT: begin
                                state <= ST_IDLE;
                            end

                            default: begin  // Spare opcodes 10..15 act as safe NOP
                                pc <= pc + 6'd1;
                            end
                        endcase
                    end

                    ST_DELAY: begin
                        if (delay_raw_clk || pace_tick) begin
                            if (delay_cnt == 11'd0) begin
                                state <= ST_EXEC;
                                pc    <= pc + 6'd1;
                            end else begin
                                delay_cnt <= delay_cnt - 11'd1;
                            end
                        end
                    end

                    ST_WAIT: begin
                        if (wait_match) begin
                            state <= ST_EXEC;
                            pc    <= pc + 6'd1;
                        end else if (wait_tout_en && pace_tick) begin
                            if (delay_cnt == 11'd0) begin
                                state <= ST_EXEC;
                                pc    <= pc + 6'd1;
                            end else begin
                                delay_cnt <= delay_cnt - 11'd1;
                            end
                        end
                    end

                    default: begin  // ST_SHIFT
                        if (sh_done) begin
                            state <= ST_EXEC;
                            pc    <= pc + 6'd1;
                        end
                    end
                endcase
            end
        end
    end

endmodule
