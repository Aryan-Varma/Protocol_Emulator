/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Register bank (0x00..0x1A, 0x1B..0x1F spare) and 64x16 flip-flop IMEM.
 * No SRAM macros: all storage uses synchronous flip-flops on clk.
 *
 * Reset behavior:
 *   - rst_n=0 clears all registers, flags, and IMEM (FIFO_POLICY defaults
 *     to 0x01: TX_STALL_EN=1, RX_STALL_EN=0).
 *   - CMD[2] (SOFT_RESET) pulses cmd_soft_rst and clears FLAGS while keeping
 *     uploaded IMEM and configuration registers intact.
 */

`default_nettype none

module pe_regfile_imem (
    input  wire        clk,
    input  wire        rst_n,

    // Host SPI bridge ports (from pe_host_spi)
    input  wire        reg_wr_en,
    input  wire [4:0]  reg_wr_addr,
    input  wire [7:0]  reg_wr_data,
    input  wire [4:0]  reg_rd_addr,
    output reg  [7:0]  reg_rd_data,

    input  wire        imem_wr_en,
    input  wire [5:0]  imem_wr_addr,
    input  wire [15:0] imem_wr_data,
    input  wire [5:0]  imem_rd_addr,
    output wire [15:0] imem_rd_data,

    // Instruction fetch port (to pe_core)
    input  wire [5:0]  core_pc,
    output wire [15:0] core_imem_data,

    // Live status inputs (from pe_core, FIFOs, CRC, pe_sync)
    input  wire        core_busy,
    input  wire [7:0]  core_flag_set,  // 1-tick set pulses (win over W1C/clear)
    input  wire [7:0]  core_flag_clr,  // 1-tick clear pulses (from FLAG opcode)
    input  wire        tx_empty,
    input  wire        tx_full,
    input  wire [3:0]  tx_count,
    input  wire        rx_empty,
    input  wire        rx_full,
    input  wire [3:0]  rx_count,
    input  wire [15:0] crc_res,
    input  wire [7:0]  pin_mon_io,

    // 1-tick CMD strobes (from register 0x00)
    output reg         cmd_start,
    output reg         cmd_stop,
    output reg         cmd_soft_rst,
    output reg         cmd_clr_tx,
    output reg         cmd_clr_rx,

    // Live flags & interrupt request
    output reg  [7:0]  flags,
    output wire        host_irq,

    // Configuration outputs to hardware blocks
    output reg  [15:0] cfg_div_int,       // 0x06..0x07
    output reg  [7:0]  cfg_div_frac,      // 0x08
    output reg  [7:0]  cfg_sample,        // 0x09: [3:0] os_cfg, [7:4] rx_delay
    output reg  [5:0]  cfg_shift,         // 0x0A: [0]lsb [1]cpol [2]cpha [3]tx_idle [4]dup [5]drv_tx_rx
    output reg  [7:0]  cfg_line,          // 0x0B: [1:0]mode [2]inv [3]stuff_en [6:4]len [7]nrzi_init
    output reg  [4:0]  cfg_check,         // 0x0C: [0]p_en [1]p_odd [2]c_en [3]c_16 [4]c_ref
    output reg  [15:0] cfg_crc_poly,      // 0x0D..0x0E
    output reg  [15:0] cfg_crc_init,      // 0x0F..0x10
    output reg  [7:0]  cfg_pin_tx,        // 0x13: [3:0] tx_sel, [7:4] sclk_sel
    output reg  [7:0]  cfg_pin_rx,        // 0x14: [3:0] rx_sel, [7:4] sclk_in_sel
    output reg  [3:0]  cfg_fifo_policy,   // 0x15: [0]tx_stall [1]rx_stall [2]irq_rx_ne [3]irq_tx_lo
    output reg  [7:0]  cfg_loop_init,     // 0x16
    output reg  [1:0]  cfg_filt,          // 0x17: [1:0] glitch filter length
    output reg  [7:0]  cfg_pin_out_init,  // 0x18
    output reg  [7:0]  cfg_pin_oe_init    // 0x19
);

    // 64 x 16-bit flip-flop instruction memory
    reg [15:0] imem [0:63];

    // Internal-only register (IRQ enable mask)
    reg [7:0] irq_mask;

    // Live alert & status calculations
    wire err_any   = |(flags[6:1]);  // Excludes DONE [0] and USER_FLAG [7]
    wire irq_flags = |(flags & irq_mask);
    wire irq_rx_ne = cfg_fifo_policy[2] && !rx_empty;
    wire irq_tx_lo = cfg_fifo_policy[3] && (tx_count <= 4'd2);

    assign host_irq = irq_flags || irq_rx_ne || irq_tx_lo;

    wire [7:0] status_val = {
        err_any,      // [7] ERR_ANY
        host_irq,     // [6] IRQ_PENDING
        rx_full,      // [5] RX_FULL
        rx_empty,     // [4] RX_EMPTY
        tx_full,      // [3] TX_FULL
        tx_empty,     // [2] TX_EMPTY
        ~core_busy,   // [1] HALTED
        core_busy     // [0] BUSY
    };

    // Host Write-1-to-Clear mask for FLAGS (0x02)
    wire [7:0] host_w1c_mask = (reg_wr_en && (reg_wr_addr == 5'h02)) ? reg_wr_data : 8'h00;

    // Synchronous writes and resets
    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            cmd_start        <= 1'b0;
            cmd_stop         <= 1'b0;
            cmd_soft_rst     <= 1'b0;
            cmd_clr_tx       <= 1'b0;
            cmd_clr_rx       <= 1'b0;
            flags            <= 8'h00;
            irq_mask         <= 8'h00;
            cfg_div_int      <= 16'h0000;
            cfg_div_frac     <= 8'h00;
            cfg_sample       <= 8'h00;
            cfg_shift        <= 6'b000000;
            cfg_line         <= 8'h00;
            cfg_check        <= 5'b00000;
            cfg_crc_poly     <= 16'h0000;
            cfg_crc_init     <= 16'h0000;
            cfg_pin_tx       <= 8'h10;   // Default: sclk=uio[1], tx=uio[0]
            cfg_pin_rx       <= 8'h10;   // Default: sclk_in=uio[1], rx=uio[0]
            cfg_fifo_policy  <= 4'b0001; // Default: TX_STALL_EN=1, RX_STALL_EN=0
            cfg_loop_init    <= 8'h00;
            cfg_filt         <= 2'b00;   // Default: glitch filter off (2-FF only)
            cfg_pin_out_init <= 8'h00;
            cfg_pin_oe_init  <= 8'h00;   // Default: listen-only
            for (i = 0; i < 64; i = i + 1) begin
                imem[i] <= 16'h0000;
            end
        end else begin
            // Clear 1-tick CMD strobes automatically
            cmd_start    <= 1'b0;
            cmd_stop     <= 1'b0;
            cmd_soft_rst <= 1'b0;
            cmd_clr_tx   <= 1'b0;
            cmd_clr_rx   <= 1'b0;

            // Update sticky FLAGS (hardware set beats both W1C and FLAG clear)
            if (reg_wr_en && (reg_wr_addr == 5'h00) && reg_wr_data[2]) begin
                flags <= 8'h00;
            end else begin
                flags <= (flags & ~host_w1c_mask & ~core_flag_clr) | core_flag_set;
            end

            // Register write decoder
            if (reg_wr_en) begin
                case (reg_wr_addr)
                    5'h00: begin
                        cmd_start    <= reg_wr_data[0];
                        cmd_stop     <= reg_wr_data[1];
                        cmd_soft_rst <= reg_wr_data[2];
                        cmd_clr_tx   <= reg_wr_data[3];
                        cmd_clr_rx   <= reg_wr_data[4];
                    end
                    5'h03: irq_mask          <= reg_wr_data;
                    5'h06: cfg_div_int[7:0]  <= reg_wr_data;
                    5'h07: cfg_div_int[15:8] <= reg_wr_data;
                    5'h08: cfg_div_frac      <= reg_wr_data;
                    5'h09: cfg_sample        <= reg_wr_data;
                    5'h0A: cfg_shift         <= reg_wr_data[5:0];
                    5'h0B: cfg_line          <= reg_wr_data;
                    5'h0C: cfg_check         <= reg_wr_data[4:0];
                    5'h0D: cfg_crc_poly[7:0] <= reg_wr_data;
                    5'h0E: cfg_crc_poly[15:8]<= reg_wr_data;
                    5'h0F: cfg_crc_init[7:0] <= reg_wr_data;
                    5'h10: cfg_crc_init[15:8]<= reg_wr_data;
                    5'h13: cfg_pin_tx        <= reg_wr_data;
                    5'h14: cfg_pin_rx        <= reg_wr_data;
                    5'h15: cfg_fifo_policy   <= reg_wr_data[3:0];
                    5'h16: cfg_loop_init     <= reg_wr_data;
                    5'h17: cfg_filt          <= reg_wr_data[1:0];
                    5'h18: cfg_pin_out_init  <= reg_wr_data;
                    5'h19: cfg_pin_oe_init   <= reg_wr_data;
                    default: ; // Read-only, W1C (0x02 handled above), and spare slots
                endcase
            end

            // Instruction memory write
            if (imem_wr_en) begin
                imem[imem_wr_addr] <= imem_wr_data;
            end
        end
    end

    // Combinational register read mux (matches pe_host_spi 1-byte turnaround)
    always @(*) begin
        case (reg_rd_addr)
            5'h01:   reg_rd_data = status_val;
            5'h02:   reg_rd_data = flags;
            5'h03:   reg_rd_data = irq_mask;
            5'h04:   reg_rd_data = {rx_count, tx_count};
            5'h05:   reg_rd_data = {2'b00, core_pc};
            5'h06:   reg_rd_data = cfg_div_int[7:0];
            5'h07:   reg_rd_data = cfg_div_int[15:8];
            5'h08:   reg_rd_data = cfg_div_frac;
            5'h09:   reg_rd_data = cfg_sample;
            5'h0A:   reg_rd_data = {2'b00, cfg_shift};
            5'h0B:   reg_rd_data = cfg_line;
            5'h0C:   reg_rd_data = {3'b000, cfg_check};
            5'h0D:   reg_rd_data = cfg_crc_poly[7:0];
            5'h0E:   reg_rd_data = cfg_crc_poly[15:8];
            5'h0F:   reg_rd_data = cfg_crc_init[7:0];
            5'h10:   reg_rd_data = cfg_crc_init[15:8];
            5'h11:   reg_rd_data = crc_res[7:0];
            5'h12:   reg_rd_data = crc_res[15:8];
            5'h13:   reg_rd_data = cfg_pin_tx;
            5'h14:   reg_rd_data = cfg_pin_rx;
            5'h15:   reg_rd_data = {4'b0000, cfg_fifo_policy};
            5'h16:   reg_rd_data = cfg_loop_init;
            5'h17:   reg_rd_data = {6'b000000, cfg_filt};
            5'h18:   reg_rd_data = cfg_pin_out_init;
            5'h19:   reg_rd_data = cfg_pin_oe_init;
            5'h1A:   reg_rd_data = pin_mon_io;
            default: reg_rd_data = 8'h00; // CMD (0x00) and spare slots (0x1B..0x1F)
        endcase
    end

    // Dual combinational read ports on flip-flop IMEM
    assign imem_rd_data   = imem[imem_rd_addr];
    assign core_imem_data = imem[core_pc];

endmodule
