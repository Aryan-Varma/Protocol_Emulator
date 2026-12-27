/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Sampled SPI Mode 0 host bridge (single clk domain, fed by pe_sync).
 * Header byte (Byte 1, MSB first):
 *   [7]   RW:      0=Write, 1=Read
 *   [6]   IS_IMEM: 1=Instruction memory ([5:0]=line 0..63, high byte first)
 *   [5]   IS_FIFO: (when IS_IMEM=0) 0=Register ([4:0]=0x00..0x1F), 1=FIFO
 * Reads insert 1 dummy turnaround byte after the header.
 * Raising cs_n ends the transaction and resets the parser to ST_HDR.
 */

`default_nettype none

module pe_host_spi (
    input  wire        clk,
    input  wire        rst_n,

    // Synchronized SPI Mode 0 signals from pe_sync (ui_in[2:0])
    input  wire        cs_n,
    input  wire        sck_rise,
    input  wire        sck_fall,
    input  wire        mosi,
    output reg         miso,

    // Register bank interface (0x00..0x1F)
    output reg         reg_wr_en,
    output reg  [4:0]  reg_wr_addr,
    output reg  [7:0]  reg_wr_data,
    output wire [4:0]  reg_rd_addr,
    input  wire [7:0]  reg_rd_data,

    // Instruction memory interface (64 x 16-bit, high byte first)
    output reg         imem_wr_en,
    output reg  [5:0]  imem_wr_addr,
    output reg  [15:0] imem_wr_data,
    output wire [5:0]  imem_rd_addr,
    input  wire [15:0] imem_rd_data,

    // TX & RX FIFO interfaces (connected to pe_fifo instances)
    output reg         tx_fifo_wr_en,
    output reg  [7:0]  tx_fifo_wr_data,
    output reg         rx_fifo_rd_en,
    input  wire [7:0]  rx_fifo_rd_data
);

    localparam [1:0] ST_HDR     = 2'd0;
    localparam [1:0] ST_WR_DATA = 2'd1;
    localparam [1:0] ST_RD_TURN = 2'd2;
    localparam [1:0] ST_RD_DATA = 2'd3;

    reg [1:0] state;
    reg [2:0] bit_cnt;
    reg [6:0] rx_shift;       // Holds first 7 bits; combined with mosi on bit 7
    reg [7:0] tx_shift;
    reg       is_imem;
    reg       is_fifo;
    reg [5:0] addr;           // 0..63 for IMEM, 0..31 (addr[4:0]) for registers
    reg       imem_hi;        // 1=high byte [15:8], 0=low byte [7:0]
    reg [7:0] imem_hi_buf;    // Temporarily holds high byte during IMEM write
    reg       rd_fetch_pend;  // 1-tick flag to load tx_shift after addr updates

    wire [7:0] full_byte   = {rx_shift, mosi};
    wire [7:0] imem_byte   = imem_hi ? imem_rd_data[15:8] : imem_rd_data[7:0];
    wire [7:0] rd_byte_mux = is_imem ? imem_byte : (is_fifo ? rx_fifo_rd_data : reg_rd_data);
    wire [7:0] tx_src      = rd_fetch_pend ? rd_byte_mux : tx_shift;

    assign reg_rd_addr  = addr[4:0];
    assign imem_rd_addr = addr;

    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= ST_HDR;
            bit_cnt         <= 3'd0;
            rx_shift        <= 7'd0;
            tx_shift        <= 8'd0;
            is_imem         <= 1'b0;
            is_fifo         <= 1'b0;
            addr            <= 6'd0;
            imem_hi         <= 1'b1;
            imem_hi_buf     <= 8'd0;
            rd_fetch_pend   <= 1'b0;
            miso            <= 1'b0;
            reg_wr_en       <= 1'b0;
            reg_wr_addr     <= 5'd0;
            reg_wr_data     <= 8'd0;
            imem_wr_en      <= 1'b0;
            imem_wr_addr    <= 6'd0;
            imem_wr_data    <= 16'd0;
            tx_fifo_wr_en   <= 1'b0;
            tx_fifo_wr_data <= 8'd0;
            rx_fifo_rd_en   <= 1'b0;
        end else begin
            // Clear 1-tick strobes unconditionally so a rising cs_n never clips a finished write.
            reg_wr_en     <= 1'b0;
            imem_wr_en    <= 1'b0;
            tx_fifo_wr_en <= 1'b0;
            rx_fifo_rd_en <= 1'b0;

            if (cs_n) begin
                state         <= ST_HDR;
                bit_cnt       <= 3'd0;
                rx_shift      <= 7'd0;
                tx_shift      <= 8'd0;
                miso          <= 1'b0;
                rd_fetch_pend <= 1'b0;
                imem_hi       <= 1'b1;
            end else begin
                if (rd_fetch_pend) begin
                    rd_fetch_pend <= 1'b0;
                    tx_shift      <= rd_byte_mux;
                end

                if (sck_rise) begin
                    case (state)
                        ST_HDR: begin
                            if (bit_cnt == 3'd7) begin
                                bit_cnt <= 3'd0;
                                is_imem <= full_byte[6];
                                is_fifo <= (!full_byte[6]) && full_byte[5];
                                addr    <= full_byte[6] ? full_byte[5:0] : {1'b0, full_byte[4:0]};
                                imem_hi <= 1'b1;
                                state   <= full_byte[7] ? ST_RD_TURN : ST_WR_DATA;
                            end else begin
                                rx_shift <= {rx_shift[5:0], mosi};
                                bit_cnt  <= bit_cnt + 3'd1;
                            end
                        end

                        ST_WR_DATA: begin
                            if (bit_cnt == 3'd7) begin
                                bit_cnt <= 3'd0;
                                if (is_imem) begin
                                    if (imem_hi) begin
                                        imem_hi_buf <= full_byte;
                                        imem_hi     <= 1'b0;
                                    end else begin
                                        imem_wr_en   <= 1'b1;
                                        imem_wr_addr <= addr;
                                        imem_wr_data <= {imem_hi_buf, full_byte};
                                        addr         <= addr + 6'd1;
                                        imem_hi      <= 1'b1;
                                    end
                                end else if (is_fifo) begin
                                    tx_fifo_wr_en   <= 1'b1;
                                    tx_fifo_wr_data <= full_byte;
                                end else begin
                                    reg_wr_en   <= 1'b1;
                                    reg_wr_addr <= addr[4:0];
                                    reg_wr_data <= full_byte;
                                    addr        <= {1'b0, addr[4:0] + 5'd1};
                                end
                            end else begin
                                rx_shift <= {rx_shift[5:0], mosi};
                                bit_cnt  <= bit_cnt + 3'd1;
                            end
                        end

                        ST_RD_TURN: begin
                            if (bit_cnt == 3'd7) begin
                                bit_cnt       <= 3'd0;
                                state         <= ST_RD_DATA;
                                rd_fetch_pend <= 1'b1;
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end

                        default: begin  // ST_RD_DATA
                            // Pop RX FIFO only once the host clocks bit 7 of this byte.
                            if ((bit_cnt == 3'd0) && is_fifo) begin
                                rx_fifo_rd_en <= 1'b1;
                            end

                            if (bit_cnt == 3'd7) begin
                                bit_cnt       <= 3'd0;
                                rd_fetch_pend <= 1'b1;
                                if (is_imem) begin
                                    if (imem_hi) begin
                                        imem_hi <= 1'b0;
                                    end else begin
                                        imem_hi <= 1'b1;
                                        addr    <= addr + 6'd1;
                                    end
                                end else if (!is_fifo) begin
                                    addr <= {1'b0, addr[4:0] + 5'd1};
                                end
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    endcase
                end

                if (sck_fall) begin
                    if (state == ST_RD_DATA) begin
                        miso     <= tx_src[7];
                        tx_shift <= {tx_src[6:0], 1'b0};
                    end else begin
                        miso <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
