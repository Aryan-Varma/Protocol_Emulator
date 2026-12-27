/*
 * Copyright (c) 2026 Aryan Varma
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top-level Tiny Tapeout wrapper for the Hybrid Protocol Emulator ASIC.
 * Target: IHP 130nm CMOS5L, 8x4 tiles, 60 MHz single clock domain.
 *
 * 24-Pin Map:
 *   ui_in[0]   : HOST_CS_N    (active-low SPI Mode 0 select)
 *   ui_in[1]   : HOST_SCK     (sampled host clock, ~5 MHz target)
 *   ui_in[2]   : HOST_MOSI    (host-to-chip data)
 *   ui_in[7:3] : PROTO_IN[4:0]
 *   uo_out[0]  : HOST_MISO    (chip-to-host data, registered in pe_host_spi)
 *   uo_out[1]  : HOST_IRQ     (active-high alert, registered here)
 *   uo_out[2]  : STAT_BUSY    (high while script runs, registered here)
 *   uo_out[7:3]: PROTO_OUT[4:0] (registered in pe_core)
 *   uio[7:0]   : PROTO_IO[7:0]  (registered out/oe in pe_core)
 */

`default_nettype none

module tt_um_protocol_emulator_aryan_varma (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock (60 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

    // Synchronized external inputs
    wire [2:0] host_clean, host_rise, host_fall;
    wire [7:0] uio_clean,  uio_rise,  uio_fall;
    wire [4:0] pin_clean,  pin_rise,  pin_fall;

    // Host bridge <-> register bank / IMEM
    wire        reg_wr_en;
    wire [4:0]  reg_wr_addr, reg_rd_addr;
    wire [7:0]  reg_wr_data, reg_rd_data;
    wire        imem_wr_en;
    wire [5:0]  imem_wr_addr, imem_rd_addr, core_pc;
    wire [15:0] imem_wr_data, imem_rd_data, core_imem_data;

    // Core <-> register bank / status / configuration
    wire        core_busy, host_irq;
    wire [7:0]  core_flag_set, core_flag_clr, flags;
    wire        cmd_start, cmd_stop, cmd_soft_rst, cmd_clr_tx, cmd_clr_rx;
    wire [15:0] cfg_div_int, cfg_crc_poly, cfg_crc_init;
    wire [7:0]  cfg_div_frac, cfg_sample, cfg_line, cfg_pin_tx, cfg_pin_rx;
    wire [7:0]  cfg_loop_init, cfg_pin_out_init, cfg_pin_oe_init;
    wire [5:0]  cfg_shift;
    wire [4:0]  cfg_check;
    wire [3:0]  cfg_fifo_policy;
    wire [1:0]  cfg_filt;

    // TX & RX FIFOs
    wire        tx_fifo_wr_en, tx_fifo_rd_en, tx_fifo_full, tx_fifo_empty;
    wire [7:0]  tx_fifo_wr_data, tx_fifo_rd_data;
    wire [3:0]  tx_fifo_cnt;
    wire        rx_fifo_wr_en, rx_fifo_rd_en, rx_fifo_full, rx_fifo_empty;
    wire [7:0]  rx_fifo_wr_data, rx_fifo_rd_data;
    wire [3:0]  rx_fifo_cnt;

    // Pace maker, CRC/parity, line coder, shifter
    wire        pace_rst_div, pace_tick, sample_tick, bit_tick;
    wire        chk_clr_crc, chk_clr_parity, chk_bit_en, chk_data_bit;
    wire        parity_bit, parity_err, crc_zero;
    wire [15:0] crc_res;
    wire        lc_clear, lc_tx_step, lc_tx_bit_in, lc_tx_half_sel;
    wire        lc_tx_stuff_req, lc_tx_bit_out;
    wire        lc_rx_step, lc_rx_half_sel, lc_rx_bit_out, lc_rx_bit_valid;
    wire        lc_rx_stuff_skip, lc_rx_stuff_err, lc_rx_manch_err;
    wire        sh_flush, sh_start, sh_load_en;
    wire [7:0]  sh_load_data, sh_rx_data;
    wire [15:0] sh_rx_word;
    wire [1:0]  sh_cmd_dir;
    wire        sh_cmd_drv_clk, sh_cmd_use_chk, sh_cmd_oversamp, sh_cmd_open_drn;
    wire [3:0]  sh_cmd_cnt;
    wire        sh_rx_pin, sh_sclk_in;
    wire        sh_tx_out, sh_tx_oe, sh_tx_active;
    wire        sh_sclk_out, sh_sclk_oe, sh_sclk_active;
    wire        sh_busy, sh_done, sh_last_rx_bit;

    // Registered outputs to pads
    wire        host_miso;
    wire [7:0]  uio_out_reg, uio_oe_reg;
    wire [4:0]  proto_out_reg;
    reg         host_irq_reg;
    reg         stat_busy_reg;

    // 1. Input synchronizers (2-FF on host link; 2-FF + configurable glitch filter on protocol pins)
    pe_sync #(.WIDTH(3)) u_sync_host (
        .clk(clk), .rst_n(rst_n), .in_raw(ui_in[2:0]), .filt_len(2'd0),
        .out_clean(host_clean), .out_rise(host_rise), .out_fall(host_fall)
    );

    pe_sync #(.WIDTH(8)) u_sync_uio (
        .clk(clk), .rst_n(rst_n), .in_raw(uio_in), .filt_len(cfg_filt),
        .out_clean(uio_clean), .out_rise(uio_rise), .out_fall(uio_fall)
    );

    pe_sync #(.WIDTH(5)) u_sync_pin (
        .clk(clk), .rst_n(rst_n), .in_raw(ui_in[7:3]), .filt_len(cfg_filt),
        .out_clean(pin_clean), .out_rise(pin_rise), .out_fall(pin_fall)
    );

    // 2. SPI Mode 0 host bridge (sampled on clk)
    pe_host_spi u_host (
        .clk(clk), .rst_n(rst_n),
        .cs_n(host_clean[0]), .sck_rise(host_rise[1]), .sck_fall(host_fall[1]),
        .mosi(host_clean[2]), .miso(host_miso),
        .reg_wr_en(reg_wr_en), .reg_wr_addr(reg_wr_addr), .reg_wr_data(reg_wr_data),
        .reg_rd_addr(reg_rd_addr), .reg_rd_data(reg_rd_data),
        .imem_wr_en(imem_wr_en), .imem_wr_addr(imem_wr_addr), .imem_wr_data(imem_wr_data),
        .imem_rd_addr(imem_rd_addr), .imem_rd_data(imem_rd_data),
        .tx_fifo_wr_en(tx_fifo_wr_en), .tx_fifo_wr_data(tx_fifo_wr_data),
        .rx_fifo_rd_en(rx_fifo_rd_en), .rx_fifo_rd_data(rx_fifo_rd_data)
    );

    // 3. Register bank (0x00..0x1A) & 64x16 flip-flop instruction memory
    pe_regfile_imem u_regs (
        .clk(clk), .rst_n(rst_n),
        .reg_wr_en(reg_wr_en), .reg_wr_addr(reg_wr_addr), .reg_wr_data(reg_wr_data),
        .reg_rd_addr(reg_rd_addr), .reg_rd_data(reg_rd_data),
        .imem_wr_en(imem_wr_en), .imem_wr_addr(imem_wr_addr), .imem_wr_data(imem_wr_data),
        .imem_rd_addr(imem_rd_addr), .imem_rd_data(imem_rd_data),
        .core_pc(core_pc), .core_imem_data(core_imem_data),
        .core_busy(core_busy), .core_flag_set(core_flag_set), .core_flag_clr(core_flag_clr),
        .tx_empty(tx_fifo_empty), .tx_full(tx_fifo_full), .tx_count(tx_fifo_cnt),
        .rx_empty(rx_fifo_empty), .rx_full(rx_fifo_full), .rx_count(rx_fifo_cnt),
        .crc_res(crc_res), .pin_mon_io(uio_clean),
        .cmd_start(cmd_start), .cmd_stop(cmd_stop), .cmd_soft_rst(cmd_soft_rst),
        .cmd_clr_tx(cmd_clr_tx), .cmd_clr_rx(cmd_clr_rx),
        .flags(flags), .host_irq(host_irq),
        .cfg_div_int(cfg_div_int), .cfg_div_frac(cfg_div_frac),
        .cfg_sample(cfg_sample), .cfg_shift(cfg_shift), .cfg_line(cfg_line),
        .cfg_check(cfg_check), .cfg_crc_poly(cfg_crc_poly), .cfg_crc_init(cfg_crc_init),
        .cfg_pin_tx(cfg_pin_tx), .cfg_pin_rx(cfg_pin_rx),
        .cfg_fifo_policy(cfg_fifo_policy), .cfg_loop_init(cfg_loop_init),
        .cfg_filt(cfg_filt), .cfg_pin_out_init(cfg_pin_out_init),
        .cfg_pin_oe_init(cfg_pin_oe_init)
    );

    // 4. 8-byte TX and RX FIFOs (flip-flop storage, FWFT)
    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_tx_fifo (
        .clk(clk), .rst_n(rst_n), .clear(cmd_clr_tx || cmd_soft_rst),
        .wr_en(tx_fifo_wr_en), .wr_data(tx_fifo_wr_data),
        .rd_en(tx_fifo_rd_en), .rd_data(tx_fifo_rd_data),
        .full(tx_fifo_full), .empty(tx_fifo_empty), .count(tx_fifo_cnt)
    );

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_rx_fifo (
        .clk(clk), .rst_n(rst_n), .clear(cmd_clr_rx || cmd_soft_rst),
        .wr_en(rx_fifo_wr_en), .wr_data(rx_fifo_wr_data),
        .rd_en(rx_fifo_rd_en), .rd_data(rx_fifo_rd_data),
        .full(rx_fifo_full), .empty(rx_fifo_empty), .count(rx_fifo_cnt)
    );

    // 5. Fractional pace maker & oversampler
    pe_pace u_pace (
        .clk(clk), .rst_n(rst_n), .en(core_busy), .rst_div(pace_rst_div),
        .div_int(cfg_div_int), .div_frac(cfg_div_frac), .os_cfg(cfg_sample[3:0]),
        .pace_tick(pace_tick), .sample_tick(sample_tick), .bit_tick(bit_tick)
    );

    // 6. Bit-serial parity and programmable 8/16-bit CRC helper
    pe_crc_parity u_crc (
        .clk(clk), .rst_n(rst_n), .clr_parity(chk_clr_parity), .clr_crc(chk_clr_crc),
        .bit_en(chk_bit_en), .data_bit(chk_data_bit),
        .parity_en(cfg_check[0]), .parity_odd(cfg_check[1]),
        .crc_en(cfg_check[2]), .crc_16(cfg_check[3]), .crc_ref(cfg_check[4]),
        .crc_poly(cfg_crc_poly), .crc_init(cfg_crc_init),
        .parity_bit(parity_bit), .parity_err(parity_err),
        .crc_res(crc_res), .crc_zero(crc_zero)
    );

    // 7. Line coder (NRZ, NRZI, Manchester, raw bypass, invert, bit stuffing)
    pe_line_coder u_lc (
        .clk(clk), .rst_n(rst_n), .clear(lc_clear),
        .mode(cfg_line[1:0]), .invert(cfg_line[2]),
        .stuff_en(cfg_line[3]), .stuff_len(cfg_line[6:4]), .nrzi_init(cfg_line[7]),
        .tx_step(lc_tx_step), .tx_bit_in(lc_tx_bit_in), .tx_half_sel(lc_tx_half_sel),
        .tx_stuff_req(lc_tx_stuff_req), .tx_bit_out(lc_tx_bit_out),
        .rx_step(lc_rx_step), .rx_bit_in(sh_rx_pin), .rx_half_sel(lc_rx_half_sel),
        .rx_bit_out(lc_rx_bit_out), .rx_bit_valid(lc_rx_bit_valid),
        .rx_stuff_skip(lc_rx_stuff_skip),
        .rx_stuff_err(lc_rx_stuff_err), .rx_manch_err(lc_rx_manch_err)
    );

    // 8. Shift engine (TX, RX, duplex, open-drain, I2C stretch, RX sample delay)
    pe_shifter u_sh (
        .clk(clk), .rst_n(rst_n), .flush(sh_flush), .start(sh_start),
        .load_en(sh_load_en), .load_data(sh_load_data),
        .cmd_dir(sh_cmd_dir), .cmd_drv_clk(sh_cmd_drv_clk),
        .cmd_use_chk(sh_cmd_use_chk), .cmd_cnt(sh_cmd_cnt),
        .cmd_oversamp(sh_cmd_oversamp), .cmd_open_drn(sh_cmd_open_drn),
        .lsb_first(cfg_shift[0]), .cpol(cfg_shift[1]), .cpha(cfg_shift[2]),
        .duplex_en(cfg_shift[4]), .drive_tx_on_rx(cfg_shift[5]),
        .rx_delay(cfg_sample[7:4]), .lc_mode(cfg_line[1:0]),
        .pace_tick(pace_tick), .sample_tick(sample_tick), .bit_tick(bit_tick),
        .sclk_in(sh_sclk_in),
        .lc_tx_step(lc_tx_step), .lc_tx_bit_in(lc_tx_bit_in),
        .lc_tx_half_sel(lc_tx_half_sel), .lc_tx_stuff_req(lc_tx_stuff_req),
        .lc_tx_bit_out(lc_tx_bit_out),
        .lc_rx_step(lc_rx_step), .lc_rx_half_sel(lc_rx_half_sel),
        .lc_rx_bit_out(lc_rx_bit_out), .lc_rx_bit_valid(lc_rx_bit_valid),
        .lc_rx_stuff_skip(lc_rx_stuff_skip),
        .chk_bit_en(chk_bit_en), .chk_data_bit(chk_data_bit),
        .tx_out(sh_tx_out), .tx_oe(sh_tx_oe), .tx_active(sh_tx_active),
        .sclk_out(sh_sclk_out), .sclk_oe(sh_sclk_oe), .sclk_active(sh_sclk_active),
        .busy(sh_busy), .done(sh_done),
        .rx_data(sh_rx_data), .rx_word(sh_rx_word), .last_rx_bit(sh_last_rx_bit)
    );

    // 9. Hybrid control core & registered protocol pin router
    pe_core u_core (
        .clk(clk), .rst_n(rst_n),
        .cmd_start(cmd_start), .cmd_stop(cmd_stop), .cmd_soft_rst(cmd_soft_rst),
        .imem_pc(core_pc), .imem_data(core_imem_data),
        .core_busy(core_busy), .core_flag_set(core_flag_set), .core_flag_clr(core_flag_clr),
        .flag_timeout(flags[1]), .flag_parity_err(flags[4]), .flag_user(flags[7]),
        .cfg_pin_tx(cfg_pin_tx), .cfg_pin_rx(cfg_pin_rx),
        .tx_stall_en(cfg_fifo_policy[0]), .rx_stall_en(cfg_fifo_policy[1]),
        .cfg_loop_init(cfg_loop_init),
        .cfg_pin_out_init(cfg_pin_out_init), .cfg_pin_oe_init(cfg_pin_oe_init),
        .uio_in_clean(uio_clean), .uio_in_rise(uio_rise), .uio_in_fall(uio_fall),
        .proto_in_clean(pin_clean), .proto_in_rise(pin_rise), .proto_in_fall(pin_fall),
        .pace_tick(pace_tick), .pace_rst_div(pace_rst_div),
        .tx_fifo_empty(tx_fifo_empty), .tx_fifo_full(tx_fifo_full),
        .tx_fifo_rd_data(tx_fifo_rd_data), .tx_fifo_rd_en(tx_fifo_rd_en),
        .rx_fifo_empty(rx_fifo_empty), .rx_fifo_full(rx_fifo_full),
        .rx_fifo_wr_data(rx_fifo_wr_data), .rx_fifo_wr_en(rx_fifo_wr_en),
        .parity_err(parity_err), .crc_zero(crc_zero),
        .chk_clr_crc(chk_clr_crc), .chk_clr_parity(chk_clr_parity),
        .lc_clear(lc_clear), .lc_rx_stuff_err(lc_rx_stuff_err), .lc_rx_manch_err(lc_rx_manch_err),
        .sh_flush(sh_flush), .sh_start(sh_start), .sh_load_en(sh_load_en),
        .sh_load_data(sh_load_data),
        .sh_cmd_dir(sh_cmd_dir), .sh_cmd_drv_clk(sh_cmd_drv_clk),
        .sh_cmd_use_chk(sh_cmd_use_chk), .sh_cmd_cnt(sh_cmd_cnt),
        .sh_cmd_oversamp(sh_cmd_oversamp), .sh_cmd_open_drn(sh_cmd_open_drn),
        .sh_rx_pin(sh_rx_pin), .sh_sclk_in(sh_sclk_in),
        .sh_tx_out(sh_tx_out), .sh_tx_oe(sh_tx_oe), .sh_tx_active(sh_tx_active),
        .sh_sclk_out(sh_sclk_out), .sh_sclk_oe(sh_sclk_oe), .sh_sclk_active(sh_sclk_active),
        .sh_busy(sh_busy), .sh_done(sh_done),
        .sh_rx_data(sh_rx_data), .sh_last_rx_bit(sh_last_rx_bit),
        .uio_out_reg(uio_out_reg), .uio_oe_reg(uio_oe_reg), .proto_out_reg(proto_out_reg)
    );

    // Register HOST_IRQ and STAT_BUSY so every output pin is driven directly by a flip-flop
    always @(posedge clk) begin
        if (!rst_n) begin
            host_irq_reg  <= 1'b0;
            stat_busy_reg <= 1'b0;
        end else begin
            host_irq_reg  <= host_irq;
            stat_busy_reg <= core_busy;
        end
    end

    assign uo_out  = {proto_out_reg, stat_busy_reg, host_irq_reg, host_miso};
    assign uio_out = uio_out_reg;
    assign uio_oe  = uio_oe_reg;

    // Collect intentionally unused bits/signals to keep lint strict and clean
    wire _unused = &{
        ena,
        host_clean[1], host_rise[2], host_rise[0], host_fall[2], host_fall[0],
        flags[6:5], flags[3:2], flags[0],
        cfg_shift[3], cfg_fifo_policy[3:2],
        parity_bit, sh_rx_word,
        1'b0
    };

endmodule

`default_nettype wire
