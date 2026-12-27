`timescale 1ns/1ps
`default_nettype none

module tb_pe_core;
    reg         clk;
    reg         rst_n;

    // Direct host-side writes to pe_regfile_imem for fast core testing
    reg         reg_wr_en;
    reg  [4:0]  reg_wr_addr;
    reg  [7:0]  reg_wr_data;
    reg         imem_wr_en;
    reg  [5:0]  imem_wr_addr;
    reg  [15:0] imem_wr_data;
    reg         tx_host_wr_en;
    reg  [7:0]  tx_host_wr_data;
    reg         rx_host_rd_en;

    // Simulated outside chip pins
    reg  [7:0]  uio_in_raw;
    reg  [4:0]  proto_in_raw;

    // Synchronized signals
    wire [7:0]  uio_clean, uio_rise, uio_fall;
    wire [4:0]  pin_clean, pin_rise, pin_fall;

    // Core <-> regfile / IMEM
    wire [5:0]  core_pc;
    wire [15:0] core_imem_data;
    wire        core_busy;
    wire [7:0]  core_flag_set;
    wire [7:0]  core_flag_clr;
    wire [7:0]  flags;
    wire        host_irq;

    wire        cmd_start, cmd_stop, cmd_soft_rst, cmd_clr_tx, cmd_clr_rx;
    wire [15:0] cfg_div_int, cfg_crc_poly, cfg_crc_init;
    wire [7:0]  cfg_div_frac, cfg_sample, cfg_line, cfg_pin_tx, cfg_pin_rx;
    wire [7:0]  cfg_loop_init, cfg_pin_out_init, cfg_pin_oe_init;
    wire [5:0]  cfg_shift;
    wire [4:0]  cfg_check;
    wire [3:0]  cfg_fifo_policy;
    wire [1:0]  cfg_filt;

    // FIFOs
    wire        tx_fifo_rd_en, tx_fifo_full, tx_fifo_empty;
    wire [7:0]  tx_fifo_rd_data;
    wire [3:0]  tx_fifo_cnt;
    wire        rx_fifo_wr_en, rx_fifo_full, rx_fifo_empty;
    wire [7:0]  rx_fifo_wr_data, rx_fifo_rd_data;
    wire [3:0]  rx_fifo_cnt;

    // Pace / CRC / Line coder / Shifter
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

    // Final pin outputs
    wire [7:0]  uio_out_reg, uio_oe_reg;
    wire [4:0]  proto_out_reg;

    pe_sync #(.WIDTH(8)) u_sync_uio (
        .clk(clk), .rst_n(rst_n), .in_raw(uio_in_raw), .filt_len(cfg_filt),
        .out_clean(uio_clean), .out_rise(uio_rise), .out_fall(uio_fall)
    );

    pe_sync #(.WIDTH(5)) u_sync_pin (
        .clk(clk), .rst_n(rst_n), .in_raw(proto_in_raw), .filt_len(cfg_filt),
        .out_clean(pin_clean), .out_rise(pin_rise), .out_fall(pin_fall)
    );

    pe_regfile_imem u_regs (
        .clk(clk), .rst_n(rst_n),
        .reg_wr_en(reg_wr_en), .reg_wr_addr(reg_wr_addr), .reg_wr_data(reg_wr_data),
        .reg_rd_addr(5'd0), .reg_rd_data(),
        .imem_wr_en(imem_wr_en), .imem_wr_addr(imem_wr_addr), .imem_wr_data(imem_wr_data),
        .imem_rd_addr(6'd0), .imem_rd_data(),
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

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_tx_fifo (
        .clk(clk), .rst_n(rst_n), .clear(cmd_clr_tx || cmd_soft_rst),
        .wr_en(tx_host_wr_en), .wr_data(tx_host_wr_data),
        .rd_en(tx_fifo_rd_en), .rd_data(tx_fifo_rd_data),
        .full(tx_fifo_full), .empty(tx_fifo_empty), .count(tx_fifo_cnt)
    );

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_rx_fifo (
        .clk(clk), .rst_n(rst_n), .clear(cmd_clr_rx || cmd_soft_rst),
        .wr_en(rx_fifo_wr_en), .wr_data(rx_fifo_wr_data),
        .rd_en(rx_host_rd_en), .rd_data(rx_fifo_rd_data),
        .full(rx_fifo_full), .empty(rx_fifo_empty), .count(rx_fifo_cnt)
    );

    pe_pace u_pace (
        .clk(clk), .rst_n(rst_n), .en(core_busy), .rst_div(pace_rst_div),
        .div_int(cfg_div_int), .div_frac(cfg_div_frac), .os_cfg(cfg_sample[3:0]),
        .pace_tick(pace_tick), .sample_tick(sample_tick), .bit_tick(bit_tick)
    );

    pe_crc_parity u_crc (
        .clk(clk), .rst_n(rst_n), .clr_parity(chk_clr_parity), .clr_crc(chk_clr_crc),
        .bit_en(chk_bit_en), .data_bit(chk_data_bit),
        .parity_en(cfg_check[0]), .parity_odd(cfg_check[1]),
        .crc_en(cfg_check[2]), .crc_16(cfg_check[3]), .crc_ref(cfg_check[4]),
        .crc_poly(cfg_crc_poly), .crc_init(cfg_crc_init),
        .parity_bit(parity_bit), .parity_err(parity_err),
        .crc_res(crc_res), .crc_zero(crc_zero)
    );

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

    pe_core dut (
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

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer errors;
    integer i;
    integer cyc;
    integer spi_bit;
    reg [7:0] spi_slave_tx;
    reg [7:0] spi_mosi_cap;
    reg       prev_sclk;

    task wr_reg;
        input [4:0] addr;
        input [7:0] val;
        begin
            @(negedge clk);
            reg_wr_en = 1'b1; reg_wr_addr = addr; reg_wr_data = val;
            @(posedge clk);
            @(negedge clk);
            reg_wr_en = 1'b0;
        end
    endtask

    task wr_imem;
        input [5:0]  addr;
        input [15:0] val;
        begin
            @(negedge clk);
            imem_wr_en = 1'b1; imem_wr_addr = addr; imem_wr_data = val;
            @(posedge clk);
            @(negedge clk);
            imem_wr_en = 1'b0;
        end
    endtask

    task push_tx;
        input [7:0] val;
        begin
            @(negedge clk);
            tx_host_wr_en = 1'b1; tx_host_wr_data = val;
            @(posedge clk);
            @(negedge clk);
            tx_host_wr_en = 1'b0;
        end
    endtask

    task push_rx_wait_done;
        input integer max_cycs;
        integer k;
        begin
            k = 0;
            // Wait for core_busy to assert after cmd_start
            while (!core_busy && k < 10) begin
                @(posedge clk); #1; k = k + 1;
            end
            while (core_busy && k < max_cycs) begin
                @(posedge clk); #1; k = k + 1;
            end
        end
    endtask

    task clr_all_flags;
        begin
            wr_reg(5'h02, 8'hFF);
        end
    endtask

    initial begin
        errors          = 0;
        rst_n           = 1'b0;
        reg_wr_en       = 1'b0; reg_wr_addr = 5'd0; reg_wr_data = 8'd0;
        imem_wr_en      = 1'b0; imem_wr_addr = 6'd0; imem_wr_data = 16'd0;
        tx_host_wr_en   = 1'b0; tx_host_wr_data = 8'd0;
        rx_host_rd_en   = 1'b0;
        uio_in_raw      = 8'h00;
        proto_in_raw    = 5'h00;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk); #1;

        // 1. Reset safety: halted, all uio_oe released (0)
        if (core_busy !== 1'b0 || uio_oe_reg !== 8'h00 || uio_out_reg !== 8'h00 || proto_out_reg !== 5'h00) begin
            $display("FAIL step 1 (reset): busy=%0b oe=%02h out=%02h p=%02h",
                     core_busy, uio_oe_reg, uio_out_reg, proto_out_reg);
            errors = errors + 1;
        end

        // 2. SET (assign/set/clr/tog) + DELAY (raw clk) + HALT SET_DONE=1
        wr_imem(6'd0, 16'h14FF); // SET uio_oe = 0xFF
        wr_imem(6'd1, 16'h100F); // SET uio_out = 0x0F
        wr_imem(6'd2, 16'h11F0); // SET uio_out |= 0xF0 -> 0xFF
        wr_imem(6'd3, 16'h1205); // SET uio_out &= ~0x05 -> 0xFA
        wr_imem(6'd4, 16'h13FF); // SET uio_out ^= 0xFF -> 0x05
        wr_imem(6'd5, 16'h1901); // SET proto_out |= 0x01
        wr_imem(6'd6, 16'h0804); // DELAY 5 raw clocks (COUNT=4)
        wr_imem(6'd7, 16'h9800); // HALT SET_DONE=1
        wr_reg(5'h00, 8'h01);    // START
        push_rx_wait_done(40);
        repeat (2) @(posedge clk); #1;
        if (uio_oe_reg !== 8'hFF || uio_out_reg !== 8'h05 || proto_out_reg !== 5'h01 || flags !== 8'h01) begin
            $display("FAIL step 2 (SET/DELAY/HALT): oe=%02h out=%02h p=%02h flags=%02h",
                     uio_oe_reg, uio_out_reg, proto_out_reg, flags);
            errors = errors + 1;
        end

        // 3. LOOP (LOAD_LOOP_IMM=2 -> 3 passes) + FLAG + BR
        clr_all_flags();
        wr_imem(6'd0, 16'h7A02); // CTRL LOAD_LOOP_IMM = 2
        wr_imem(6'd1, 16'h1301); // SET uio_out ^= 0x01 (toggle bit 0 -> runs 3 times)
        wr_imem(6'd2, 16'h5001); // LOOP target=1 (reload=0)
        wr_imem(6'd3, 16'h8080); // FLAG set USER_FLAG (0x80)
        wr_imem(6'd4, 16'h6A06); // BR USER_FLAG -> line 6
        wr_imem(6'd5, 16'h1302); // (skipped!) toggle bit 1
        wr_imem(6'd6, 16'h8180); // FLAG clr USER_FLAG
        wr_imem(6'd7, 16'h9800); // HALT SET_DONE=1
        wr_reg(5'h18, 8'h00);    // PIN_OUT_INIT = 0x00
        wr_reg(5'h19, 8'hFF);    // PIN_OE_INIT  = 0xFF
        wr_reg(5'h00, 8'h01);    // START
        push_rx_wait_done(40);
        repeat (2) @(posedge clk); #1;
        // 3 toggles of bit 0 from 0 -> 1; bit 1 skipped -> 0x01; USER_FLAG cleared -> flags=0x01
        if (uio_out_reg !== 8'h01 || flags !== 8'h01) begin
            $display("FAIL step 3 (LOOP/FLAG/BR): out=%02h flags=%02h (exp 01, 01)", uio_out_reg, flags);
            errors = errors + 1;
        end

        // 4. WAIT rising edge + WAIT timeout (TOUT_VAL=0 -> 8 pace ticks) + CLR_TIMEOUT
        clr_all_flags();
        wr_reg(5'h06, 8'h01);    // DIV_INT = 1 -> 2 clocks/pace tick
        wr_reg(5'h07, 8'h00);
        wr_imem(6'd0, 16'h2280); // WAIT uio_in[2] rising edge (no timeout)
        wr_imem(6'd1, 16'h2260); // WAIT uio_in[2] high (TOUT_EN=1, TOUT_VAL=0 -> 8 pace ticks)
        wr_imem(6'd2, 16'h6504); // BR TIMEOUT -> line 4
        wr_imem(6'd3, 16'h9000); // (skipped) HALT without DONE
        wr_imem(6'd4, 16'h7700); // CTRL CLR_TIMEOUT
        wr_imem(6'd5, 16'h9800); // HALT SET_DONE=1
        wr_reg(5'h00, 8'h01);    // START
        repeat (6) @(posedge clk);
        if (!core_busy || core_pc !== 6'd0) begin
            $display("FAIL step 4a: expected waiting at pc=0, busy=%0b pc=%0d", core_busy, core_pc);
            errors = errors + 1;
        end
        // Pulse uio_in[2] high for 4 clocks then low so second WAIT times out
        @(negedge clk); uio_in_raw[2] = 1'b1;
        repeat (1) @(posedge clk);
        @(negedge clk); uio_in_raw[2] = 1'b0;
        push_rx_wait_done(80);
        repeat (2) @(posedge clk); #1;
        if (core_busy || flags !== 8'h01 || core_pc !== 6'd5) begin
            $display("FAIL step 4b (WAIT/TOUT): busy=%0b flags=%02h pc=%0d (exp 0, 01, 5)",
                     core_busy, flags, core_pc);
            errors = errors + 1;
        end

        // 5. FIFO TX stall (default TX_STALL_EN=1) + RX overflow flag (RX_STALL_EN=0)
        clr_all_flags();
        wr_reg(5'h00, 8'h18);    // CLR_TX | CLR_RX
        wr_imem(6'd0, 16'h4000); // FIFO TX -> shifter (should stall while TX empty!)
        wr_imem(6'd1, 16'h9800); // HALT SET_DONE=1
        wr_reg(5'h00, 8'h01);    // START
        repeat (8) @(posedge clk); #1;
        if (!core_busy || core_pc !== 6'd0 || flags !== 8'h00) begin
            $display("FAIL step 5a (TX stall): busy=%0b pc=%0d flags=%02h", core_busy, core_pc, flags);
            errors = errors + 1;
        end
        push_tx(8'hA5);          // Unstall by pushing one byte
        push_rx_wait_done(20);
        if (core_busy || flags !== 8'h01 || !tx_fifo_empty) begin
            $display("FAIL step 5b (TX unstall): busy=%0b flags=%02h tx_e=%0b",
                     core_busy, flags, tx_fifo_empty);
            errors = errors + 1;
        end

        // Fill RX FIFO with 8 bytes via script, then push 9th -> RX_OVERFLOW (flags[3])
        clr_all_flags();
        wr_imem(6'd0, 16'h7A08); // LOOP_INIT imm = 8 -> 9 pushes!
        wr_imem(6'd1, 16'h4400); // FIFO shifter -> RX
        wr_imem(6'd2, 16'h5001); // LOOP -> line 1
        wr_imem(6'd3, 16'h9800); // HALT SET_DONE=1
        wr_reg(5'h00, 8'h01);
        push_rx_wait_done(60);
        if (core_busy || rx_fifo_cnt !== 4'd8 || flags !== 8'h09) begin
            $display("FAIL step 5c (RX ovf): busy=%0b cnt=%0d flags=%02h (exp 0, 8, 09)",
                     core_busy, rx_fifo_cnt, flags);
            errors = errors + 1;
        end

        // 6. Full SPI Mode 0 duplex (TX=0xA5, RX=0x3C) @ 5 MHz + CRC-8/SMBUS (0x72)
        wr_reg(5'h00, 8'h04);    // SOFT_RESET (wipes flags/FIFOs, keeps IMEM)
        repeat (2) @(posedge clk);
        wr_reg(5'h06, 8'h05);    // DIV_INT = 5 -> 6 clk/half-cycle (5 MHz SCLK at 60 MHz)
        wr_reg(5'h07, 8'h00);
        wr_reg(5'h0A, 8'h00);    // SHIFT_CFG: MSB-first, CPOL=0, CPHA=0
        wr_reg(5'h0B, 8'h00);    // LINE_CFG: NRZ
        wr_reg(5'h0C, 8'h04);    // CHECK_CFG: crc_en=1, 8-bit, normal
        wr_reg(5'h0D, 8'h07);    // CRC_POLY = 0x07 (SMBUS)
        wr_reg(5'h0F, 8'h00);    // CRC_INIT = 0x00
        wr_reg(5'h13, 8'h10);    // PIN_CFG_TX: sclk=uio[1], tx=uio[0]
        wr_reg(5'h14, 8'h12);    // PIN_CFG_RX: sclk_in=uio[1], rx=uio[2]
        wr_reg(5'h18, 8'h00);    // PIN_OUT_INIT: SCLK idle low
        wr_reg(5'h19, 8'h03);    // PIN_OE_INIT: uio[1:0] outputs, uio[2] input

        wr_imem(6'd0, 16'h7100); // CTRL CLR_CRC
        wr_imem(6'd1, 16'h1A01); // SET proto_out[0] (CS_N) low
        wr_imem(6'd2, 16'h4000); // FIFO TX -> shifter
        wr_imem(6'd3, 16'h3B70); // SHIFT duplex, drv_clk=1, use_chk=1, 8 bits
        wr_imem(6'd4, 16'h4400); // FIFO shifter -> RX
        wr_imem(6'd5, 16'h1901); // SET proto_out[0] (CS_N) high
        wr_imem(6'd6, 16'h9800); // HALT SET_DONE=1

        spi_slave_tx = 8'h3C;
        spi_mosi_cap = 8'h00;
        spi_bit      = 7;
        uio_in_raw[2] = spi_slave_tx[7];
        push_tx(8'hA5);
        wr_reg(5'h00, 8'h01);    // START

        // Interactive SPI slave model watching registered pads uio_out_reg[1:0]
        prev_sclk = 1'b0;
        cyc = 0;
        while (cyc < 200 && (core_busy || cyc < 10)) begin
            @(posedge clk); #1;
            if (uio_out_reg[1] && !prev_sclk) begin
                // Rising edge: sample MOSI (uio_out_reg[0])
                if (spi_bit >= 0) spi_mosi_cap[spi_bit] = uio_out_reg[0];
            end else if (!uio_out_reg[1] && prev_sclk) begin
                // Falling edge: drive next MISO bit onto uio_in_raw[2]
                spi_bit = spi_bit - 1;
                if (spi_bit >= 0) uio_in_raw[2] = spi_slave_tx[spi_bit];
            end
            prev_sclk = uio_out_reg[1];
            cyc = cyc + 1;
        end
        repeat (2) @(posedge clk); #1;
        if (spi_mosi_cap !== 8'hA5 || rx_fifo_rd_data !== 8'h3C || rx_fifo_cnt !== 4'd1 ||
            crc_res !== 16'h0072 || proto_out_reg[0] !== 1'b1 || flags !== 8'h01) begin
            $display("FAIL step 6 (SPI+CRC): mosi=%02h rx=%02h cnt=%0d crc=%04h cs=%0b flags=%02h",
                     spi_mosi_cap, rx_fifo_rd_data, rx_fifo_cnt, crc_res, proto_out_reg[0], flags);
            errors = errors + 1;
        end

        // 7. BR RX_PIN_LIVE + cmd_stop holds pins + SOFT_RESET releases uio_oe while keeping IMEM
        clr_all_flags();
        wr_reg(5'h14, 8'h15);    // rx_pin_sel = uio[5]
        wr_reg(5'h18, 8'h04);    // PIN_OUT_INIT = 0x04
        wr_reg(5'h19, 8'h04);    // PIN_OE_INIT  = 0x04
        wr_imem(6'd0, 16'h6902); // BR RX_PIN_LIVE -> line 2
        wr_imem(6'd1, 16'h9000); // HALT (no DONE)
        wr_imem(6'd2, 16'h0FFF); // DELAY 2048 raw clocks (so cmd_stop can interrupt)
        wr_imem(6'd3, 16'h9800); // HALT SET_DONE=1

        // Low -> falls through to HALT at line 1 (no DONE)
        @(negedge clk); uio_in_raw[5] = 1'b0;
        repeat (4) @(posedge clk);
        wr_reg(5'h00, 8'h01);
        push_rx_wait_done(20);
        if (core_busy || flags !== 8'h00 || core_pc !== 6'd1) begin
            $display("FAIL step 7a (BR low): busy=%0b flags=%02h pc=%0d", core_busy, flags, core_pc);
            errors = errors + 1;
        end

        // High -> jumps to line 2 (long DELAY), stop holds base_uio_out=0x04, SOFT_RESET drops oe=0
        @(negedge clk); uio_in_raw[5] = 1'b1;
        repeat (4) @(posedge clk);
        wr_reg(5'h00, 8'h01);    // START
        repeat (6) @(posedge clk); #1;
        if (!core_busy || core_pc !== 6'd2) begin
            $display("FAIL step 7b (BR high): busy=%0b pc=%0d", core_busy, core_pc);
            errors = errors + 1;
        end
        wr_reg(5'h00, 8'h02);    // STOP
        repeat (3) @(posedge clk); #1;
        if (core_busy || uio_out_reg !== 8'h04 || uio_oe_reg !== 8'h04) begin
            $display("FAIL step 7c (STOP): busy=%0b out=%02h oe=%02h",
                     core_busy, uio_out_reg, uio_oe_reg);
            errors = errors + 1;
        end
        wr_reg(5'h00, 8'h04);    // SOFT_RESET
        repeat (3) @(posedge clk); #1;
        if (core_busy || uio_oe_reg !== 8'h00 || core_imem_data !== 16'h6902) begin
            $display("FAIL step 7d (SOFT_RESET): busy=%0b oe=%02h imem0=%04h",
                     core_busy, uio_oe_reg, core_imem_data);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 7 pe_core checks passed (SET/LOOP/WAIT/FIFO/SPI+CRC/BR/RST OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_core", errors);
        end
        $finish;
    end
endmodule
