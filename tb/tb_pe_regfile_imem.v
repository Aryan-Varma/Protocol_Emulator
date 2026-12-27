`timescale 1ns/1ps
`default_nettype none

module tb_pe_regfile_imem;
    reg         clk;
    reg         rst_n;
    reg         reg_wr_en;
    reg  [4:0]  reg_wr_addr;
    reg  [7:0]  reg_wr_data;
    reg  [4:0]  reg_rd_addr;
    wire [7:0]  reg_rd_data;

    reg         imem_wr_en;
    reg  [5:0]  imem_wr_addr;
    reg  [15:0] imem_wr_data;
    reg  [5:0]  imem_rd_addr;
    wire [15:0] imem_rd_data;

    reg  [5:0]  core_pc;
    wire [15:0] core_imem_data;

    reg         core_busy;
    reg  [7:0]  core_flag_set;
    reg  [7:0]  core_flag_clr;
    reg         tx_empty;
    reg         tx_full;
    reg  [3:0]  tx_count;
    reg         rx_empty;
    reg         rx_full;
    reg  [3:0]  rx_count;
    reg  [15:0] crc_res;
    reg  [7:0]  pin_mon_io;

    wire        cmd_start;
    wire        cmd_stop;
    wire        cmd_soft_rst;
    wire        cmd_clr_tx;
    wire        cmd_clr_rx;
    wire [7:0]  flags;
    wire        host_irq;

    wire [15:0] cfg_div_int;
    wire [7:0]  cfg_div_frac;
    wire [7:0]  cfg_sample;
    wire [5:0]  cfg_shift;
    wire [7:0]  cfg_line;
    wire [4:0]  cfg_check;
    wire [15:0] cfg_crc_poly;
    wire [15:0] cfg_crc_init;
    wire [7:0]  cfg_pin_tx;
    wire [7:0]  cfg_pin_rx;
    wire [3:0]  cfg_fifo_policy;
    wire [7:0]  cfg_loop_init;
    wire [1:0]  cfg_filt;
    wire [7:0]  cfg_pin_out_init;
    wire [7:0]  cfg_pin_oe_init;

    integer errors;

    pe_regfile_imem dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .reg_wr_en        (reg_wr_en),
        .reg_wr_addr      (reg_wr_addr),
        .reg_wr_data      (reg_wr_data),
        .reg_rd_addr      (reg_rd_addr),
        .reg_rd_data      (reg_rd_data),
        .imem_wr_en       (imem_wr_en),
        .imem_wr_addr     (imem_wr_addr),
        .imem_wr_data     (imem_wr_data),
        .imem_rd_addr     (imem_rd_addr),
        .imem_rd_data     (imem_rd_data),
        .core_pc          (core_pc),
        .core_imem_data   (core_imem_data),
        .core_busy        (core_busy),
        .core_flag_set    (core_flag_set),
        .core_flag_clr    (core_flag_clr),
        .tx_empty         (tx_empty),
        .tx_full          (tx_full),
        .tx_count         (tx_count),
        .rx_empty         (rx_empty),
        .rx_full          (rx_full),
        .rx_count         (rx_count),
        .crc_res          (crc_res),
        .pin_mon_io       (pin_mon_io),
        .cmd_start        (cmd_start),
        .cmd_stop         (cmd_stop),
        .cmd_soft_rst     (cmd_soft_rst),
        .cmd_clr_tx       (cmd_clr_tx),
        .cmd_clr_rx       (cmd_clr_rx),
        .flags            (flags),
        .host_irq         (host_irq),
        .cfg_div_int      (cfg_div_int),
        .cfg_div_frac     (cfg_div_frac),
        .cfg_sample       (cfg_sample),
        .cfg_shift        (cfg_shift),
        .cfg_line         (cfg_line),
        .cfg_check        (cfg_check),
        .cfg_crc_poly     (cfg_crc_poly),
        .cfg_crc_init     (cfg_crc_init),
        .cfg_pin_tx       (cfg_pin_tx),
        .cfg_pin_rx       (cfg_pin_rx),
        .cfg_fifo_policy  (cfg_fifo_policy),
        .cfg_loop_init    (cfg_loop_init),
        .cfg_filt         (cfg_filt),
        .cfg_pin_out_init (cfg_pin_out_init),
        .cfg_pin_oe_init  (cfg_pin_oe_init)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task wr_reg;
        input [4:0] addr;
        input [7:0] val;
        begin
            @(negedge clk);
            reg_wr_en   = 1'b1;
            reg_wr_addr = addr;
            reg_wr_data = val;
            @(posedge clk);
            @(negedge clk);
            reg_wr_en   = 1'b0;
            #1;
        end
    endtask

    task check_rd;
        input [4:0] addr;
        input [7:0] expected;
        input integer step;
        begin
            reg_rd_addr = addr;
            #1;
            if (reg_rd_data !== expected) begin
                $display("FAIL step %0d addr 0x%02h: got 0x%02h, exp 0x%02h",
                         step, addr, reg_rd_data, expected);
                errors = errors + 1;
            end
        end
    endtask

    task wr_imem;
        input [5:0]  addr;
        input [15:0] val;
        begin
            @(negedge clk);
            imem_wr_en   = 1'b1;
            imem_wr_addr = addr;
            imem_wr_data = val;
            @(posedge clk);
            @(negedge clk);
            imem_wr_en   = 1'b0;
            #1;
        end
    endtask

    initial begin
        errors        = 0;
        rst_n         = 1'b0;
        reg_wr_en     = 1'b0;
        reg_wr_addr   = 5'd0;
        reg_wr_data   = 8'd0;
        reg_rd_addr   = 5'd0;
        imem_wr_en    = 1'b0;
        imem_wr_addr  = 6'd0;
        imem_wr_data  = 16'd0;
        imem_rd_addr  = 6'd0;
        core_pc       = 6'd0;
        core_busy     = 1'b0;
        core_flag_set = 8'd0;
        core_flag_clr = 8'd0;
        tx_empty      = 1'b1;
        tx_full       = 1'b0;
        tx_count      = 4'd0;
        rx_empty      = 1'b1;
        rx_full       = 1'b0;
        rx_count      = 4'd0;
        crc_res       = 16'h0000;
        pin_mon_io    = 8'h00;

        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        #1;

        // 1. Reset defaults
        check_rd(5'h01, 8'h16, 1);  // HALTED | TX_EMPTY | RX_EMPTY
        check_rd(5'h02, 8'h00, 1);  // FLAGS
        check_rd(5'h13, 8'h10, 1);  // PIN_CFG_TX default
        check_rd(5'h14, 8'h10, 1);  // PIN_CFG_RX default
        check_rd(5'h15, 8'h01, 1);  // FIFO_POLICY: TX_STALL_EN=1
        check_rd(5'h19, 8'h00, 1);  // PIN_OE_INIT: listen-only
        if (host_irq !== 1'b0 || imem_rd_data !== 16'h0000) begin
            $display("FAIL step 1: host_irq=%0b imem0=0x%04h", host_irq, imem_rd_data);
            errors = errors + 1;
        end

        // 2. CMD strobes pulse for exactly 1 clock tick and read back 0x00
        @(negedge clk);
        reg_wr_en   = 1'b1;
        reg_wr_addr = 5'h00;
        reg_wr_data = 8'b0001_1011; // START, STOP, CLR_TX, CLR_RX
        @(posedge clk);
        #1;
        if (cmd_start !== 1'b1 || cmd_stop !== 1'b1 || cmd_soft_rst !== 1'b0 ||
            cmd_clr_tx !== 1'b1 || cmd_clr_rx !== 1'b1) begin
            $display("FAIL step 2a: CMD strobes did not assert");
            errors = errors + 1;
        end
        @(negedge clk);
        reg_wr_en = 1'b0;
        @(posedge clk);
        #1;
        if (cmd_start || cmd_stop || cmd_soft_rst || cmd_clr_tx || cmd_clr_rx) begin
            $display("FAIL step 2b: CMD strobes held longer than 1 tick");
            errors = errors + 1;
        end
        check_rd(5'h00, 8'h00, 2);

        // 3. R/W config registers, spare-bit masking, and spare addresses 0x1B..0x1F
        wr_reg(5'h06, 8'h34);
        wr_reg(5'h07, 8'h12);
        wr_reg(5'h08, 8'h8D);
        wr_reg(5'h09, 8'h3F);
        wr_reg(5'h0A, 8'hFF); // Spare [7:6] must mask to 0 -> 0x3F
        wr_reg(5'h0B, 8'hC9);
        wr_reg(5'h0C, 8'hFF); // Spare [7:5] must mask to 0 -> 0x1F
        wr_reg(5'h0D, 8'h21);
        wr_reg(5'h0E, 8'h10);
        wr_reg(5'h0F, 8'hEF);
        wr_reg(5'h10, 8'hBE);
        wr_reg(5'h13, 8'h98);
        wr_reg(5'h14, 8'hA3);
        wr_reg(5'h15, 8'hF3); // Spare [7:4] must mask to 0 -> 0x03
        wr_reg(5'h16, 8'h07);
        wr_reg(5'h17, 8'hFE); // Spare [7:2] must mask to 0 -> 0x02
        wr_reg(5'h18, 8'hAA);
        wr_reg(5'h19, 8'h55);
        wr_reg(5'h1B, 8'h99); // Spare address

        check_rd(5'h06, 8'h34, 3);
        check_rd(5'h07, 8'h12, 3);
        check_rd(5'h08, 8'h8D, 3);
        check_rd(5'h09, 8'h3F, 3);
        check_rd(5'h0A, 8'h3F, 3);
        check_rd(5'h0B, 8'hC9, 3);
        check_rd(5'h0C, 8'h1F, 3);
        check_rd(5'h0D, 8'h21, 3);
        check_rd(5'h0E, 8'h10, 3);
        check_rd(5'h0F, 8'hEF, 3);
        check_rd(5'h10, 8'hBE, 3);
        check_rd(5'h13, 8'h98, 3);
        check_rd(5'h14, 8'hA3, 3);
        check_rd(5'h15, 8'h03, 3);
        check_rd(5'h16, 8'h07, 3);
        check_rd(5'h17, 8'h02, 3);
        check_rd(5'h18, 8'hAA, 3);
        check_rd(5'h19, 8'h55, 3);
        check_rd(5'h1B, 8'h00, 3);
        if (cfg_div_int !== 16'h1234 || cfg_crc_poly !== 16'h1021 ||
            cfg_crc_init !== 16'hBEEF || cfg_filt !== 2'd2 ||
            cfg_shift !== 6'h3F || cfg_check !== 5'h1F || cfg_fifo_policy !== 4'h3) begin
            $display("FAIL step 3: live config output mismatch");
            errors = errors + 1;
        end

        // 4. Read-only live monitors reject writes
        core_busy  = 1'b1;
        core_pc    = 6'd42;
        tx_empty   = 1'b0;
        tx_full    = 1'b1;
        tx_count   = 4'd8;
        rx_empty   = 1'b0;
        rx_full    = 1'b0;
        rx_count   = 4'd3;
        crc_res    = 16'h29B1;
        pin_mon_io = 8'hC6;
        wr_reg(5'h01, 8'h00);
        wr_reg(5'h04, 8'h00);
        wr_reg(5'h05, 8'h00);
        wr_reg(5'h11, 8'h00);
        wr_reg(5'h1A, 8'h00);
        check_rd(5'h01, 8'h09, 4); // BUSY [0] | TX_FULL [3]
        check_rd(5'h04, 8'h38, 4); // {rx=3, tx=8}
        check_rd(5'h05, 8'd42, 4);
        check_rd(5'h11, 8'hB1, 4);
        check_rd(5'h12, 8'h29, 4);
        check_rd(5'h1A, 8'hC6, 4);

        // 5. FLAGS W1C vs simultaneous core_flag_set priority + ERR_ANY check
        // First confirm DONE + USER_FLAG alone do NOT set ERR_ANY (STATUS[7])
        @(negedge clk);
        core_flag_set = 8'h81;
        @(posedge clk);
        @(negedge clk);
        core_flag_set = 8'h00;
        #1;
        check_rd(5'h02, 8'h81, 5);
        check_rd(5'h01, 8'h09, 5); // ERR_ANY still 0

        // Clear USER_FLAG via core_flag_clr, set TIMEOUT + CRC_ERR
        @(negedge clk);
        core_flag_clr = 8'h80;
        core_flag_set = 8'h22;
        @(posedge clk);
        @(negedge clk);
        core_flag_clr = 8'h00;
        core_flag_set = 8'h00;
        #1;
        check_rd(5'h02, 8'h23, 5); // DONE | TIMEOUT | CRC_ERR
        check_rd(5'h01, 8'h89, 5); // ERR_ANY now 1

        // Simultaneous W1C (DONE | TIMEOUT) + set (TIMEOUT | PARITY_ERR) -> TIMEOUT stays 1!
        @(negedge clk);
        reg_wr_en     = 1'b1;
        reg_wr_addr   = 5'h02;
        reg_wr_data   = 8'h03;
        core_flag_set = 8'h12;
        @(posedge clk);
        @(negedge clk);
        reg_wr_en     = 1'b0;
        core_flag_set = 8'h00;
        #1;
        check_rd(5'h02, 8'h32, 5); // TIMEOUT | PARITY_ERR | CRC_ERR

        // 6. HOST_IRQ sources: IRQ_MASK, IRQ_ON_RX_NE, IRQ_ON_TX_LOW (tx_count <= 2)
        if (host_irq !== 1'b0) errors = errors + 1;
        wr_reg(5'h03, 8'h10); // Enable PARITY_ERR IRQ
        #1;
        if (host_irq !== 1'b1) begin
            $display("FAIL step 6a: IRQ_MASK did not assert host_irq");
            errors = errors + 1;
        end
        check_rd(5'h01, 8'hC9, 6); // ERR_ANY | IRQ_PENDING | TX_FULL | BUSY
        wr_reg(5'h03, 8'h00);
        #1;
        if (host_irq !== 1'b0) errors = errors + 1;

        wr_reg(5'h15, 8'h04); // IRQ_ON_RX_NE=1 (rx_empty is currently 0)
        #1;
        if (host_irq !== 1'b1) begin
            $display("FAIL step 6b: IRQ_ON_RX_NE did not assert host_irq");
            errors = errors + 1;
        end
        rx_empty = 1'b1;
        #1;
        if (host_irq !== 1'b0) errors = errors + 1;

        wr_reg(5'h15, 8'h08); // IRQ_ON_TX_LOW=1
        tx_count = 4'd3;
        #1;
        if (host_irq !== 1'b0) errors = errors + 1;
        tx_count = 4'd2;
        #1;
        if (host_irq !== 1'b1) begin
            $display("FAIL step 6c: IRQ_ON_TX_LOW did not assert at count=2");
            errors = errors + 1;
        end

        // 7. IMEM dual-port read/write (lines 0, 42, 63)
        wr_imem(6'd0,  16'h1A01);
        wr_imem(6'd42, 16'h3374);
        wr_imem(6'd63, 16'h9800);
        imem_rd_addr = 6'd0;  core_pc = 6'd63; #1;
        if (imem_rd_data !== 16'h1A01 || core_imem_data !== 16'h9800) begin
            $display("FAIL step 7a: host=0x%04h core=0x%04h", imem_rd_data, core_imem_data);
            errors = errors + 1;
        end
        imem_rd_addr = 6'd42; core_pc = 6'd42; #1;
        if (imem_rd_data !== 16'h3374 || core_imem_data !== 16'h3374) begin
            $display("FAIL step 7b: host=0x%04h core=0x%04h", imem_rd_data, core_imem_data);
            errors = errors + 1;
        end

        // 8. SOFT_RESET clears FLAGS and pulses cmd_soft_rst, but keeps IMEM & config
        @(negedge clk);
        reg_wr_en   = 1'b1;
        reg_wr_addr = 5'h00;
        reg_wr_data = 8'h04; // SOFT_RESET
        @(posedge clk);
        #1;
        if (cmd_soft_rst !== 1'b1 || flags !== 8'h00) begin
            $display("FAIL step 8a: soft_rst=%0b flags=0x%02h", cmd_soft_rst, flags);
            errors = errors + 1;
        end
        @(negedge clk);
        reg_wr_en = 1'b0;
        #1;
        check_rd(5'h06, 8'h34, 8);
        if (core_imem_data !== 16'h3374) begin
            $display("FAIL step 8b: SOFT_RESET wiped IMEM line 42");
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 8 pe_regfile_imem checks passed (REGS/W1C/IRQ/IMEM/SOFT_RST OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_regfile_imem", errors);
        end
        $finish;
    end
endmodule
