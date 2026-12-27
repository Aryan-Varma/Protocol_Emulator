`timescale 1ns/1ps
`default_nettype none

module tb_pe_host_spi;
    reg  clk;
    reg  rst_n;
    reg  host_cs_n;
    reg  host_sck;
    reg  host_mosi;

    wire [2:0] sync_clean;
    wire [2:0] sync_rise;
    wire [2:0] sync_fall;
    wire       miso;

    wire        reg_wr_en;
    wire [4:0]  reg_wr_addr;
    wire [7:0]  reg_wr_data;
    wire [4:0]  reg_rd_addr;
    wire [7:0]  reg_rd_data;

    wire        imem_wr_en;
    wire [5:0]  imem_wr_addr;
    wire [15:0] imem_wr_data;
    wire [5:0]  imem_rd_addr;
    wire [15:0] imem_rd_data;

    wire        tx_fifo_wr_en;
    wire [7:0]  tx_fifo_wr_data;
    reg         tx_fifo_rd_en;
    wire [7:0]  tx_fifo_rd_data;
    wire        tx_fifo_full;
    wire        tx_fifo_empty;
    wire [3:0]  tx_fifo_cnt;

    reg         rx_fifo_wr_en;
    reg  [7:0]  rx_fifo_wr_data;
    wire        rx_fifo_rd_en;
    wire [7:0]  rx_fifo_rd_data;
    wire        rx_fifo_full;
    wire        rx_fifo_empty;
    wire [3:0]  rx_fifo_cnt;

    // Simple mock register file (32 x 8) and IMEM (64 x 16)
    reg [7:0]  reg_mem [0:31];
    reg [15:0] imem    [0:63];

    integer errors;
    integer i;
    reg [7:0] rx_b0, rx_b1, rx_b2, rx_b3;

    assign reg_rd_data  = reg_mem[reg_rd_addr];
    assign imem_rd_data = imem[imem_rd_addr];

    always @(posedge clk) begin
        if (reg_wr_en)  reg_mem[reg_wr_addr] <= reg_wr_data;
        if (imem_wr_en) imem[imem_wr_addr]   <= imem_wr_data;
    end

    // Real 2-FF input synchronizer matching ui_in[2:0] = {MOSI, SCK, CS_N}
    pe_sync #(.WIDTH(3)) u_sync (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_raw    ({host_mosi, host_sck, host_cs_n}),
        .filt_len  (2'd0),
        .out_clean (sync_clean),
        .out_rise  (sync_rise),
        .out_fall  (sync_fall)
    );

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_tx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clear   (1'b0),
        .wr_en   (tx_fifo_wr_en),
        .wr_data (tx_fifo_wr_data),
        .rd_en   (tx_fifo_rd_en),
        .rd_data (tx_fifo_rd_data),
        .full    (tx_fifo_full),
        .empty   (tx_fifo_empty),
        .count   (tx_fifo_cnt)
    );

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) u_rx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clear   (1'b0),
        .wr_en   (rx_fifo_wr_en),
        .wr_data (rx_fifo_wr_data),
        .rd_en   (rx_fifo_rd_en),
        .rd_data (rx_fifo_rd_data),
        .full    (rx_fifo_full),
        .empty   (rx_fifo_empty),
        .count   (rx_fifo_cnt)
    );

    pe_host_spi dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .cs_n            (sync_clean[0]),
        .sck_rise        (sync_rise[1]),
        .sck_fall        (sync_fall[1]),
        .mosi            (sync_clean[2]),
        .miso            (miso),
        .reg_wr_en       (reg_wr_en),
        .reg_wr_addr     (reg_wr_addr),
        .reg_wr_data     (reg_wr_data),
        .reg_rd_addr     (reg_rd_addr),
        .reg_rd_data     (reg_rd_data),
        .imem_wr_en      (imem_wr_en),
        .imem_wr_addr    (imem_wr_addr),
        .imem_wr_data    (imem_wr_data),
        .imem_rd_addr    (imem_rd_addr),
        .imem_rd_data    (imem_rd_data),
        .tx_fifo_wr_en   (tx_fifo_wr_en),
        .tx_fifo_wr_data (tx_fifo_wr_data),
        .rx_fifo_rd_en   (rx_fifo_rd_en),
        .rx_fifo_rd_data (rx_fifo_rd_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task wait_clks;
        input integer n;
        integer c;
        begin
            for (c = 0; c < n; c = c + 1) begin
                @(posedge clk);
            end
        end
    endtask

    task cs_begin;
        begin
            @(negedge clk);
            host_sck  = 1'b0;
            host_cs_n = 1'b0;
            wait_clks(6);
        end
    endtask

    task cs_end;
        begin
            wait_clks(6);
            @(negedge clk);
            host_cs_n = 1'b1;
            host_mosi = 1'b0;
            wait_clks(6);
        end
    endtask

    // SPI Mode 0 byte transfer at 12 clk cycles/bit (~5 MHz SCK vs 60 MHz clk)
    task spi_xfer;
        input  [7:0] tx;
        output [7:0] rx;
        integer b;
        begin
            rx = 8'd0;
            for (b = 7; b >= 0; b = b - 1) begin
                @(negedge clk);
                host_mosi = tx[b];
                host_sck  = 1'b0;
                wait_clks(6);
                @(negedge clk);
                host_sck  = 1'b1;
                wait_clks(6);
                rx[b] = miso;
            end
            @(negedge clk);
            host_sck = 1'b0;
        end
    endtask

    task push_rx_fifo;
        input [7:0] val;
        begin
            @(negedge clk);
            rx_fifo_wr_data = val;
            rx_fifo_wr_en   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            rx_fifo_wr_en   = 1'b0;
        end
    endtask

    task pop_tx_fifo;
        output [7:0] val;
        begin
            #1;
            val = tx_fifo_rd_data;
            @(negedge clk);
            tx_fifo_rd_en = 1'b1;
            @(posedge clk);
            @(negedge clk);
            tx_fifo_rd_en = 1'b0;
        end
    endtask

    initial begin
        errors          = 0;
        rst_n           = 1'b0;
        host_cs_n       = 1'b1;
        host_sck        = 1'b0;
        host_mosi       = 1'b0;
        tx_fifo_rd_en   = 1'b0;
        rx_fifo_wr_en   = 1'b0;
        rx_fifo_wr_data = 8'h00;

        for (i = 0; i < 32; i = i + 1) reg_mem[i] = 8'h00;
        for (i = 0; i < 64; i = i + 1) imem[i]    = 16'h0000;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        wait_clks(4);

        // 1. Idle check
        if (miso !== 1'b0 || !tx_fifo_empty || !rx_fifo_empty) begin
            $display("FAIL step 1 (idle): miso=%0b tx_e=%0b rx_e=%0b", miso, tx_fifo_empty, rx_fifo_empty);
            errors = errors + 1;
        end

        // 2. Register burst write at 0x00: 0x11, 0x22, 0x33
        cs_begin();
        spi_xfer(8'h00, rx_b0);
        spi_xfer(8'h11, rx_b0);
        spi_xfer(8'h22, rx_b0);
        spi_xfer(8'h33, rx_b0);
        cs_end();
        if (reg_mem[0] !== 8'h11 || reg_mem[1] !== 8'h22 || reg_mem[2] !== 8'h33) begin
            $display("FAIL step 2 (reg burst wr): %02h %02h %02h", reg_mem[0], reg_mem[1], reg_mem[2]);
            errors = errors + 1;
        end

        // 3. Register single read (0x81) + burst read with 0x1F->0x00 wrap (0x9F)
        cs_begin();
        spi_xfer(8'h81, rx_b0);
        spi_xfer(8'h00, rx_b0);  // dummy turnaround byte
        spi_xfer(8'h00, rx_b1);
        cs_end();
        if (rx_b1 !== 8'h22) begin
            $display("FAIL step 3a (reg rd 0x81): got 0x%02h, exp 0x22", rx_b1);
            errors = errors + 1;
        end

        reg_mem[31] = 8'h7E;
        cs_begin();
        spi_xfer(8'h9F, rx_b0);  // RD reg 0x1F
        spi_xfer(8'h00, rx_b0);  // dummy
        spi_xfer(8'h00, rx_b1);  // 0x1F -> 0x7E
        spi_xfer(8'h00, rx_b2);  // wrap 0x00 -> 0x11
        spi_xfer(8'h00, rx_b3);  // 0x01 -> 0x22
        cs_end();
        if (rx_b1 !== 8'h7E || rx_b2 !== 8'h11 || rx_b3 !== 8'h22) begin
            $display("FAIL step 3b (reg wrap rd): %02h %02h %02h", rx_b1, rx_b2, rx_b3);
            errors = errors + 1;
        end

        // 4. TX FIFO burst write (0x20): 0xDE, 0xAD, 0xBE
        cs_begin();
        spi_xfer(8'h20, rx_b0);
        spi_xfer(8'hDE, rx_b0);
        spi_xfer(8'hAD, rx_b0);
        spi_xfer(8'hBE, rx_b0);
        cs_end();
        if (tx_fifo_cnt !== 4'd3) begin
            $display("FAIL step 4 (TX FIFO cnt): got %0d, exp 3", tx_fifo_cnt);
            errors = errors + 1;
        end
        pop_tx_fifo(rx_b0);
        pop_tx_fifo(rx_b1);
        pop_tx_fifo(rx_b2);
        if (rx_b0 !== 8'hDE || rx_b1 !== 8'hAD || rx_b2 !== 8'hBE || !tx_fifo_empty) begin
            $display("FAIL step 4 (TX FIFO data): %02h %02h %02h empty=%0b",
                     rx_b0, rx_b1, rx_b2, tx_fifo_empty);
            errors = errors + 1;
        end

        // 5. RX FIFO single read MUST NOT pop the next waiting byte
        push_rx_fifo(8'h12);
        push_rx_fifo(8'h34);
        push_rx_fifo(8'h56);
        cs_begin();
        spi_xfer(8'hA0, rx_b0);  // RD RX FIFO
        spi_xfer(8'h00, rx_b0);  // dummy
        spi_xfer(8'h00, rx_b1);  // should get 0x12 only
        cs_end();
        if (rx_b1 !== 8'h12 || rx_fifo_cnt !== 4'd2) begin
            $display("FAIL step 5a (RX single rd): byte=0x%02h cnt=%0d (exp 0x12, 2)",
                     rx_b1, rx_fifo_cnt);
            errors = errors + 1;
        end
        // Read remaining 2 bytes in a burst
        cs_begin();
        spi_xfer(8'hA0, rx_b0);
        spi_xfer(8'h00, rx_b0);
        spi_xfer(8'h00, rx_b1);
        spi_xfer(8'h00, rx_b2);
        cs_end();
        if (rx_b1 !== 8'h34 || rx_b2 !== 8'h56 || !rx_fifo_empty) begin
            $display("FAIL step 5b (RX burst rd): %02h %02h empty=%0b", rx_b1, rx_b2, rx_fifo_empty);
            errors = errors + 1;
        end

        // 6. IMEM single-line patch at line 42 (0x6A): 0x3374 (high byte first)
        cs_begin();
        spi_xfer(8'h6A, rx_b0);
        spi_xfer(8'h33, rx_b0);
        spi_xfer(8'h74, rx_b0);
        cs_end();
        if (imem[42] !== 16'h3374) begin
            $display("FAIL step 6 (IMEM patch 42): got 0x%04h, exp 0x3374", imem[42]);
            errors = errors + 1;
        end

        // 7. IMEM burst write from line 0 (0x40): 0x1A01, 0x9800
        cs_begin();
        spi_xfer(8'h40, rx_b0);
        spi_xfer(8'h1A, rx_b0);
        spi_xfer(8'h01, rx_b0);
        spi_xfer(8'h98, rx_b0);
        spi_xfer(8'h00, rx_b0);
        cs_end();
        if (imem[0] !== 16'h1A01 || imem[1] !== 16'h9800) begin
            $display("FAIL step 7 (IMEM burst wr): %04h %04h", imem[0], imem[1]);
            errors = errors + 1;
        end

        // 8. IMEM burst read back from line 0 (0xC0) + mid-byte CS_N abort recovery
        cs_begin();
        spi_xfer(8'hC0, rx_b0);
        spi_xfer(8'h00, rx_b0);  // dummy
        spi_xfer(8'h00, rx_b0);
        spi_xfer(8'h00, rx_b1);
        spi_xfer(8'h00, rx_b2);
        spi_xfer(8'h00, rx_b3);
        cs_end();
        if ({rx_b0, rx_b1} !== 16'h1A01 || {rx_b2, rx_b3} !== 16'h9800) begin
            $display("FAIL step 8a (IMEM rd): %02h%02h %02h%02h", rx_b0, rx_b1, rx_b2, rx_b3);
            errors = errors + 1;
        end

        // Partial 3-bit transfer aborted by raising CS_N
        cs_begin();
        for (i = 0; i < 3; i = i + 1) begin
            @(negedge clk); host_mosi = 1'b1; host_sck = 1'b0; wait_clks(6);
            @(negedge clk); host_sck = 1'b1; wait_clks(6);
        end
        @(negedge clk); host_sck = 1'b0;
        cs_end();

        // Next transaction must recover immediately (RD reg 0x02 -> 0x33)
        cs_begin();
        spi_xfer(8'h82, rx_b0);
        spi_xfer(8'h00, rx_b0);
        spi_xfer(8'h00, rx_b1);
        cs_end();
        if (rx_b1 !== 8'h33) begin
            $display("FAIL step 8b (abort recovery): got 0x%02h, exp 0x33", rx_b1);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 8 pe_host_spi checks passed (REG/FIFO/IMEM/ABORT OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_host_spi", errors);
        end
        $finish;
    end
endmodule
