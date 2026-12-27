`timescale 1ns/1ps
`default_nettype none

module tb_pe_fifo;
    reg        clk;
    reg        rst_n;
    reg        clear;
    reg        wr_en;
    reg  [7:0] wr_data;
    reg        rd_en;
    wire [7:0] rd_data;
    wire       full;
    wire       empty;
    wire [3:0] count;

    integer errors;
    integer i;
    reg [7:0] exp_val;

    pe_fifo #(.DATA_W(8), .ADDR_W(3)) dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .clear   (clear),
        .wr_en   (wr_en),
        .wr_data (wr_data),
        .rd_en   (rd_en),
        .rd_data (rd_data),
        .full    (full),
        .empty   (empty),
        .count   (count)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task check_byte;
        input [7:0] actual;
        input [7:0] expected;
        input integer step;
        begin
            if (actual !== expected) begin
                $display("FAIL step %0d: got byte 0x%02h, expected 0x%02h", step, actual, expected);
                errors = errors + 1;
            end
        end
    endtask

    task check_cnt;
        input [3:0] actual;
        input [3:0] expected;
        input integer step;
        begin
            if (actual !== expected) begin
                $display("FAIL step %0d: got count %0d, expected %0d", step, actual, expected);
                errors = errors + 1;
            end
        end
    endtask

    task check_flag;
        input actual;
        input expected;
        input integer step;
        begin
            if (actual !== expected) begin
                $display("FAIL step %0d: got flag %0b, expected %0b", step, actual, expected);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        errors  = 0;
        rst_n   = 1'b0;
        clear   = 1'b0;
        wr_en   = 1'b0;
        wr_data = 8'h00;
        rd_en   = 1'b0;

        // 1. Reset state
        repeat (2) @(posedge clk);
        #1;
        check_flag(empty, 1'b1, 1);
        check_flag(full,  1'b0, 1);
        check_cnt(count,  4'd0, 1);
        check_byte(rd_data, 8'h00, 1);

        // Release reset
        @(negedge clk);
        rst_n = 1'b1;

        // 2. Fill all 8 slots (0xA0..0xA7)
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk);
            wr_en   = 1'b1;
            wr_data = 8'hA0 + i[7:0];
            @(posedge clk);
        end
        @(negedge clk);
        wr_en = 1'b0;
        #1;
        check_flag(full,  1'b1, 2);
        check_flag(empty, 1'b0, 2);
        check_cnt(count,  4'd8, 2);
        check_byte(rd_data, 8'hA0, 2);

        // 3. Extra write while full must be ignored
        @(negedge clk);
        wr_en   = 1'b1;
        wr_data = 8'hFF;
        @(posedge clk);
        @(negedge clk);
        wr_en = 1'b0;
        #1;
        check_cnt(count, 4'd8, 3);
        check_byte(rd_data, 8'hA0, 3);

        // 4. Read 2 bytes (0xA0, 0xA1)
        for (i = 0; i < 2; i = i + 1) begin
            check_byte(rd_data, 8'hA0 + i[7:0], 4);
            @(negedge clk);
            rd_en = 1'b1;
            @(posedge clk);
            @(negedge clk);
            rd_en = 1'b0;
            #1;
        end
        check_cnt(count, 4'd6, 4);
        check_flag(full, 1'b0, 4);
        check_byte(rd_data, 8'hA2, 4);

        // 5. Simultaneous read (0xA2) and write (0xB0)
        @(negedge clk);
        wr_en   = 1'b1;
        wr_data = 8'hB0;
        rd_en   = 1'b1;
        @(posedge clk);
        @(negedge clk);
        wr_en = 1'b0;
        rd_en = 1'b0;
        #1;
        check_cnt(count, 4'd6, 5);
        check_byte(rd_data, 8'hA3, 5);

        // 6. Push 2 more bytes (0xB1, 0xB2) to wrap wr_ptr past slot 7
        for (i = 1; i <= 2; i = i + 1) begin
            @(negedge clk);
            wr_en   = 1'b1;
            wr_data = 8'hB0 + i[7:0];
            @(posedge clk);
        end
        @(negedge clk);
        wr_en = 1'b0;
        #1;
        check_flag(full, 1'b1, 6);
        check_cnt(count, 4'd8, 6);

        // 7. Drain all 8 bytes and verify strict FIFO wrap-around order
        for (i = 0; i < 8; i = i + 1) begin
            exp_val = (i < 5) ? (8'hA3 + i[7:0]) : (8'hB0 + (i[7:0] - 8'd5));
            check_byte(rd_data, exp_val, 7);
            @(negedge clk);
            rd_en = 1'b1;
            @(posedge clk);
            @(negedge clk);
            rd_en = 1'b0;
            #1;
        end
        check_flag(empty, 1'b1, 7);
        check_cnt(count,  4'd0, 7);
        check_byte(rd_data, 8'h00, 7);

        // 8. Extra read while empty must be ignored
        @(negedge clk);
        rd_en = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rd_en = 1'b0;
        #1;
        check_flag(empty, 1'b1, 8);
        check_cnt(count,  4'd0, 8);

        // 9. Push 2 bytes, then clear strobe
        @(negedge clk);
        wr_en   = 1'b1;
        wr_data = 8'h55;
        @(posedge clk);
        @(negedge clk);
        wr_data = 8'hAA;
        @(posedge clk);
        @(negedge clk);
        wr_en = 1'b0;
        clear = 1'b1;
        @(posedge clk);
        @(negedge clk);
        clear = 1'b0;
        #1;
        check_flag(empty, 1'b1, 9);
        check_cnt(count,  4'd0, 9);

        if (errors == 0) begin
            $display("PASS: all 9 pe_fifo checks passed");
        end else begin
            $display("FAIL: %0d error(s) in pe_fifo", errors);
        end
        $finish;
    end
endmodule
