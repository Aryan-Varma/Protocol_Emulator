`timescale 1ns/1ps
`default_nettype none

module tb_pe_crc_parity;
    reg         clk;
    reg         rst_n;
    reg         clr_parity;
    reg         clr_crc;
    reg         bit_en;
    reg         data_bit;
    reg         parity_en;
    reg         parity_odd;
    reg         crc_en;
    reg         crc_16;
    reg         crc_ref;
    reg  [15:0] crc_poly;
    reg  [15:0] crc_init;

    wire        parity_bit;
    wire        parity_err;
    wire [15:0] crc_res;
    wire        crc_zero;

    integer errors;
    reg p_tx;
    reg [71:0] test_str;

    pe_crc_parity dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .clr_parity (clr_parity),
        .clr_crc    (clr_crc),
        .bit_en     (bit_en),
        .data_bit   (data_bit),
        .parity_en  (parity_en),
        .parity_odd (parity_odd),
        .crc_en     (crc_en),
        .crc_16     (crc_16),
        .crc_ref    (crc_ref),
        .crc_poly   (crc_poly),
        .crc_init   (crc_init),
        .parity_bit (parity_bit),
        .parity_err (parity_err),
        .crc_res    (crc_res),
        .crc_zero   (crc_zero)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task pulse_bit;
        input b;
        begin
            @(negedge clk);
            bit_en   = 1'b1;
            data_bit = b;
            @(posedge clk);
            @(negedge clk);
            bit_en   = 1'b0;
            #1;
        end
    endtask

    task feed_byte_msb;
        input [7:0] val;
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                pulse_bit(val[k]);
            end
        end
    endtask

    task feed_byte_lsb;
        input [7:0] val;
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1) begin
                pulse_bit(val[k]);
            end
        end
    endtask

    task feed_str_msb;
        input [71:0] s;
        integer k;
        begin
            for (k = 8; k >= 0; k = k - 1) begin
                feed_byte_msb(s[k*8 +: 8]);
            end
        end
    endtask

    task feed_str_lsb;
        input [71:0] s;
        integer k;
        begin
            for (k = 8; k >= 0; k = k - 1) begin
                feed_byte_lsb(s[k*8 +: 8]);
            end
        end
    endtask

    task strobe_clr_crc;
        begin
            @(negedge clk);
            clr_crc = 1'b1;
            @(posedge clk);
            @(negedge clk);
            clr_crc = 1'b0;
            #1;
        end
    endtask

    task strobe_clr_parity;
        begin
            @(negedge clk);
            clr_parity = 1'b1;
            @(posedge clk);
            @(negedge clk);
            clr_parity = 1'b0;
            #1;
        end
    endtask

    task check_crc;
        input [15:0] expected;
        input integer step;
        begin
            if (crc_res !== expected) begin
                $display("FAIL step %0d: got CRC 0x%04h, expected 0x%04h", step, crc_res, expected);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        errors     = 0;
        rst_n      = 1'b0;
        clr_parity = 1'b0;
        clr_crc    = 1'b0;
        bit_en     = 1'b0;
        data_bit   = 1'b0;
        parity_en  = 1'b0;
        parity_odd = 1'b0;
        crc_en     = 1'b0;
        crc_16     = 1'b0;
        crc_ref    = 1'b0;
        crc_poly   = 16'd0;
        crc_init   = 16'd0;
        test_str   = "123456789";

        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        #1;

        // 1. Even parity on 0xB2 (4 ones -> parity bit 0) and 0xB3 (5 ones -> parity bit 1)
        parity_en  = 1'b1;
        parity_odd = 1'b0;
        strobe_clr_parity();
        feed_byte_lsb(8'hB3);
        p_tx = parity_bit;
        if (p_tx !== 1'b1) begin
            $display("FAIL step 1: expected even parity_bit=1 for 0xB3, got %0b", p_tx);
            errors = errors + 1;
        end
        // Append good parity bit -> parity_err must drop to 0
        pulse_bit(p_tx);
        if (parity_err !== 1'b0) begin
            $display("FAIL step 1: expected parity_err=0 after good even parity");
            errors = errors + 1;
        end
        // Flip one more bit -> parity_err must rise to 1
        pulse_bit(1'b1);
        if (parity_err !== 1'b1) begin
            $display("FAIL step 1: expected parity_err=1 after bit flip");
            errors = errors + 1;
        end

        // 2. Odd parity on 0xB2 (4 ones -> odd parity bit 1)
        parity_odd = 1'b1;
        strobe_clr_parity();
        feed_byte_lsb(8'hB2);
        p_tx = parity_bit;
        if (p_tx !== 1'b1) begin
            $display("FAIL step 2: expected odd parity_bit=1 for 0xB2, got %0b", p_tx);
            errors = errors + 1;
        end
        pulse_bit(p_tx);
        if (parity_err !== 1'b0) begin
            $display("FAIL step 2: expected parity_err=0 after good odd parity");
            errors = errors + 1;
        end

        // 3. CRC-8/SMBUS: poly=0x07, init=0x00, normal -> "123456789" gives 0xF4
        parity_en = 1'b0;
        crc_en    = 1'b1;
        crc_16    = 1'b0;
        crc_ref   = 1'b0;
        crc_poly  = 16'h0007;
        crc_init  = 16'h0000;
        strobe_clr_crc();
        feed_str_msb(test_str);
        check_crc(16'h00F4, 3);
        // Append CRC -> residual must be 0
        feed_byte_msb(8'hF4);
        if (!crc_zero) begin
            $display("FAIL step 3: expected crc_zero=1 after appending 0xF4, got 0x%04h", crc_res);
            errors = errors + 1;
        end

        // 4. CRC-8/MAXIM-DOW: poly=0x31, init=0x00, reflected -> "123456789" gives 0xA1
        crc_16   = 1'b0;
        crc_ref  = 1'b1;
        crc_poly = 16'h0031;
        crc_init = 16'h0000;
        strobe_clr_crc();
        feed_str_lsb(test_str);
        check_crc(16'h00A1, 4);
        feed_byte_lsb(8'hA1);
        if (!crc_zero) begin
            $display("FAIL step 4: expected crc_zero=1 after appending 0xA1, got 0x%04h", crc_res);
            errors = errors + 1;
        end

        // 5. CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, normal -> "123456789" gives 0x29B1
        crc_16   = 1'b1;
        crc_ref  = 1'b0;
        crc_poly = 16'h1021;
        crc_init = 16'hFFFF;
        strobe_clr_crc();
        feed_str_msb(test_str);
        check_crc(16'h29B1, 5);
        // Append CRC high byte first -> residual 0x0000
        feed_byte_msb(8'h29);
        feed_byte_msb(8'hB1);
        if (!crc_zero) begin
            $display("FAIL step 5: expected crc_zero=1 after appending 0x29B1, got 0x%04h", crc_res);
            errors = errors + 1;
        end
        // Corrupted CRC (0x29B0) must NOT yield crc_zero
        strobe_clr_crc();
        feed_str_msb(test_str);
        feed_byte_msb(8'h29);
        feed_byte_msb(8'hB0);
        if (crc_zero) begin
            $display("FAIL step 5: corrupted CRC mistakenly set crc_zero=1");
            errors = errors + 1;
        end

        // 6. CRC-16/MODBUS: poly=0x8005, init=0xFFFF, reflected -> "123456789" gives 0x4B37
        crc_16   = 1'b1;
        crc_ref  = 1'b1;
        crc_poly = 16'h8005;
        crc_init = 16'hFFFF;
        strobe_clr_crc();
        feed_str_lsb(test_str);
        check_crc(16'h4B37, 6);
        // Modbus sends CRC low byte first (0x37 then 0x4B) -> residual 0x0000
        feed_byte_lsb(8'h37);
        feed_byte_lsb(8'h4B);
        if (!crc_zero) begin
            $display("FAIL step 6: expected crc_zero=1 after appending Modbus CRC, got 0x%04h", crc_res);
            errors = errors + 1;
        end

        // 7. Disabled CRC holds state even when bit_en toggles
        crc_en = 1'b0;
        strobe_clr_crc();
        feed_byte_lsb(8'h55);
        check_crc(16'hFFFF, 7);

        if (errors == 0) begin
            $display("PASS: all 7 pe_crc_parity checks passed (SMBUS/MAXIM/CCITT/MODBUS OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_crc_parity", errors);
        end
        $finish;
    end
endmodule
