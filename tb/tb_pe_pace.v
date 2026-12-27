`timescale 1ns/1ps
`default_nettype none

module tb_pe_pace;
    reg         clk;
    reg         rst_n;
    reg         en;
    reg         rst_div;
    reg  [15:0] div_int;
    reg  [7:0]  div_frac;
    reg  [3:0]  os_cfg;
    wire        pace_tick;
    wire        sample_tick;
    wire        bit_tick;

    integer errors;
    integer cyc;
    integer pace_cnt;
    integer samp_cnt;
    integer bit_cnt;
    integer first_bit_cyc;
    integer last_bit_cyc;
    integer elapsed;

    pe_pace dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .en          (en),
        .rst_div     (rst_div),
        .div_int     (div_int),
        .div_frac    (div_frac),
        .os_cfg      (os_cfg),
        .pace_tick   (pace_tick),
        .sample_tick (sample_tick),
        .bit_tick    (bit_tick)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task fail_msg;
        input [255:0] msg;
        begin
            $display("FAIL: %0s", msg);
            errors = errors + 1;
        end
    endtask

    initial begin
        errors   = 0;
        rst_n    = 1'b0;
        en       = 1'b0;
        rst_div  = 1'b0;
        div_int  = 16'd2;
        div_frac = 8'd0;
        os_cfg   = 4'd3;

        // 1. Reset state stays silent
        repeat (2) @(posedge clk);
        #1;
        if (pace_tick || sample_tick || bit_tick) begin
            fail_msg("step 1: tick asserted during reset");
        end

        // 2. Integer pacing: div_int=2 -> 3 clocks/pace, os_cfg=3 -> 4 pace/bit (12 clocks/bit)
        @(negedge clk);
        rst_n   = 1'b1;
        rst_div = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rst_div = 1'b0;
        en      = 1'b1;

        for (cyc = 1; cyc <= 12; cyc = cyc + 1) begin
            @(posedge clk);
            #1;
            if (pace_tick !== ((cyc % 3) == 0)) begin
                $display("FAIL step 2: pace_tick=%0b at cyc=%0d", pace_tick, cyc);
                errors = errors + 1;
            end
            if (sample_tick !== (cyc == 6)) begin
                $display("FAIL step 2: sample_tick=%0b at cyc=%0d", sample_tick, cyc);
                errors = errors + 1;
            end
            if (bit_tick !== (cyc == 12)) begin
                $display("FAIL step 2: bit_tick=%0b at cyc=%0d", bit_tick, cyc);
                errors = errors + 1;
            end
        end

        // 3. Fractional pacing: div_int=2, div_frac=128 -> avg 3.5 clocks/tick (20 ticks in 70 clocks)
        @(negedge clk);
        div_int  = 16'd2;
        div_frac = 8'd128;
        os_cfg   = 4'd0;
        rst_div  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rst_div  = 1'b0;

        pace_cnt = 0;
        samp_cnt = 0;
        bit_cnt  = 0;
        for (cyc = 1; cyc <= 70; cyc = cyc + 1) begin
            @(posedge clk);
            #1;
            if (pace_tick)   pace_cnt = pace_cnt + 1;
            if (sample_tick) samp_cnt = samp_cnt + 1;
            if (bit_tick)    bit_cnt  = bit_cnt + 1;
        end
        if (pace_cnt !== 20 || samp_cnt !== 20 || bit_cnt !== 20) begin
            $display("FAIL step 3: expected 20/20/20 ticks, got %0d/%0d/%0d", pace_cnt, samp_cnt, bit_cnt);
            errors = errors + 1;
        end

        // 4. 115200 bps UART at 60 MHz (16x oversampling): div_int=31, div_frac=141, os_cfg=15
        @(negedge clk);
        div_int  = 16'd31;
        div_frac = 8'd141;
        os_cfg   = 4'd15;
        rst_div  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rst_div  = 1'b0;

        bit_cnt       = 0;
        first_bit_cyc = 0;
        last_bit_cyc  = 0;
        cyc           = 0;
        while (bit_cnt < 101) begin
            @(posedge clk);
            cyc = cyc + 1;
            #1;
            if (bit_tick) begin
                bit_cnt = bit_cnt + 1;
                if (bit_cnt == 1)   first_bit_cyc = cyc;
                if (bit_cnt == 101) last_bit_cyc  = cyc;
            end
        end
        elapsed = last_bit_cyc - first_bit_cyc;
        if (elapsed < 52075 || elapsed > 52090) begin
            $display("FAIL step 4: 100 bits took %0d clocks (expected ~52081)", elapsed);
            errors = errors + 1;
        end

        // 5. Max speed: div_int=0, div_frac=0 -> pulse every single clock
        @(negedge clk);
        div_int  = 16'd0;
        div_frac = 8'd0;
        os_cfg   = 4'd0;
        rst_div  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rst_div  = 1'b0;
        for (cyc = 1; cyc <= 5; cyc = cyc + 1) begin
            @(posedge clk);
            #1;
            if (!pace_tick || !bit_tick) begin
                $display("FAIL step 5: missing tick at max speed cyc=%0d", cyc);
                errors = errors + 1;
            end
        end

        // 6. Enable low silences outputs
        @(negedge clk);
        en = 1'b0;
        for (cyc = 1; cyc <= 10; cyc = cyc + 1) begin
            @(posedge clk);
            #1;
            if (pace_tick || sample_tick || bit_tick) begin
                $display("FAIL step 6: tick fired while disabled at cyc=%0d", cyc);
                errors = errors + 1;
            end
        end

        // 7. Overflow safety: div_int=65535, div_frac=255 -> 65536 then 65536 then 65537 clocks
        @(negedge clk);
        div_int  = 16'hFFFF;
        div_frac = 8'd255;
        os_cfg   = 4'd0;
        rst_div  = 1'b1;
        en       = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rst_div  = 1'b0;

        pace_cnt = 0;
        for (cyc = 1; cyc <= 196609; cyc = cyc + 1) begin
            @(posedge clk);
            #1;
            if (pace_tick) begin
                pace_cnt = pace_cnt + 1;
                if (pace_cnt == 1 && cyc !== 65536) begin
                    $display("FAIL step 7: 1st tick at %0d, expected 65536", cyc);
                    errors = errors + 1;
                end
                if (pace_cnt == 2 && cyc !== 131072) begin
                    $display("FAIL step 7: 2nd tick at %0d, expected 131072", cyc);
                    errors = errors + 1;
                end
                if (pace_cnt == 3 && cyc !== 196609) begin
                    $display("FAIL step 7: 3rd tick at %0d, expected 196609", cyc);
                    errors = errors + 1;
                end
            end
        end
        if (pace_cnt !== 3) begin
            $display("FAIL step 7: expected 3 ticks total, got %0d", pace_cnt);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 7 pe_pace checks passed (100 UART bits = %0d clocks)", elapsed);
        end else begin
            $display("FAIL: %0d error(s) in pe_pace", errors);
        end
        $finish;
    end
endmodule
