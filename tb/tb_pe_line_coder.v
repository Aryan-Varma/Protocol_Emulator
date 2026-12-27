`timescale 1ns/1ps
`default_nettype none

module tb_pe_line_coder;
    reg        clk;
    reg        rst_n;
    reg        clear;
    reg  [1:0] mode;
    reg        invert;
    reg        stuff_en;
    reg  [2:0] stuff_len;
    reg        nrzi_init;

    reg        tx_step;
    reg        tx_bit_in;
    reg        tx_half_sel;
    wire       tx_stuff_req;
    wire       tx_bit_out;

    reg        rx_step;
    reg        rx_bit_in;
    reg        rx_half_sel;
    wire       rx_bit_out;
    wire       rx_bit_valid;
    wire       rx_stuff_skip;
    wire       rx_stuff_err;
    wire       rx_manch_err;

    integer errors;
    integer k;
    integer stuff_seen;
    integer skip_seen;
    integer err_seen;
    reg [7:0] wire8;
    reg [7:0] rx8;
    reg [6:0] wire7;
    reg [5:0] rx6;
    reg [3:0] rx4;
    reg       wbit;

    localparam [1:0] MODE_NRZ    = 2'b00;
    localparam [1:0] MODE_NRZI   = 2'b01;
    localparam [1:0] MODE_MANCH  = 2'b10;
    localparam [1:0] MODE_BYPASS = 2'b11;

    pe_line_coder dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear         (clear),
        .mode          (mode),
        .invert        (invert),
        .stuff_en      (stuff_en),
        .stuff_len     (stuff_len),
        .nrzi_init     (nrzi_init),
        .tx_step       (tx_step),
        .tx_bit_in     (tx_bit_in),
        .tx_half_sel   (tx_half_sel),
        .tx_stuff_req  (tx_stuff_req),
        .tx_bit_out    (tx_bit_out),
        .rx_step       (rx_step),
        .rx_bit_in     (rx_bit_in),
        .rx_half_sel   (rx_half_sel),
        .rx_bit_out    (rx_bit_out),
        .rx_bit_valid  (rx_bit_valid),
        .rx_stuff_skip (rx_stuff_skip),
        .rx_stuff_err  (rx_stuff_err),
        .rx_manch_err  (rx_manch_err)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task pulse_clear;
        begin
            @(negedge clk);
            clear = 1'b1;
            @(posedge clk);
            @(negedge clk);
            clear = 1'b0;
            #1;
        end
    endtask

    // Launch one TX bit and immediately loop the encoded wire bit into RX.
    task loopback_bit;
        input  data_b;
        input  half_b;
        output wire_b;
        output rx_b;
        output rx_v;
        output skip_b;
        output s_err;
        output m_err;
        begin
            @(negedge clk);
            tx_bit_in   = data_b;
            tx_half_sel = half_b;
            tx_step     = 1'b1;
            rx_half_sel = half_b;
            rx_step     = 1'b1;
            #1;
            wire_b      = tx_bit_out;
            rx_bit_in   = wire_b;
            #1;
            rx_b        = rx_bit_out;
            rx_v        = rx_bit_valid;
            skip_b      = rx_stuff_skip;
            @(posedge clk);
            #1;
            s_err       = rx_stuff_err;
            m_err       = rx_manch_err;
            @(negedge clk);
            tx_step     = 1'b0;
            rx_step     = 1'b0;
        end
    endtask

    reg got_rx, got_val, got_skip, got_serr, got_merr;

    initial begin
        errors      = 0;
        rst_n       = 1'b0;
        clear       = 1'b0;
        mode        = MODE_NRZ;
        invert      = 1'b0;
        stuff_en    = 1'b0;
        stuff_len   = 3'd4;
        nrzi_init   = 1'b1;
        tx_step     = 1'b0;
        tx_bit_in   = 1'b0;
        tx_half_sel = 1'b0;
        rx_step     = 1'b0;
        rx_bit_in   = 1'b0;
        rx_half_sel = 1'b0;

        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        #1;

        // 1. NRZ normal loopback on 0xA5 (MSB first)
        mode = MODE_NRZ; invert = 1'b0; stuff_en = 1'b0;
        pulse_clear();
        wire8 = 8'd0; rx8 = 8'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            loopback_bit(8'hA5 >> k & 1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k] = wbit;
            rx8[k]   = got_rx;
        end
        if (wire8 !== 8'hA5 || rx8 !== 8'hA5) begin
            $display("FAIL step 1 (NRZ): wire=0x%02h rx=0x%02h", wire8, rx8);
            errors = errors + 1;
        end

        // 2. NRZ inverted loopback on 0xA5 -> wire must be 0x5A, RX recovers 0xA5
        invert = 1'b1;
        pulse_clear();
        wire8 = 8'd0; rx8 = 8'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            loopback_bit((8'hA5 >> k) & 1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k] = wbit;
            rx8[k]   = got_rx;
        end
        if (wire8 !== 8'h5A || rx8 !== 8'hA5) begin
            $display("FAIL step 2 (NRZ inv): wire=0x%02h rx=0x%02h", wire8, rx8);
            errors = errors + 1;
        end

        // 3. Raw bypass ignores invert=1 and stuff_en=1
        mode = MODE_BYPASS; invert = 1'b1; stuff_en = 1'b1; stuff_len = 3'd2;
        pulse_clear();
        stuff_seen = 0; wire8 = 8'd0; rx8 = 8'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            if (tx_stuff_req) stuff_seen = stuff_seen + 1;
            loopback_bit(1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k] = wbit;
            rx8[k]   = got_rx;
        end
        if (wire8 !== 8'hFF || rx8 !== 8'hFF || stuff_seen !== 0) begin
            $display("FAIL step 3 (Bypass): wire=0x%02h rx=0x%02h stuff=%0d", wire8, rx8, stuff_seen);
            errors = errors + 1;
        end

        // 4. NRZI (nrzi_init=1, no stuff) on 0xA5 -> expected wire 0x93
        mode = MODE_NRZI; invert = 1'b0; stuff_en = 1'b0; nrzi_init = 1'b1;
        pulse_clear();
        wire8 = 8'd0; rx8 = 8'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            loopback_bit((8'hA5 >> k) & 1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k] = wbit;
            rx8[k]   = got_rx;
        end
        if (wire8 !== 8'h93 || rx8 !== 8'hA5) begin
            $display("FAIL step 4 (NRZI): wire=0x%02h (exp 0x93) rx=0x%02h (exp 0xA5)", wire8, rx8);
            errors = errors + 1;
        end

        // 5. NRZI + HDLC bit stuffing (stuff_len=4 -> 5 ones): send 6 ones -> wire 7'b1111100
        mode = MODE_NRZI; invert = 1'b0; stuff_en = 1'b1; stuff_len = 3'd4; nrzi_init = 1'b1;
        pulse_clear();
        stuff_seen = 0; skip_seen = 0; err_seen = 0;
        wire7 = 7'd0; rx6 = 6'd0;
        k = 0;
        begin : blk_stuff
            integer widx;
            widx = 6;
            while (k < 6) begin
                if (tx_stuff_req) begin
                    stuff_seen = stuff_seen + 1;
                    loopback_bit(1'b0, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
                    wire7[widx] = wbit;
                    widx = widx - 1;
                    if (got_skip && !got_val) skip_seen = skip_seen + 1;
                    if (got_serr) err_seen = err_seen + 1;
                end else begin
                    loopback_bit(1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
                    wire7[widx] = wbit;
                    widx = widx - 1;
                    if (got_val) begin
                        rx6[5 - k] = got_rx;
                    end
                    if (got_serr) err_seen = err_seen + 1;
                    k = k + 1;
                end
            end
        end
        if (wire7 !== 7'b1111100 || rx6 !== 6'b111111 || stuff_seen !== 1 || skip_seen !== 1 || err_seen !== 0) begin
            $display("FAIL step 5 (Stuff): wire=%b rx=%b stuff=%0d skip=%0d err=%0d",
                     wire7, rx6, stuff_seen, skip_seen, err_seen);
            errors = errors + 1;
        end

        // 6. Bit-stuff error: feed 6 NRZI '1's (line held at '1') -> missing stuffed '0'
        pulse_clear();
        err_seen = 0;
        for (k = 0; k < 6; k = k + 1) begin
            @(negedge clk);
            rx_bit_in = 1'b1;
            rx_step   = 1'b1;
            @(posedge clk);
            #1;
            if (rx_stuff_err) err_seen = err_seen + 1;
            @(negedge clk);
            rx_step   = 1'b0;
        end
        if (err_seen !== 1) begin
            $display("FAIL step 6 (Stuff err): expected 1 error pulse, got %0d", err_seen);
            errors = errors + 1;
        end

        // 7. Manchester IEEE 802.3 (invert=0) and G.E. Thomas (invert=1) on 4'b1010
        mode = MODE_MANCH; stuff_en = 1'b0; invert = 1'b0;
        pulse_clear();
        wire8 = 8'd0; rx4 = 4'd0; err_seen = 0;
        for (k = 3; k >= 0; k = k - 1) begin
            loopback_bit((4'b1010 >> k) & 1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k*2 + 1] = wbit;
            if (got_val) errors = errors + 1;
            if (got_merr) err_seen = err_seen + 1;
            loopback_bit((4'b1010 >> k) & 1'b1, 1'b1, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k*2] = wbit;
            if (got_val) rx4[k] = got_rx;
            if (got_merr) err_seen = err_seen + 1;
        end
        if (wire8 !== 8'h66 || rx4 !== 4'b1010 || err_seen !== 0) begin
            $display("FAIL step 7a (Manch): wire=0x%02h (exp 0x66) rx=%b err=%0d", wire8, rx4, err_seen);
            errors = errors + 1;
        end

        invert = 1'b1;
        pulse_clear();
        wire8 = 8'd0; rx4 = 4'd0; err_seen = 0;
        for (k = 3; k >= 0; k = k - 1) begin
            loopback_bit((4'b1010 >> k) & 1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k*2 + 1] = wbit;
            loopback_bit((4'b1010 >> k) & 1'b1, 1'b1, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
            wire8[k*2] = wbit;
            if (got_val) rx4[k] = got_rx;
            if (got_merr) err_seen = err_seen + 1;
        end
        if (wire8 !== 8'h99 || rx4 !== 4'b1010 || err_seen !== 0) begin
            $display("FAIL step 7b (Manch inv): wire=0x%02h (exp 0x99) rx=%b err=%0d", wire8, rx4, err_seen);
            errors = errors + 1;
        end

        // 8. Manchester violation error (same level on both halves: 1 then 1)
        invert = 1'b0;
        pulse_clear();
        @(negedge clk);
        rx_half_sel = 1'b0; rx_bit_in = 1'b1; rx_step = 1'b1;
        @(posedge clk);
        @(negedge clk);
        rx_half_sel = 1'b1; rx_bit_in = 1'b1; rx_step = 1'b1;
        #1;
        if (rx_bit_valid !== 1'b0) begin
            $display("FAIL step 8: rx_bit_valid stayed 1 on Manchester violation");
            errors = errors + 1;
        end
        @(posedge clk);
        #1;
        if (rx_manch_err !== 1'b1) begin
            $display("FAIL step 8: rx_manch_err did not pulse on Manchester violation");
            errors = errors + 1;
        end
        @(negedge clk);
        rx_step = 1'b0;

        // 9. clear strobe (CLR_STUFF) clears run counter and reloads nrzi_init
        mode = MODE_NRZI; invert = 1'b0; stuff_en = 1'b1; stuff_len = 3'd4; nrzi_init = 1'b0;
        pulse_clear();
        // Send one '0' to flip NRZI state to 1, then five '1's so tx_stuff_req=1
        loopback_bit(1'b0, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
        for (k = 0; k < 5; k = k + 1) begin
            loopback_bit(1'b1, 1'b0, wbit, got_rx, got_val, got_skip, got_serr, got_merr);
        end
        if (tx_stuff_req !== 1'b1) begin
            $display("FAIL step 9: expected tx_stuff_req=1 before clear");
            errors = errors + 1;
        end
        pulse_clear();
        tx_bit_in = 1'b1;
        #1;
        if (tx_stuff_req !== 1'b0 || tx_bit_out !== 1'b0) begin
            $display("FAIL step 9: after clear got stuff_req=%0b tx_bit_out=%0b (exp 0, 0)", tx_stuff_req, tx_bit_out);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 9 pe_line_coder checks passed (NRZ/NRZI/BYPASS/STUFF/MANCH OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_line_coder", errors);
        end
        $finish;
    end
endmodule
