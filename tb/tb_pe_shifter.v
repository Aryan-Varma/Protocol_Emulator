`timescale 1ns/1ps
`default_nettype none

module tb_pe_shifter;
    reg        clk;
    reg        rst_n;
    reg        flush;
    reg        start;
    reg        load_en;
    reg  [7:0] load_data;

    reg  [1:0] cmd_dir;
    reg        cmd_drv_clk;
    reg        cmd_use_chk;
    reg  [3:0] cmd_cnt;
    reg        cmd_oversamp;
    reg        cmd_open_drn;

    reg        lsb_first;
    reg        cpol;
    reg        cpha;
    reg        duplex_en;
    reg        drive_tx_on_rx;
    reg  [3:0] rx_delay;

    reg  [1:0] lc_mode;
    reg        lc_clear;
    reg        pace_tick;
    reg        sample_tick;
    reg        bit_tick;
    reg        sclk_in;
    reg        rx_wire_in;

    wire       lc_tx_step;
    wire       lc_tx_bit_in;
    wire       lc_tx_half_sel;
    wire       lc_tx_stuff_req;
    wire       lc_tx_bit_out;
    wire       lc_rx_step;
    wire       lc_rx_half_sel;
    wire       lc_rx_bit_out;
    wire       lc_rx_bit_valid;
    wire       lc_rx_stuff_skip;
    wire       lc_rx_stuff_err;
    wire       lc_rx_manch_err;

    wire       chk_bit_en;
    wire       chk_data_bit;

    wire       tx_out;
    wire       tx_oe;
    wire       tx_active;
    wire       sclk_out;
    wire       sclk_oe;
    wire       sclk_active;
    wire       busy;
    wire       done;
    wire [7:0] rx_data;
    wire [15:0] rx_word;
    wire       last_rx_bit;

    integer errors;
    integer k;
    integer sclk_edges;
    integer chk_cnt;
    reg [7:0] chk_byte;
    reg [7:0] tx_cap;
    reg       prev_sclk;
    reg       use_loopback;

    // Effective wire levels (open-drain pull-up resolves released pin to '1').
    wire tx_wire   = tx_oe   ? tx_out   : 1'b1;
    wire sclk_wire = sclk_oe ? sclk_out : 1'b1;
    wire rx_mux    = use_loopback ? tx_wire : rx_wire_in;

    pe_line_coder u_lc (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear         (lc_clear),
        .mode          (lc_mode),
        .invert        (1'b0),
        .stuff_en      (1'b0),
        .stuff_len     (3'd4),
        .nrzi_init     (1'b1),
        .tx_step       (lc_tx_step),
        .tx_bit_in     (lc_tx_bit_in),
        .tx_half_sel   (lc_tx_half_sel),
        .tx_stuff_req  (lc_tx_stuff_req),
        .tx_bit_out    (lc_tx_bit_out),
        .rx_step       (lc_rx_step),
        .rx_bit_in     (rx_mux),
        .rx_half_sel   (lc_rx_half_sel),
        .rx_bit_out    (lc_rx_bit_out),
        .rx_bit_valid  (lc_rx_bit_valid),
        .rx_stuff_skip (lc_rx_stuff_skip),
        .rx_stuff_err  (lc_rx_stuff_err),
        .rx_manch_err  (lc_rx_manch_err)
    );

    pe_shifter dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .flush            (flush),
        .start            (start),
        .load_en          (load_en),
        .load_data        (load_data),
        .cmd_dir          (cmd_dir),
        .cmd_drv_clk      (cmd_drv_clk),
        .cmd_use_chk      (cmd_use_chk),
        .cmd_cnt          (cmd_cnt),
        .cmd_oversamp     (cmd_oversamp),
        .cmd_open_drn     (cmd_open_drn),
        .lsb_first        (lsb_first),
        .cpol             (cpol),
        .cpha             (cpha),
        .duplex_en        (duplex_en),
        .drive_tx_on_rx   (drive_tx_on_rx),
        .rx_delay         (rx_delay),
        .lc_mode          (lc_mode),
        .pace_tick        (pace_tick),
        .sample_tick      (sample_tick),
        .bit_tick         (bit_tick),
        .sclk_in          (sclk_in),
        .lc_tx_step       (lc_tx_step),
        .lc_tx_bit_in     (lc_tx_bit_in),
        .lc_tx_half_sel   (lc_tx_half_sel),
        .lc_tx_stuff_req  (lc_tx_stuff_req),
        .lc_tx_bit_out    (lc_tx_bit_out),
        .lc_rx_step       (lc_rx_step),
        .lc_rx_half_sel   (lc_rx_half_sel),
        .lc_rx_bit_out    (lc_rx_bit_out),
        .lc_rx_bit_valid  (lc_rx_bit_valid),
        .lc_rx_stuff_skip (lc_rx_stuff_skip),
        .chk_bit_en       (chk_bit_en),
        .chk_data_bit     (chk_data_bit),
        .tx_out           (tx_out),
        .tx_oe            (tx_oe),
        .tx_active        (tx_active),
        .sclk_out         (sclk_out),
        .sclk_oe          (sclk_oe),
        .sclk_active      (sclk_active),
        .busy             (busy),
        .done             (done),
        .rx_data          (rx_data),
        .rx_word          (rx_word),
        .last_rx_bit      (last_rx_bit)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Record every bit sent to the CRC/parity helper.
    always @(posedge clk) begin
        if (!rst_n) begin
            chk_cnt  <= 0;
            chk_byte <= 8'd0;
        end else if (chk_bit_en) begin
            chk_byte <= {chk_byte[6:0], chk_data_bit};
            chk_cnt  <= chk_cnt + 1;
        end
    end

    task load_tx;
        input [7:0] val;
        begin
            @(negedge clk);
            load_data = val;
            load_en   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            load_en   = 1'b0;
        end
    endtask

    task pulse_start;
        begin
            @(negedge clk);
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;
        end
    endtask

    task tick_pace;
        begin
            @(negedge clk);
            pace_tick = 1'b1;
            @(posedge clk);
            @(negedge clk);
            pace_tick = 1'b0;
            #1;
        end
    endtask

    task idle_clks;
        input integer n;
        integer c;
        begin
            for (c = 0; c < n; c = c + 1) begin
                @(posedge clk);
                #1;
            end
        end
    endtask

    task clear_chk_mon;
        begin
            @(negedge clk);
            chk_cnt  = 0;
            chk_byte = 8'd0;
        end
    endtask

    // Test variables for delayed MISO and stretch checks
    reg [7:0] slave_tx;
    reg       seen_done;

    initial begin
        errors         = 0;
        rst_n          = 1'b0;
        flush          = 1'b0;
        start          = 1'b0;
        load_en        = 1'b0;
        load_data      = 8'h00;
        cmd_dir        = 2'b00;
        cmd_drv_clk    = 1'b0;
        cmd_use_chk    = 1'b0;
        cmd_cnt        = 4'd7;
        cmd_oversamp   = 1'b0;
        cmd_open_drn   = 1'b0;
        lsb_first      = 1'b0;
        cpol           = 1'b0;
        cpha           = 1'b0;
        duplex_en      = 1'b0;
        drive_tx_on_rx = 1'b0;
        rx_delay       = 4'd0;
        lc_mode        = 2'b00;
        lc_clear       = 1'b0;
        pace_tick      = 1'b0;
        sample_tick    = 1'b0;
        bit_tick       = 1'b0;
        sclk_in        = 1'b1;
        rx_wire_in     = 1'b1;
        use_loopback   = 1'b0;
        seen_done      = 1'b0;

        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        #1;

        // 1. SPI Mode 0 (CPOL=0, CPHA=0) full-duplex MSB-first: TX=0xA5, RX=0x3C
        lc_mode = 2'b00; cpol = 1'b0; cpha = 1'b0; lsb_first = 1'b0;
        cmd_dir = 2'b10; cmd_drv_clk = 1'b1; cmd_use_chk = 1'b1;
        cmd_cnt = 4'd7; cmd_oversamp = 1'b0; cmd_open_drn = 1'b0;
        rx_delay = 4'd0; slave_tx = 8'h3C;
        tx_cap = 8'd0; sclk_edges = 0; seen_done = 1'b0;
        clear_chk_mon();
        load_tx(8'hA5);
        rx_wire_in = slave_tx[7];
        pulse_start();
        #1;
        prev_sclk = sclk_wire;
        for (k = 0; k < 8; k = k + 1) begin
            tick_pace();  // Leading rising edge: sample MISO, capture MOSI
            if (sclk_wire !== prev_sclk) sclk_edges = sclk_edges + 1;
            prev_sclk = sclk_wire;
            tx_cap[7 - k] = tx_wire;
            if (k < 7) rx_wire_in = slave_tx[6 - k];
            tick_pace();  // Trailing falling edge: launch next MOSI
            if (sclk_wire !== prev_sclk) sclk_edges = sclk_edges + 1;
            prev_sclk = sclk_wire;
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || tx_cap !== 8'hA5 || rx_data !== 8'h3C ||
            sclk_edges !== 16 || sclk_wire !== 1'b0 || chk_cnt !== 8 || chk_byte !== 8'hA5) begin
            $display("FAIL step 1 (SPI0): done=%0b busy=%0b tx=0x%02h rx=0x%02h edges=%0d chk=%0d/0x%02h",
                     seen_done, busy, tx_cap, rx_data, sclk_edges, chk_cnt, chk_byte);
            errors = errors + 1;
        end

        // 2. SPI Mode 3 (CPOL=1, CPHA=1) full-duplex MSB-first: TX=0x96, RX=0x5A
        cpol = 1'b1; cpha = 1'b1; cmd_use_chk = 1'b0; slave_tx = 8'h5A;
        tx_cap = 8'd0; sclk_edges = 0; seen_done = 1'b0;
        load_tx(8'h96);
        pulse_start();
        #1;
        prev_sclk = sclk_wire;
        if (sclk_wire !== 1'b1) begin
            $display("FAIL step 2 (SPI3): idle sclk not high");
            errors = errors + 1;
        end
        for (k = 0; k < 8; k = k + 1) begin
            tick_pace();  // Leading falling edge: master launches MOSI
            if (sclk_wire !== prev_sclk) sclk_edges = sclk_edges + 1;
            prev_sclk = sclk_wire;
            tx_cap[7 - k] = tx_wire;
            rx_wire_in = slave_tx[7 - k];
            tick_pace();  // Trailing rising edge: master samples MISO
            if (sclk_wire !== prev_sclk) sclk_edges = sclk_edges + 1;
            prev_sclk = sclk_wire;
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || tx_cap !== 8'h96 || rx_data !== 8'h5A ||
            sclk_edges !== 16 || sclk_wire !== 1'b1) begin
            $display("FAIL step 2 (SPI3): done=%0b busy=%0b tx=0x%02h rx=0x%02h edges=%0d sclk=%0b",
                     seen_done, busy, tx_cap, rx_data, sclk_edges, sclk_wire);
            errors = errors + 1;
        end

        // 3. RX sample delay (rx_delay=3): slave updates MISO 2 clocks AFTER leading edge
        cpol = 1'b0; cpha = 1'b0; cmd_dir = 2'b01; rx_delay = 4'd3; slave_tx = 8'hD2;
        seen_done = 1'b0;
        rx_wire_in = 1'b0;
        pulse_start();
        for (k = 0; k < 8; k = k + 1) begin
            rx_wire_in = ~slave_tx[7 - k]; // Wrong value right at rising edge!
            tick_pace();                   // Leading edge requests delayed sample (+3 clocks)
            idle_clks(1);                  // Clock +1: still wrong
            @(negedge clk);
            rx_wire_in = slave_tx[7 - k];  // Clock +2: fresh valid bit arrives
            idle_clks(3);                  // Clock +3 captures valid bit, +4 settles
            tick_pace();                   // Trailing edge
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || rx_data !== 8'hD2) begin
            $display("FAIL step 3 (rx_delay=3): done=%0b busy=%0b rx=0x%02h (exp 0xD2)",
                     seen_done, busy, rx_data);
            errors = errors + 1;
        end

        // 4. Open-drain TX + I2C clock-stretch (cmd_open_drn=1, slave holds SCL low)
        rx_delay = 4'd0; cmd_dir = 2'b00; cmd_open_drn = 1'b1; sclk_in = 1'b1;
        tx_cap = 8'd0; seen_done = 1'b0;
        load_tx(8'hC5);
        pulse_start();
        #1;
        for (k = 0; k < 8; k = k + 1) begin
            if (tx_out !== 1'b0 || sclk_out !== 1'b0) begin
                $display("FAIL step 4 (OD): out register non-zero in open-drain mode");
                errors = errors + 1;
            end
            tx_cap[7 - k] = tx_wire;
            if (tx_oe !== ~tx_wire) errors = errors + 1;
            tick_pace(); // Release SCL high (sclk_oe should be 0)
            if (sclk_oe !== 1'b0) begin
                $display("FAIL step 4 (OD): sclk_oe=%0b during high phase", sclk_oe);
                errors = errors + 1;
            end
            if (k == 2) begin
                // Slave stretches SCL low across 2 pace ticks!
                sclk_in = 1'b0;
                tick_pace();
                tick_pace();
                if (sclk_oe !== 1'b0) begin
                    $display("FAIL step 4 (stretch): master drove SCL while stretched");
                    errors = errors + 1;
                end
                sclk_in = 1'b1; // Slave releases SCL
            end
            tick_pace(); // Pull SCL back low
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || tx_cap !== 8'hC5) begin
            $display("FAIL step 4 (OD/stretch): done=%0b busy=%0b tx=0x%02h", seen_done, busy, tx_cap);
            errors = errors + 1;
        end

        // 5. 1-bit open-drain RX (I2C ACK = 0): tx_oe stays released (0)
        cmd_dir = 2'b01; cmd_cnt = 4'd0; cmd_open_drn = 1'b1; rx_wire_in = 1'b0;
        seen_done = 1'b0;
        pulse_start();
        #1;
        if (tx_oe !== 1'b0) begin
            $display("FAIL step 5 (ACK): tx_oe stayed active during RX-only");
            errors = errors + 1;
        end
        tick_pace();
        tick_pace();
        if (done) seen_done = 1'b1;
        if (!seen_done || rx_data[0] !== 1'b0 || last_rx_bit !== 1'b0) begin
            $display("FAIL step 5 (ACK): done=%0b rx0=%0b last=%0b", seen_done, rx_data[0], last_rx_bit);
            errors = errors + 1;
        end

        // 6. Async UART-style LSB-first TX/RX loopback via bit_tick & sample_tick (0xB3)
        use_loopback = 1'b1; lc_mode = 2'b00; lsb_first = 1'b1;
        cmd_dir = 2'b10; cmd_drv_clk = 1'b0; cmd_oversamp = 1'b1;
        cmd_open_drn = 1'b0; cmd_cnt = 4'd7;
        tx_cap = 8'd0; seen_done = 1'b0;
        load_tx(8'hB3);
        pulse_start();
        #1;
        for (k = 0; k < 8; k = k + 1) begin
            tx_cap[k] = tx_wire;
            @(negedge clk); sample_tick = 1'b1; @(posedge clk); @(negedge clk); sample_tick = 1'b0; #1;
            @(negedge clk); bit_tick    = 1'b1; @(posedge clk); @(negedge clk); bit_tick    = 1'b0; #1;
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || tx_cap !== 8'hB3 || rx_data !== 8'hB3) begin
            $display("FAIL step 6 (UART): done=%0b busy=%0b tx=0x%02h rx=0x%02h",
                     seen_done, busy, tx_cap, rx_data);
            errors = errors + 1;
        end

        // 7. Async Manchester TX/RX loopback (0xA5 MSB-first) + flush abort check
        lc_mode = 2'b10; lsb_first = 1'b0; cmd_oversamp = 1'b0;
        @(negedge clk); lc_clear = 1'b1; @(posedge clk); @(negedge clk); lc_clear = 1'b0;
        load_tx(8'hA5);
        seen_done = 1'b0;
        pulse_start();
        #1;
        for (k = 0; k < 16; k = k + 1) begin
            tick_pace();
            if (done) seen_done = 1'b1;
        end
        if (!seen_done || busy || rx_data !== 8'hA5 || lc_rx_manch_err) begin
            $display("FAIL step 7a (Manch): done=%0b busy=%0b rx=0x%02h merr=%0b",
                     seen_done, busy, rx_data, lc_rx_manch_err);
            errors = errors + 1;
        end

        // Flush aborts active shift and drops busy & oe immediately
        pulse_start();
        #1;
        if (!busy) errors = errors + 1;
        @(negedge clk); flush = 1'b1; @(posedge clk); @(negedge clk); flush = 1'b0; #1;
        if (busy || tx_oe || sclk_oe) begin
            $display("FAIL step 7b (flush): busy=%0b tx_oe=%0b sclk_oe=%0b", busy, tx_oe, sclk_oe);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: all 7 pe_shifter checks passed (SPI0/SPI3/DLY/OD+STRETCH/ACK/UART/MANCH OK)");
        end else begin
            $display("FAIL: %0d error(s) in pe_shifter", errors);
        end
        $finish;
    end
endmodule
