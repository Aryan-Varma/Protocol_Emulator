`timescale 1ns/1ps
`default_nettype none

module tb_project;
    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    wire [7:0] uo_out;
    reg  [7:0] uio_in;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    tt_um_protocol_emulator_aryan_varma dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

    initial clk = 1'b0;
    always #8 clk = ~clk;  // ~62.5 MHz (~16 ns period)

    integer errors;
    integer cyc;
    reg [7:0] r0, r1, r2;

    // Background SPI Mode 0 slave watching uio_out[1:0] / uio_oe[1] and driving uio_in[2]
    reg       slave_armed;
    reg       seen_busy;
    reg       prev_sclk;
    reg [7:0] slave_tx;
    reg [7:0] mosi_cap;
    integer   spi_bit;
    integer   sclk_rises;

    always @(posedge clk) begin
        if (!rst_n || !slave_armed) begin
            prev_sclk  <= 1'b0;
            seen_busy  <= 1'b0;
            mosi_cap   <= 8'h00;
            spi_bit    <= 7;
            sclk_rises <= 0;
            uio_in[2]  <= slave_tx[7];
        end else begin
            if (uo_out[2]) seen_busy <= 1'b1;

            if (uio_oe[1]) begin
                if (uio_out[1] && !prev_sclk) begin
                    if (spi_bit >= 0) mosi_cap[spi_bit] <= uio_out[0];
                    sclk_rises <= sclk_rises + 1;
                end else if (!uio_out[1] && prev_sclk) begin
                    if (spi_bit > 0) uio_in[2] <= slave_tx[spi_bit - 1];
                    spi_bit <= spi_bit - 1;
                end
                prev_sclk <= uio_out[1];
            end
        end
    end

    task wait_clks;
        input integer n;
        integer c;
        begin
            for (c = 0; c < n; c = c + 1) @(posedge clk);
        end
    endtask

    task cs_begin;
        begin
            @(negedge clk);
            ui_in[1] = 1'b0;  // HOST_SCK = 0
            ui_in[0] = 1'b0;  // HOST_CS_N = 0
            wait_clks(6);
        end
    endtask

    task cs_end;
        begin
            wait_clks(6);
            @(negedge clk);
            ui_in[0] = 1'b1;  // HOST_CS_N = 1
            ui_in[2] = 1'b0;  // HOST_MOSI = 0
            wait_clks(6);
        end
    endtask

    task spi_xfer;
        input  [7:0] tx;
        output [7:0] rx;
        integer b;
        begin
            rx = 8'd0;
            for (b = 7; b >= 0; b = b - 1) begin
                @(negedge clk);
                ui_in[2] = tx[b];
                ui_in[1] = 1'b0;
                wait_clks(6);
                @(negedge clk);
                ui_in[1] = 1'b1;
                wait_clks(6);
                rx[b] = uo_out[0];  // HOST_MISO
            end
            @(negedge clk);
            ui_in[1] = 1'b0;
        end
    endtask

    task host_wr_reg;
        input [4:0] addr;
        input [7:0] val;
        begin
            cs_begin();
            spi_xfer({3'b000, addr}, r0);
            spi_xfer(val, r0);
            cs_end();
        end
    endtask

    task host_rd_reg;
        input  [4:0] addr;
        output [7:0] val;
        begin
            cs_begin();
            spi_xfer({3'b100, addr}, r0);
            spi_xfer(8'h00, r0);  // turnaround dummy byte
            spi_xfer(8'h00, val);
            cs_end();
        end
    endtask

    initial begin
        errors      = 0;
        rst_n       = 1'b0;
        ena         = 1'b1;
        ui_in       = 8'b0000_0001;  // HOST_CS_N idle high
        uio_in      = 8'h00;
        slave_armed = 1'b0;
        slave_tx    = 8'h3C;

        repeat (4) @(posedge clk);
        #1;
        if (uo_out !== 8'h00 || uio_oe !== 8'h00 || uio_out !== 8'h00) begin
            $display("FAIL step 1 (reset): uo=%02h uio_oe=%02h uio_out=%02h", uo_out, uio_oe, uio_out);
            errors = errors + 1;
        end

        @(negedge clk);
        rst_n = 1'b1;
        wait_clks(4);

        // Configure SPI Mode 0 duplex @ ~5 MHz + CRC-8/SMBUS + DONE IRQ
        host_wr_reg(5'h03, 8'h01);  // IRQ_MASK: DONE
        host_wr_reg(5'h06, 8'h05);  // DIV_INT_LO = 5 (6 clk/half-cycle)
        host_wr_reg(5'h0C, 8'h04);  // CHECK_CFG: crc_en=1, 8-bit, normal
        host_wr_reg(5'h0D, 8'h07);  // CRC_POLY_LO = 0x07 (SMBUS)
        host_wr_reg(5'h13, 8'h10);  // PIN_CFG_TX: sclk=uio[1], tx=uio[0]
        host_wr_reg(5'h14, 8'h12);  // PIN_CFG_RX: sclk_in=uio[1], rx=uio[2]
        host_wr_reg(5'h19, 8'h03);  // PIN_OE_INIT: uio[1:0] out, uio[2] in

        // Upload 7-instruction SPI script starting at line 0 (burst write 0x40)
        cs_begin();
        spi_xfer(8'h40, r0);
        spi_xfer(8'h71, r0); spi_xfer(8'h00, r0);  // 0: CTRL CLR_CRC
        spi_xfer(8'h1A, r0); spi_xfer(8'h01, r0);  // 1: SET PROTO_OUT[0] (CS_N) low
        spi_xfer(8'h40, r0); spi_xfer(8'h00, r0);  // 2: FIFO TX -> shifter
        spi_xfer(8'h3B, r0); spi_xfer(8'h70, r0);  // 3: SHIFT duplex, drv_clk, use_chk, 8 bits
        spi_xfer(8'h44, r0); spi_xfer(8'h00, r0);  // 4: FIFO shifter -> RX
        spi_xfer(8'h19, r0); spi_xfer(8'h01, r0);  // 5: SET PROTO_OUT[0] (CS_N) high
        spi_xfer(8'h98, r0); spi_xfer(8'h00, r0);  // 6: HALT SET_DONE=1
        cs_end();

        // Read back IMEM line 3 (0xC3) to confirm upload over host SPI
        cs_begin();
        spi_xfer(8'hC3, r0);
        spi_xfer(8'h00, r0);  // dummy
        spi_xfer(8'h00, r1);  // hi
        spi_xfer(8'h00, r2);  // lo
        cs_end();
        if ({r1, r2} !== 16'h3B70) begin
            $display("FAIL step 2 (IMEM verify): got 0x%02h%02h, exp 0x3B70", r1, r2);
            errors = errors + 1;
        end

        // Push 0xA5 into TX FIFO (0x20)
        cs_begin();
        spi_xfer(8'h20, r0);
        spi_xfer(8'hA5, r0);
        cs_end();

        // Arm slave BEFORE writing CMD=START so no SPI edge is missed
        @(negedge clk);
        slave_armed = 1'b1;
        host_wr_reg(5'h00, 8'h01);  // CMD = START

        // Wait for HOST_IRQ (uo_out[1]) to go high
        cyc = 0;
        while (!uo_out[1] && cyc < 500) begin
            @(posedge clk); #1;
            cyc = cyc + 1;
        end
        if (!uo_out[1] || uo_out[2] !== 1'b0 || !seen_busy || uo_out[3] !== 1'b1 ||
            mosi_cap !== 8'hA5 || sclk_rises !== 8) begin
            $display("FAIL step 3 (SPI run): irq=%0b busy=%0b seen_busy=%0b cs=%0b mosi=%02h rises=%0d",
                     uo_out[1], uo_out[2], seen_busy, uo_out[3], mosi_cap, sclk_rises);
            errors = errors + 1;
        end
        @(negedge clk);
        slave_armed = 1'b0;

        // Read back STATUS (0x46), FLAGS (0x01), RX FIFO (0x3C), CRC_RES_LO (0x72)
        host_rd_reg(5'h01, r1);
        if (r1 !== 8'h46) begin
            $display("FAIL step 4a (STATUS): got 0x%02h, exp 0x46", r1);
            errors = errors + 1;
        end
        host_rd_reg(5'h02, r1);
        if (r1 !== 8'h01) begin
            $display("FAIL step 4b (FLAGS): got 0x%02h, exp 0x01", r1);
            errors = errors + 1;
        end
        cs_begin();
        spi_xfer(8'hA0, r0);
        spi_xfer(8'h00, r0);  // dummy
        spi_xfer(8'h00, r1);
        cs_end();
        if (r1 !== 8'h3C) begin
            $display("FAIL step 4c (RX FIFO): got 0x%02h, exp 0x3C", r1);
            errors = errors + 1;
        end
        host_rd_reg(5'h11, r1);
        if (r1 !== 8'h72) begin
            $display("FAIL step 4d (CRC_RES_LO): got 0x%02h, exp 0x72", r1);
            errors = errors + 1;
        end

        // Clear DONE via W1C and verify HOST_IRQ drops low
        host_wr_reg(5'h02, 8'h01);
        wait_clks(3);
        if (uo_out[1] !== 1'b0) begin
            $display("FAIL step 5 (IRQ clear): uo_out[1] stayed high");
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: full-chip 24-pin smoke test passed (HOST SPI + SPI0 + CRC8 + IRQ OK)");
        end else begin
            $display("FAIL: %0d error(s) in tb_project", errors);
        end
        $finish;
    end
endmodule
