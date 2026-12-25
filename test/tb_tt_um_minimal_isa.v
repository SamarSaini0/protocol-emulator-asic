// =============================================================================
// tb_tt_um_minimal_isa.v
// Self-checking testbench for tt_um_minimal_isa.
// =============================================================================
`timescale 1ns / 1ps

module tb_tt_um_minimal_isa;
    reg  [7:0] ui_in;
    wire [7:0] uo_out;
    reg  [7:0] uio_in;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;
    reg        ena;
    reg        clk;
    reg        rst_n;

    tt_um_minimal_isa dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

    // 50 MHz clock (20 ns period)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    // -------------------------------------------------------------------------
    // Instruction encoder helpers
    // -------------------------------------------------------------------------
    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_SET  = 3'b100;
    localparam [2:0] OP_MOV  = 3'b101;

    localparam [2:0] JMP_ALWAYS = 3'b000;
    localparam [2:0] JMP_NOT_X  = 3'b001;
    localparam [2:0] JMP_X_DEC  = 3'b010;
    localparam [2:0] JMP_NOT_Y  = 3'b011;
    localparam [2:0] JMP_Y_DEC  = 3'b100;
    localparam [2:0] JMP_X_NE_Y = 3'b101;
    localparam [2:0] JMP_PIN_HI = 3'b110;
    localparam [2:0] JMP_PIN_LO = 3'b111;

    localparam [2:0] PINS    = 3'b000;
    localparam [2:0] REG_X   = 3'b001;
    localparam [2:0] REG_Y   = 3'b010;
    localparam [2:0] NULL_R  = 3'b011;
    localparam [2:0] UIO_OUT = 3'b011; // SET/MOV dst
    localparam [2:0] PINDIRS = 3'b100;
    localparam [2:0] REG_PC  = 3'b101;
    localparam [2:0] REG_ISR = 3'b110;
    localparam [2:0] REG_OSR = 3'b111;
    localparam [2:0] OUT_UIO = 3'b111; // OUT dst

    localparam [1:0] MOV_NONE = 2'b00;
    localparam [1:0] MOV_INV  = 2'b01;
    localparam [1:0] MOV_REV  = 2'b10;

    function [15:0] enc_jmp;
        input [3:0] dly; input [2:0] cond; input [4:0] addr;
        enc_jmp = {OP_JMP, dly, cond, 1'b0, addr};
    endfunction

    function [15:0] enc_wait;
        input [3:0] dly; input pol; input [3:0] pin;
        enc_wait = {OP_WAIT, dly, pol, pin, 4'b0000};
    endfunction

    function [15:0] enc_in;
        input [3:0] dly; input [2:0] src; input [4:0] bits;
        enc_in = {OP_IN, dly, src, 1'b0, bits};
    endfunction

    function [15:0] enc_out;
        input [3:0] dly; input [2:0] dst; input [4:0] bits;
        enc_out = {OP_OUT, dly, dst, 1'b0, bits};
    endfunction

    function [15:0] enc_set;
        input [3:0] dly; input [2:0] dst; input [4:0] val;
        enc_set = {OP_SET, dly, dst, 1'b0, val};
    endfunction

    function [15:0] enc_mov;
        input [3:0] dly; input [2:0] dst; input [1:0] op; input [2:0] src;
        enc_mov = {OP_MOV, dly, dst, op, src, 1'b0};
    endfunction

    // -------------------------------------------------------------------------
    // Host SPI Mode 0 helpers (ui_in[7]=en, ui_in[6]=sck, ui_in[5]=mosi, uo_out[7]=miso)
    // -------------------------------------------------------------------------
    task spi_xfer;
        input  [7:0]  cmd;
        input  [15:0] wdata;
        output [7:0]  status_out;
        output [15:0] rdata_out;
        reg [23:0] tx;
        reg [23:0] rx;
        integer b;
        begin
            tx = {cmd, wdata};
            rx = 24'd0;
            // Assert host_en, sck=0
            ui_in[7:5] = 3'b100;
            repeat (4) @(posedge clk);
            for (b = 23; b >= 0; b = b - 1) begin
                ui_in[5] = tx[b];
                ui_in[6] = 1'b0;
                repeat (3) @(posedge clk);
                ui_in[6] = 1'b1;
                repeat (3) @(posedge clk);
                rx[b] = uo_out[7];
                ui_in[6] = 1'b0;
                repeat (2) @(posedge clk);
            end
            // Deassert host_en
            ui_in[7:5] = 3'b000;
            repeat (4) @(posedge clk);
            status_out = rx[23:16];
            rdata_out  = rx[15:0];
        end
    endtask

    task host_wr_imem;
        input [4:0] addr; input [15:0] instr;
        reg [7:0] st; reg [15:0] rd;
        begin
            spi_xfer({1'b1, 2'b00, addr}, instr, st, rd);
        end
    endtask

    task host_wr_cfg;
        input [4:0] addr; input [15:0] val;
        reg [7:0] st; reg [15:0] rd;
        begin
            spi_xfer({1'b1, 2'b10, addr}, val, st, rd);
        end
    endtask

    task host_rd_cfg;
        input [4:0] addr; output [15:0] val;
        reg [7:0] st;
        begin
            spi_xfer({1'b0, 2'b10, addr}, 16'd0, st, val);
        end
    endtask

    task host_push_tx;
        input [15:0] val;
        reg [7:0] st; reg [15:0] rd;
        begin
            spi_xfer(8'b1_01_00000, val, st, rd);
        end
    endtask

    task host_pop_rx;
        output [15:0] val;
        reg [7:0] st;
        begin
            spi_xfer(8'b0_01_00000, 16'd0, st, val);
        end
    endtask

    // -------------------------------------------------------------------------
    // Checking helpers
    // -------------------------------------------------------------------------
    integer pass_cnt = 0;
    integer fail_cnt = 0;

    task check_eq;
        input [255:0] label;
        input [15:0]  got;
        input [15:0]  exp;
        begin
            if (got === exp) begin
                $display("[PASS] %0s: got 0x%04h", label, got);
                pass_cnt = pass_cnt + 1;
            end else begin
                $display("[FAIL] %0s: got 0x%04h, expected 0x%04h", label, got, exp);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    task reset_dut;
        begin
            ui_in  = 8'd0;
            uio_in = 8'd0;
            ena    = 1'b1;
            rst_n  = 1'b0;
            repeat (5) @(posedge clk);
            rst_n  = 1'b1;
            repeat (3) @(posedge clk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    reg [15:0] rd_val;
    reg [15:0] status_w;
    reg [7:0]  st;
    integer    k;
    integer    ce_count;
    reg [7:0]  captured_byte;

    initial begin
        $dumpfile("tb_tt_um_minimal_isa.vcd");
        $dumpvars(0, tb_tt_um_minimal_isa);

        // =====================================================================
        // TEST 1: Host SPI register & IMEM read/write
        // =====================================================================
        reset_dut();
        host_wr_cfg(5'd1, 16'h0123); // CLKDIV_INT
        host_wr_cfg(5'd2, 16'h00AB); // CLKDIV_FRAC
        host_rd_cfg(5'd1, rd_val);
        check_eq("SPI CLKDIV_INT rw", rd_val, 16'h0123);
        host_rd_cfg(5'd2, rd_val);
        check_eq("SPI CLKDIV_FRAC rw", rd_val, 16'h00AB);

        host_wr_imem(5'd3, 16'hBEEF);
        spi_xfer({1'b0, 2'b00, 5'd3}, 16'd0, st, rd_val);
        check_eq("SPI IMEM[3] rw", rd_val, 16'hBEEF);

        // =====================================================================
        // TEST 2: SET, MOV (none/inv/rev), and force-exec
        // =====================================================================
        reset_dut();
        host_wr_cfg(5'd6, enc_set(4'd0, REG_X, 5'b10101));   // X = 0x0015
        host_rd_cfg(5'd8, rd_val);
        check_eq("SET X = 0x0015", rd_val, 16'h0015);

        host_wr_cfg(5'd6, enc_mov(4'd0, REG_Y, MOV_INV, REG_X)); // Y = ~0x0015 = 0xFFEA
        host_rd_cfg(5'd9, rd_val);
        check_eq("MOV Y, ~X", rd_val, 16'hFFEA);

        host_wr_cfg(5'd6, enc_mov(4'd0, REG_Y, MOV_REV, REG_X)); // Y = rev(0x0015) = 0xA800
        host_rd_cfg(5'd9, rd_val);
        check_eq("MOV Y, rev(X)", rd_val, 16'hA800);

        host_wr_cfg(5'd6, enc_set(4'd0, PINDIRS, 5'b10110)); // uio_oe = 0x16
        check_eq("SET PINDIRS", {8'd0, uio_oe}, 16'h0016);

        host_wr_cfg(5'd6, enc_set(4'd0, PINS, 5'b01011));    // uo_out[4:0] = 0x0B
        check_eq("SET PINS", {8'd0, uo_out}, 16'h000B);

        // =====================================================================
        // TEST 3: JMP X-- loop + delay[3:0]
        //   0: SET X, 3         (4 iterations: X = 3,2,1,0)
        //   1: SET PINS, 1 [2]  (3 cycles high)
        //   2: SET PINS, 0 [1]  (2 cycles low)
        //   3: JMP X--, 1       (repeat until X==0)
        //   4: JMP 4            (park)
        // =====================================================================
        reset_dut();
        host_wr_imem(5'd0, enc_set(4'd0, REG_X, 5'd3));
        host_wr_imem(5'd1, enc_set(4'd2, PINS, 5'd1));
        host_wr_imem(5'd2, enc_set(4'd1, PINS, 5'd0));
        host_wr_imem(5'd3, enc_jmp(4'd0, JMP_X_DEC, 5'd1));
        host_wr_imem(5'd4, enc_jmp(4'd0, JMP_ALWAYS, 5'd4));

        host_wr_cfg(5'd0, 16'h0001); // sm_en = 1
        repeat (40) @(posedge clk);
        host_rd_cfg(5'd8, rd_val);
        check_eq("JMP X-- final X", rd_val, 16'h0000);
        host_rd_cfg(5'd7, rd_val);
        check_eq("JMP X-- parked PC=4", {11'd0, rd_val[4:0]}, 16'd4);

        // =====================================================================
        // TEST 4: WAIT (pol, pin) stall and resume
        //   0: WAIT 1, pin 0 (ui_in[0])
        //   1: SET PINS, 5
        //   2: WAIT 0, pin 8 (uio_in[0])
        //   3: SET PINS, 10
        //   4: JMP 4
        // =====================================================================
        reset_dut();
        ui_in[0]  = 1'b0;
        uio_in[0] = 1'b1;
        host_wr_imem(5'd0, enc_wait(4'd0, 1'b1, 4'd0));
        host_wr_imem(5'd1, enc_set(4'd0, PINS, 5'd5));
        host_wr_imem(5'd2, enc_wait(4'd0, 1'b0, 4'd8));
        host_wr_imem(5'd3, enc_set(4'd0, PINS, 5'd10));
        host_wr_imem(5'd4, enc_jmp(4'd0, JMP_ALWAYS, 5'd4));

        host_wr_cfg(5'd0, 16'h0001);
        repeat (6) @(posedge clk);
        check_eq("WAIT(1,ui0) stalled", {8'd0, uo_out}, 16'h0000);

        ui_in[0] = 1'b1;
        repeat (6) @(posedge clk);
        check_eq("WAIT(1,ui0) passed -> 5", {8'd0, uo_out}, 16'h0005);

        uio_in[0] = 1'b0;
        repeat (6) @(posedge clk);
        check_eq("WAIT(0,uio0) passed -> 10", {8'd0, uo_out}, 16'h000A);

        // =====================================================================
        // TEST 5: OUT auto-pull (8-bit LSB-first) + IN auto-push loopback
        //   Use uo_out[0] -> wire back via uio_in[0] in TB!
        //   Program shifts out 8 bits from TX FIFO onto uo_out[0] and shifts
        //   each bit back in from uio_in[0] (in_base = 8).
        // =====================================================================
        reset_dut();
        // PINCTRL: in_base=8, out_base=0, set_base=0, jmp_pin=0
        host_wr_cfg(5'd3, 16'h0008);
        // SHIFTCTRL: push_thresh=8, pull_thresh=8, autopush=1, autopull=1, in_dir=1(R), out_dir=1(R)
        host_wr_cfg(5'd4, (16'd1 << 13) | (16'd1 << 12) | (16'd1 << 11) | (16'd1 << 10) | (16'd8 << 5) | 16'd8);
        // WRAP: top=1, bottom=0, set_count=5
        host_wr_cfg(5'd5, (16'd0 << 8) | (16'd1 << 3) | 16'd5);

        // Program:
        //   0: OUT PINS, 1 [1]  (drive bit onto uo_out[0], give 1 cycle for TB wire copy)
        //   1: IN  PINS, 1      (sample uio_in[0] into ISR)
        host_wr_imem(5'd0, enc_out(4'd1, PINS, 5'd1));
        host_wr_imem(5'd1, enc_in(4'd0, PINS, 5'd1));

        // Push byte 0xA5 (LSB-first) into TX FIFO
        host_push_tx(16'h00A5);
        // Start SM
        host_wr_cfg(5'd0, 16'h0001);

        // Mirror uo_out[0] -> uio_in[0] continuously for 40 cycles
        for (k = 0; k < 40; k = k + 1) begin
            @(negedge clk);
            uio_in[0] = uo_out[0];
        end

        host_pop_rx(rd_val);
        // Right-shifted 8 bits land in [15:8]
        check_eq("OUT/IN loopback 0xA5", rd_val, 16'hA500);

        // =====================================================================
        // TEST 6: OUT to UIO_OE (I2C open-drain simulation)
        //   WAIT for ui_in[0]==1 trigger, then shift 0x5A (LSB-first) -> uio_oe[0]
        // =====================================================================
        reset_dut();
        ui_in[0] = 1'b0;
        // out_base = 8 -> out_base[2:0] = 0 -> uio_oe[0]
        host_wr_cfg(5'd3, 16'h0080);
        // pull_thresh = 8, autopull = 1, out_shiftdir = 1 (LSB-first)
        host_wr_cfg(5'd4, (16'd1 << 13) | (16'd1 << 11) | (16'd8 << 5) | 16'd16);
        // wrap_top = 1, wrap_bottom = 1, set_count = 5 (stay on OUT PINDIRS, 1)
        host_wr_cfg(5'd5, (16'd1 << 8) | (16'd1 << 3) | 16'd5);
        // Push 0x5A
        host_push_tx(16'h005A);
        // 0: WAIT 1, pin 0 (gate start)
        // 1: OUT PINDIRS, 1 [0]
        host_wr_imem(5'd0, enc_wait(4'd0, 1'b1, 4'd0));
        host_wr_imem(5'd1, enc_out(4'd0, PINDIRS, 5'd1));
        host_wr_cfg(5'd0, 16'h0001);

        // Trigger start and capture all 8 bits deterministically
        captured_byte = 8'd0;
        @(negedge clk);
        ui_in[0] = 1'b1;
        @(posedge clk); // executes WAIT 1, pin 0 -> pc=1
        for (k = 0; k < 8; k = k + 1) begin
            @(posedge clk); // executes OUT PINDIRS, 1
            @(negedge clk);
            captured_byte[k] = uio_oe[0];
        end
        check_eq("I2C OUT PINDIRS 0x5A", {8'd0, captured_byte}, 16'h005A);

        // =====================================================================
        // TEST 7: Fractional clock divider (2.5 cycles average)
        //   Run for 50 clock cycles -> expect exactly 20 sm_ce pulses!
        // =====================================================================
        reset_dut();
        host_wr_cfg(5'd1, 16'd2);   // div_int = 2
        host_wr_cfg(5'd2, 16'd128); // div_frac = 128 (0.5)
        host_wr_imem(5'd0, enc_jmp(4'd0, JMP_ALWAYS, 5'd0));
        host_wr_cfg(5'd0, 16'h0001);

        // Wait for sm_en to assert synchronously
        wait (dut.sm_en == 1'b1);
        ce_count = 0;
        for (k = 0; k < 50; k = k + 1) begin
            if (dut.sm_ce) ce_count = ce_count + 1;
            @(posedge clk);
        end
        check_eq("CLKDIV 2.5 -> 20/50", ce_count[15:0], 16'd20);

        // =====================================================================
        // Summary
        // =====================================================================
        $display("=============================================");
        $display("TOTAL PASS: %0d   TOTAL FAIL: %0d", pass_cnt, fail_cnt);
        $display("=============================================");
        if (fail_cnt != 0) $fatal(1, "Simulation had failures!");
        $finish;
    end

endmodule
