// Loads the assembler's .spi output into the real design and exercises each example.
// Usage: vvp sim +frames=prog.spi +test=uart_tx|uart_rx|spi|i2c [+cpol=] [+cpha=]
`timescale 1ns/1ps
module tb_pasm;
  reg clk = 0, rst_n = 0;
  reg [7:0] ui = 0;
  wire [7:0] uo, uio_out, uio_oe;
  reg rx = 1, miso = 0, t_sda = 1, t_scl = 1;
  reg [255:0] test;
  wire i2c = test == "i2c", spi = test == "spi";
  wire sda = !(uio_oe[0] && !uio_out[0]) && t_sda;
  wire scl = !(uio_oe[1] && !uio_out[1]) && t_scl;
  wire [7:0] uio_in = i2c ? {6'h3f, scl, sda} : {7'h7f, spi ? miso : rx};
  tt_um_minimal_isa dut (.ui_in(ui), .uo_out(uo), .uio_in(uio_in), .uio_out(uio_out),
                         .uio_oe(uio_oe), .ena(1'b1), .clk(clk), .rst_n(rst_n));
  always #10 clk = ~clk;   // 50 MHz

  integer errors = 0, i;
  reg [15:0] r;
  task check(input [255:0] what, input [31:0] got, input [31:0] want);
    if (got !== want) begin errors = errors + 1; $display("FAIL %0s: got %h want %h", what, got, want); end
    else $display("ok   %0s: %h", what, got);
  endtask
  task frame(input [23:0] t);
    integer b; reg [23:0] q;
    begin
      ui[7:6] = 2'b10; repeat (4) @(negedge clk);
      for (b = 23; b >= 0; b = b - 1) begin
        ui[5] = t[b]; ui[6] = 0; repeat (4) @(negedge clk);
        q[b] = uo[7]; ui[6] = 1; repeat (4) @(negedge clk);
      end
      ui[6] = 0; repeat (4) @(negedge clk);
      ui[7:5] = 0; repeat (4) @(negedge clk);
      r = q[15:0];
    end
  endtask
  task push(input [15:0] w); frame({8'hA0, w}); endtask
  task pop; frame(24'h200000); endtask

  // ---- UART, 115200 baud with real-time bit periods
  localparam real BIT = 1.0e9 / 115200;
  reg [7:0] got [0:7]; integer n = 0, framing = 0, k;
  initial forever begin
    @(negedge uo[0]);
    if (test == "uart_tx" && rst_n && dut.sm_en) begin
      #(BIT / 2) if (uo[0] !== 0) framing = framing + 1;
      for (k = 0; k < 8; k = k + 1) #(BIT) got[n][k] = uo[0];
      #(BIT) if (uo[0] !== 1) framing = framing + 1;
      n = n + 1;
    end
  end
  task uart_send(input [7:0] b, input real t);
    integer j; reg [9:0] f;
    begin f = {1'b1, b, 1'b0}; for (j = 0; j < 10; j = j + 1) begin rx = f[j]; #(t); end end
  endtask

  // ---- SPI target, strict about which edge it drives and samples on
  integer cpol = 0, cpha = 0, nbits = 0;
  reg [7:0] s_in, s_out; time sck_last = 0, sck_per = 0;
  wire cs = uo[2], sck = uo[1] ^ cpol[0];
  always @(negedge cs) if (spi) begin nbits = 0; s_out = 8'h3C; if (!cpha) miso = s_out[7]; end
  always @(posedge sck) if (spi && !cs) begin
    if (nbits > 0) sck_per = $time - sck_last;
    sck_last = $time;
    if (cpha) begin miso = s_out[7]; s_out = s_out << 1; end
    else begin s_in = {s_in[6:0], uo[0]}; nbits = nbits + 1; end
  end
  always @(negedge sck) if (spi && !cs) begin
    if (cpha) begin s_in = {s_in[6:0], uo[0]}; nbits = nbits + 1; end
    else begin s_out = s_out << 1; miso = s_out[7]; end
  end

  // ---- I2C target at address 0x50 with clock stretching and bus timing checks
  integer ib = 0, starts = 0, stops = 0, nb = 0; reg active = 0, sel = 0, rd = 0, mack = 1;
  reg [7:0] sh, wrote [0:7], rdata; time t_fall = 0, t_rise = 0, min_low = 1000000, min_high = 1000000;
  always @(negedge sda) if (i2c && scl && rst_n) begin starts = starts + 1; active = 1; ib = 0; nb = 0; sel = 0; rd = 0; end
  always @(posedge sda) if (i2c && scl && rst_n) begin stops = stops + 1; active = 0; end
  always @(posedge scl) if (i2c && active) begin
    if ($time - t_fall < min_low) min_low = $time - t_fall;
    t_rise = $time;
    if (ib < 8) sh = {sh[6:0], sda}; else mack = sda;
    ib = ib + 1;
  end
  always @(negedge scl) if (i2c && active) begin
    if (ib > 0 && $time - t_rise < min_high) min_high = $time - t_rise;
    t_fall = $time;
    #200;
    if (ib == 8) begin
      if (nb == 0) begin sel = sh[7:1] == 7'h50; rd = sh[0]; rdata = 8'h9A; t_sda = !sel; end
      else if (sel && !rd) begin wrote[nb - 1] = sh; t_sda = 0; end
      else t_sda = 1;
      t_scl = 0; #20000 t_scl = 1;              // stretch every ACK
    end else if (ib == 9) begin
      ib = 0; if (nb > 0 && rd) rdata = rdata + 1; nb = nb + 1;
      t_sda = (sel && rd && !(nb > 1 && mack)) ? rdata[7] : 1;
    end else if (sel && rd && nb > 0) t_sda = rdata[7 - ib];
  end
  // data byte, start flag, ack-a-read flag, stop flag
  task i2c_byte(input [7:0] b, input s, input a, input p);
    begin push({s, ~b, a, p, p, 4'b0}); #200000; pop; end
  endtask

  reg [23:0] frames [0:63]; reg [1023:0] path;
  initial begin
    if (!$value$plusargs("test=%s", test) || !$value$plusargs("frames=%s", path)) $fatal(1, "need +test and +frames");
    if (!$value$plusargs("cpol=%d", cpol)) cpol = 0;
    if (!$value$plusargs("cpha=%d", cpha)) cpha = 0;
    $readmemh(path, frames);
    repeat (5) @(negedge clk); rst_n = 1; repeat (5) @(negedge clk);
    // Load twice: loading over a running program must also work
    repeat (2) for (i = 0; i < 64 && frames[i] !== 24'bx; i = i + 1) frame(frames[i]);
    n = 0; framing = 0;
    if (test == "uart_tx") begin
      #(BIT * 12) n = 0; framing = 0;
      push(16'h200 | 8'h55 << 1); push(16'h200 | 8'hC3 << 1); push(16'h200 | 8'h00 << 1);
      #(BIT * 35) check("bytes sent", n, 3); check("data", {got[0], got[1], got[2]}, 24'h55C300);
      check("framing errors", framing, 0);
    end else if (test == "uart_rx") begin
      uart_send(8'hA7, BIT); uart_send(8'h01, BIT * 1.02); uart_send(8'hF0, BIT * 0.98);
      fork uart_send(8'h96, BIT); #(BIT * 3) frame(24'h210000); join
      #(BIT);
      pop; check("byte 0", r >> 8, 8'hA7); pop; check("byte 1 (2% slow)", r >> 8, 8'h01);
      pop; check("byte 2 (2% fast)", r >> 8, 8'hF0); pop; check("byte 3 (host busy)", r >> 8, 8'h96);
    end else if (spi) begin
      push(16'hB400); #20000 check("target got", s_in, 8'hB4); check("bits", nbits, 8);
      pop; check("controller got", r, 16'h003C); check("CS idle", cs, 1); check("SCK idle", uo[1], cpol);
      push(16'h0F00); #20000 check("target got", s_in, 8'h0F); check("SCK period ns", sck_per, 1000);
    end else if (i2c) begin
      starts = 0; stops = 0;
      i2c_byte(8'hA0, 1, 0, 0); check("address ACK", r, {8'hA0, 1'b0});
      i2c_byte(8'h12, 0, 0, 0); check("data ACK", r, {8'h12, 1'b0});
      i2c_byte(8'h34, 0, 0, 1); check("target wrote", {wrote[0], wrote[1]}, 16'h1234);
      i2c_byte(8'hA1, 1, 0, 0); check("read address ACK", r, {8'hA1, 1'b0});
      i2c_byte(8'hFF, 0, 1, 0); check("read byte 0, ACKed", r, {8'h9A, 1'b0});
      i2c_byte(8'hFF, 0, 0, 1); check("read byte 1, NACKed", r, {8'h9B, 1'b1});
      i2c_byte(8'h42, 1, 0, 1); check("absent address NACK", r, {8'h42, 1'b1});
      i2c_byte(8'hA0, 1, 0, 0); i2c_byte(8'h77, 0, 0, 0);
      i2c_byte(8'hA1, 1, 0, 0); check("repeated START, read ACK", r, {8'hA1, 1'b0});
      check("target wrote", wrote[0], 8'h77);
      i2c_byte(8'hFF, 0, 0, 1); check("read after repeated START", r, {8'h9A, 1'b1});
      check("starts", starts, 5); check("stops", stops, 4);
      check("bus idle", {sda, scl}, 2'b11);
      check("SCL low >= 4.7 us", min_low >= 4700, 1); check("SCL high >= 4.0 us", min_high >= 4000, 1);
      $display("     min low %0d ns, min high %0d ns", min_low, min_high);
    end else $fatal(1, "unknown test");
    if (errors) $fatal(1, "%0d errors", errors);
    $display("PASS"); $finish;
  end
endmodule
