// =============================================================================
// pio_clkdiv.v
// RP2040-inspired 16.8 fractional clock divider.
// Generates a single-cycle synchronous clock-enable pulse `ce`.
//   effective period = div_int + (div_frac / 256)   [div_int==0 treated as 1]
// =============================================================================
`default_nettype none

module pio_clkdiv (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        restart,
    input  wire [15:0] div_int,
    input  wire [7:0]  div_frac,
    output wire        ce
);
    reg [15:0] int_cnt;
    reg [7:0]  frac_acc;

    wire [15:0] eff_int = (div_int == 16'd0) ? 16'd1 : div_int;
    wire [8:0]  frac_sum = {1'b0, frac_acc} + {1'b0, div_frac};
    wire [16:0] next_period = {1'b0, eff_int} + {16'd0, frac_sum[8]};
    wire [16:0] next_reload = next_period - 17'd1;

    assign ce = en && !restart && (int_cnt == 16'd0);

    always @(posedge clk) begin
        if (!rst_n || restart) begin
            int_cnt  <= 16'd0;
            frac_acc <= 8'd0;
        end else if (en) begin
            if (int_cnt == 16'd0) begin
                frac_acc <= frac_sum[7:0];
                int_cnt  <= next_reload[15:0];
            end else begin
                int_cnt  <= int_cnt - 16'd1;
            end
        end
    end

endmodule

`default_nettype wire
