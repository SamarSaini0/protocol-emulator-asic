// =============================================================================
// pio_fifo.v
// Synchronous FWFT (First-Word Fall-Through) FIFO for PIO TX/RX queues.
// =============================================================================
`default_nettype none

module pio_fifo #(
    parameter DATA_W = 16,
    parameter DEPTH  = 4,
    parameter ADDR_W = 2
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clr,
    input  wire              wr_en,
    input  wire [DATA_W-1:0] wr_data,
    input  wire              rd_en,
    output wire [DATA_W-1:0] rd_data,
    output wire              full,
    output wire              empty,
    output reg  [ADDR_W:0]   count
);
    localparam [ADDR_W:0]   DEPTH_VAL = DEPTH;
    localparam [ADDR_W-1:0] LAST_IDX  = DEPTH - 1;
    localparam [ADDR_W-1:0] PTR_ONE   = {{(ADDR_W-1){1'b0}}, 1'b1};
    localparam [ADDR_W:0]   CNT_ONE   = {{ADDR_W{1'b0}}, 1'b1};

    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;

    assign empty   = (count == {(ADDR_W+1){1'b0}});
    assign full    = (count == DEPTH_VAL);
    assign rd_data = mem[rd_ptr];

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    integer i;
    always @(posedge clk) begin
        if (!rst_n || clr) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            count  <= {(ADDR_W+1){1'b0}};
            for (i = 0; i < DEPTH; i = i + 1) begin
                mem[i] <= {DATA_W{1'b0}};
            end
        end else begin
            if (do_wr) begin
                mem[wr_ptr] <= wr_data;
                wr_ptr <= (wr_ptr == LAST_IDX) ? {ADDR_W{1'b0}} : (wr_ptr + PTR_ONE);
            end
            if (do_rd) begin
                rd_ptr <= (rd_ptr == LAST_IDX) ? {ADDR_W{1'b0}} : (rd_ptr + PTR_ONE);
            end
            case ({do_wr, do_rd})
                2'b10:   count <= count + CNT_ONE;
                2'b01:   count <= count - CNT_ONE;
                default: count <= count;
            endcase
        end
    end

endmodule

`default_nettype wire
