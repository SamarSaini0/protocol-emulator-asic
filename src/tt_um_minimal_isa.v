// =============================================================================
// tt_um_minimal_isa.v
// Tiny Tapeout top-level wrapper for the Minimal 16-bit RP2040-inspired PIO.
//
// Pin mapping:
//   RUN mode  (ui_in[7] == 0):
//     ui_in[6:0]  -> PIO input pins [6:0] (pin [7] reads 0)
//     uio_in[7:0] -> PIO input pins [15:8]
//     uo_out[7:0] -> PIO output pins [7:0]
//     uio_out[7:0]-> PIO output pins [15:8]
//     uio_oe[7:0] -> PIO output enables (1=output, 0=input)
//
//   HOST mode (ui_in[7] == 1): 24-bit SPI Mode 0 slave (8-bit cmd + 16-bit data)
//     ui_in[7]    -> host_en  (active high CS)
//     ui_in[6]    -> host_sck (clock, sampled synchronously by clk)
//     ui_in[5]    -> host_mosi
//     uo_out[7]   -> host_miso (muxed only while ui_in[7] == 1)
//     Note: pio_ui_in is latched while host_en == 1 so SPI traffic cannot
//           trigger false pin reads in the PIO core.
// =============================================================================
`default_nettype none

module tt_um_minimal_isa #(
    parameter IMEM_DEPTH = 32,
    parameter PC_W       = 5,
    parameter FIFO_DEPTH = 4,
    parameter FIFO_AW    = 2
) (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
    // Avoid unused warning on ena
    wire _unused = &{ena, 1'b0};

    localparam [PC_W-1:0] WRAP_TOP_RST = IMEM_DEPTH - 1;

    // -------------------------------------------------------------------------
    // Instruction memory (32 x 16-bit default)
    // -------------------------------------------------------------------------
    reg [15:0] imem [0:IMEM_DEPTH-1];

    // -------------------------------------------------------------------------
    // Configuration registers
    // -------------------------------------------------------------------------
    reg        sm_en;
    reg [15:0] div_int;
    reg [7:0]  div_frac;
    reg [3:0]  in_base;
    reg [3:0]  out_base;
    reg [3:0]  set_base;
    reg [3:0]  jmp_pin;
    reg [4:0]  push_thresh;
    reg [4:0]  pull_thresh;
    reg        autopush;
    reg        autopull;
    reg        in_shiftdir;
    reg        out_shiftdir;
    reg [2:0]  set_count;
    reg [PC_W-1:0] wrap_top;
    reg [PC_W-1:0] wrap_bottom;

    // Single-cycle control pulses from host interface
    reg        sm_restart;
    reg        fifo_clr;
    reg        force_exec;
    reg [15:0] exec_instr;
    reg        host_tx_wr_en;
    reg [15:0] host_tx_wr_data;
    reg        host_rx_rd_en;

    // -------------------------------------------------------------------------
    // Clock divider
    // -------------------------------------------------------------------------
    wire sm_ce;
    pio_clkdiv u_clkdiv (
        .clk      (clk),
        .rst_n    (rst_n),
        .en       (sm_en),
        .restart  (sm_restart),
        .div_int  (div_int),
        .div_frac (div_frac),
        .ce       (sm_ce)
    );

    // -------------------------------------------------------------------------
    // TX and RX FIFOs
    // -------------------------------------------------------------------------
    wire        tx_rd_en;
    wire [15:0] tx_rd_data;
    wire        tx_full, tx_empty;
    wire [FIFO_AW:0] tx_count;

    wire        rx_wr_en;
    wire [15:0] rx_wr_data;
    wire [15:0] rx_rd_data;
    wire        rx_full, rx_empty;
    wire [FIFO_AW:0] rx_count;

    pio_fifo #(
        .DATA_W (16),
        .DEPTH  (FIFO_DEPTH),
        .ADDR_W (FIFO_AW)
    ) u_tx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clr     (fifo_clr),
        .wr_en   (host_tx_wr_en),
        .wr_data (host_tx_wr_data),
        .rd_en   (tx_rd_en),
        .rd_data (tx_rd_data),
        .full    (tx_full),
        .empty   (tx_empty),
        .count   (tx_count)
    );

    pio_fifo #(
        .DATA_W (16),
        .DEPTH  (FIFO_DEPTH),
        .ADDR_W (FIFO_AW)
    ) u_rx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clr     (fifo_clr),
        .wr_en   (rx_wr_en),
        .wr_data (rx_wr_data),
        .rd_en   (host_rx_rd_en),
        .rd_data (rx_rd_data),
        .full    (rx_full),
        .empty   (rx_empty),
        .count   (rx_count)
    );

    // -------------------------------------------------------------------------
    // Host SPI synchronizers & input latch
    // -------------------------------------------------------------------------
    reg [1:0] en_sync;
    reg [1:0] sck_sync;
    reg [1:0] mosi_sync;
    reg       en_prev;
    reg       sck_prev;
    reg [7:0] ui_in_latched;

    wire host_en_raw = ui_in[7];
    wire host_en_act = en_sync[1];
    wire en_rise     = en_sync[1] && !en_prev;
    wire sck_rise    = en_sync[1] && sck_sync[1] && !sck_prev;
    wire sck_fall    = en_sync[1] && !sck_sync[1] && sck_prev;

    wire [7:0] pio_ui_in = (!host_en_act && !host_en_raw) ? {1'b0, ui_in[6:0]} : ui_in_latched;

    // -------------------------------------------------------------------------
    // PIO Core
    // -------------------------------------------------------------------------
    wire [PC_W-1:0] imem_addr;
    wire [15:0]     imem_rdata = imem[imem_addr];

    wire [7:0]      pio_uo_out;
    wire [PC_W-1:0] sm_pc;
    wire [3:0]      sm_delay_cnt;
    wire            sm_stalled;
    wire [15:0]     reg_x, reg_y, reg_isr, reg_osr;
    wire [4:0]      isr_cnt, osr_cnt;

    pio_core #(
        .IMEM_DEPTH (IMEM_DEPTH),
        .PC_W       (PC_W)
    ) u_core (
        .clk          (clk),
        .rst_n        (rst_n),
        .sm_en        (sm_en),
        .sm_ce        (sm_ce),
        .restart      (sm_restart),
        .force_exec   (force_exec),
        .exec_instr   (exec_instr),
        .imem_addr    (imem_addr),
        .imem_rdata   (imem_rdata),
        .in_base      (in_base),
        .out_base     (out_base),
        .set_base     (set_base),
        .jmp_pin      (jmp_pin),
        .set_count    (set_count),
        .push_thresh  (push_thresh),
        .pull_thresh  (pull_thresh),
        .autopush     (autopush),
        .autopull     (autopull),
        .in_shiftdir  (in_shiftdir),
        .out_shiftdir (out_shiftdir),
        .wrap_top     (wrap_top),
        .wrap_bottom  (wrap_bottom),
        .tx_rd_en     (tx_rd_en),
        .tx_rd_data   (tx_rd_data),
        .tx_empty     (tx_empty),
        .tx_full      (tx_full),
        .rx_wr_en     (rx_wr_en),
        .rx_wr_data   (rx_wr_data),
        .rx_empty     (rx_empty),
        .rx_full      (rx_full),
        .in_pins      ({uio_in, pio_ui_in}),
        .uo_out       (pio_uo_out),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe),
        .pc           (sm_pc),
        .delay_cnt    (sm_delay_cnt),
        .stalled      (sm_stalled),
        .reg_x        (reg_x),
        .reg_y        (reg_y),
        .reg_isr      (reg_isr),
        .reg_osr      (reg_osr),
        .isr_cnt      (isr_cnt),
        .osr_cnt      (osr_cnt)
    );

    // -------------------------------------------------------------------------
    // Host SPI slave state & readback mux
    // Frame: 24 bits MSB-first = cmd[7:0] + data[15:0]
    //   cmd[7]:   0=READ, 1=WRITE
    //   cmd[6:5]: 00=IMEM[cmd[4:0]]
    //             01=FIFO (0=TX wr / RX rd, 1=STATUS rd)
    //             10=CTRL/CFG regs (addr = cmd[4:0])
    // -------------------------------------------------------------------------
    reg [4:0]  bit_cnt;
    reg [15:0] shift_in;
    reg [7:0]  cmd_reg;
    reg [15:0] miso_shift;
    reg        miso_out;

    wire [7:0] status_byte = {2'b00, sm_stalled, sm_en, rx_full, rx_empty, tx_full, tx_empty};

    wire [15:0] status_word = {
        3'b000,
        rx_count,     // [12:10] (3 bits for DEPTH<=4)
        3'b000,
        tx_count,     // [6:4]   (3 bits for DEPTH<=4)
        sm_stalled,   // [3]
        sm_en,        // [2]
        rx_empty,     // [1]
        tx_full       // [0]
    };

    // Combinational readback for command decode
    wire [7:0]  cmd_next = {shift_in[6:0], mosi_sync[1]};
    wire [15:0] wr_next  = {shift_in[14:0], mosi_sync[1]};

    reg [15:0] rd_mux;
    always @(*) begin
        rd_mux = 16'd0;
        case (cmd_next[6:5])
            2'b00: rd_mux = imem[cmd_next[PC_W-1:0]];
            2'b01: begin
                case (cmd_next[4:0])
                    5'd0:    rd_mux = rx_rd_data;
                    5'd1:    rd_mux = status_word;
                    default: rd_mux = 16'd0;
                endcase
            end
            2'b10: begin
                case (cmd_next[4:0])
                    5'd0:  rd_mux = {3'b000, sm_pc, 7'b0000000, sm_en};
                    5'd1:  rd_mux = div_int;
                    5'd2:  rd_mux = {8'd0, div_frac};
                    5'd3:  rd_mux = {jmp_pin, set_base, out_base, in_base};
                    5'd4:  rd_mux = {2'b00, out_shiftdir, in_shiftdir, autopull, autopush, pull_thresh, push_thresh};
                    5'd5:  rd_mux = {3'b000, wrap_bottom, wrap_top, set_count};
                    5'd7:  rd_mux = {5'd0, sm_en, sm_stalled, sm_delay_cnt, sm_pc};
                    5'd8:  rd_mux = reg_x;
                    5'd9:  rd_mux = reg_y;
                    5'd10: rd_mux = reg_isr;
                    5'd11: rd_mux = reg_osr;
                    5'd12: rd_mux = {tx_count, rx_count, osr_cnt, isr_cnt};
                    default: rd_mux = 16'd0;
                endcase
            end
            default: rd_mux = 16'd0;
        endcase
    end

    // Mux uo_out[7] for MISO only while ui_in[7] (host_en) is asserted
    assign uo_out = {host_en_raw ? miso_out : pio_uo_out[7], pio_uo_out[6:0]};

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            en_sync         <= 2'b00;
            sck_sync        <= 2'b00;
            mosi_sync       <= 2'b00;
            en_prev         <= 1'b0;
            sck_prev        <= 1'b0;
            ui_in_latched   <= 8'd0;

            bit_cnt         <= 5'd0;
            shift_in        <= 16'd0;
            cmd_reg         <= 8'd0;
            miso_shift      <= 16'd0;
            miso_out        <= 1'b0;

            sm_en           <= 1'b0;
            div_int         <= 16'd1;
            div_frac        <= 8'd0;
            in_base         <= 4'd0;
            out_base        <= 4'd0;
            set_base        <= 4'd0;
            jmp_pin         <= 4'd0;
            push_thresh     <= 5'd16;
            pull_thresh     <= 5'd16;
            autopush        <= 1'b1;
            autopull        <= 1'b1;
            in_shiftdir     <= 1'b1;
            out_shiftdir    <= 1'b1;
            set_count       <= 3'd5;
            wrap_top        <= WRAP_TOP_RST;
            wrap_bottom     <= {PC_W{1'b0}};

            sm_restart      <= 1'b0;
            fifo_clr        <= 1'b0;
            force_exec      <= 1'b0;
            exec_instr      <= 16'd0;
            host_tx_wr_en   <= 1'b0;
            host_tx_wr_data <= 16'd0;
            host_rx_rd_en   <= 1'b0;

            for (i = 0; i < IMEM_DEPTH; i = i + 1) begin
                imem[i] <= 16'd0;
            end
        end else begin
            // Clear 1-cycle strobes
            sm_restart    <= 1'b0;
            fifo_clr      <= 1'b0;
            force_exec    <= 1'b0;
            host_tx_wr_en <= 1'b0;
            host_rx_rd_en <= 1'b0;

            // Synchronize host SPI inputs
            en_sync   <= {en_sync[0], ui_in[7]};
            sck_sync  <= {sck_sync[0], ui_in[6]};
            mosi_sync <= {mosi_sync[0], ui_in[5]};
            en_prev   <= en_sync[1];
            sck_prev  <= sck_sync[1];

            // Latch dedicated inputs while in RUN mode
            if (!host_en_act && !host_en_raw) begin
                ui_in_latched <= {1'b0, ui_in[6:0]};
            end

            // SPI frame handling
            if (!host_en_act) begin
                bit_cnt <= 5'd0;
            end else if (en_rise) begin
                bit_cnt    <= 5'd0;
                miso_out   <= status_byte[7];
                miso_shift <= {status_byte[6:0], 9'd0};
            end else begin
                if (sck_fall) begin
                    miso_out   <= miso_shift[15];
                    miso_shift <= {miso_shift[14:0], 1'b0};
                end

                if (sck_rise) begin
                    shift_in <= {shift_in[14:0], mosi_sync[1]};

                    if (bit_cnt == 5'd7) begin
                        cmd_reg    <= cmd_next;
                        miso_shift <= rd_mux;
                        // Pop RX FIFO on read command byte completion
                        if (!cmd_next[7] && (cmd_next[6:5] == 2'b01) && (cmd_next[4:0] == 5'd0)) begin
                            host_rx_rd_en <= 1'b1;
                        end
                    end

                    if (bit_cnt == 5'd23) begin
                        bit_cnt <= 5'd0;
                        if (cmd_reg[7]) begin
                            case (cmd_reg[6:5])
                                2'b00: imem[cmd_reg[PC_W-1:0]] <= wr_next;
                                2'b01: begin
                                    if (cmd_reg[4:0] == 5'd0) begin
                                        host_tx_wr_en   <= 1'b1;
                                        host_tx_wr_data <= wr_next;
                                    end
                                end
                                2'b10: begin
                                    case (cmd_reg[4:0])
                                        5'd0: begin
                                            sm_en      <= wr_next[0];
                                            sm_restart <= wr_next[1];
                                            fifo_clr   <= wr_next[2];
                                        end
                                        5'd1: div_int  <= wr_next;
                                        5'd2: div_frac <= wr_next[7:0];
                                        5'd3: begin
                                            in_base  <= wr_next[3:0];
                                            out_base <= wr_next[7:4];
                                            set_base <= wr_next[11:8];
                                            jmp_pin  <= wr_next[15:12];
                                        end
                                        5'd4: begin
                                            push_thresh  <= wr_next[4:0];
                                            pull_thresh  <= wr_next[9:5];
                                            autopush     <= wr_next[10];
                                            autopull     <= wr_next[11];
                                            in_shiftdir  <= wr_next[12];
                                            out_shiftdir <= wr_next[13];
                                        end
                                        5'd5: begin
                                            set_count   <= wr_next[2:0];
                                            wrap_top    <= wr_next[PC_W+2:3];
                                            wrap_bottom <= wr_next[PC_W+7:8];
                                        end
                                        5'd6: begin
                                            force_exec <= 1'b1;
                                            exec_instr <= wr_next;
                                        end
                                        default: ;
                                    endcase
                                end
                                default: ;
                            endcase
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
