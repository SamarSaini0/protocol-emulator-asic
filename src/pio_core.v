// =============================================================================
// pio_core.v
// Minimal 16-bit RP2040 PIO-inspired state machine core.
//
// Instruction encoding [15:0]:
//   [15:13] opcode
//   [12:9]  delay[3:0]   (0..15 extra cycles after execution)
//   [8:0]   operands:
//     JMP  (3'b000): {cond[2:0], rsv, addr[4:0]}
//     WAIT (3'b001): {pol, pin[3:0], 4'b0000}
//     IN   (3'b010): {src[2:0], rsv, bit_count[4:0]}
//     OUT  (3'b011): {dst[2:0], rsv, bit_count[4:0]}
//     SET  (3'b100): {dst[2:0], rsv, value[4:0]}
//     MOV  (3'b101): {dst[2:0], op[1:0], src[2:0], rsv}
//     RSV  (3'b110, 3'b111): NOP
// =============================================================================
`default_nettype none

module pio_core #(
    parameter IMEM_DEPTH = 32,
    parameter PC_W       = 5
) (
    input  wire            clk,
    input  wire            rst_n,

    // Run control
    input  wire            sm_en,
    input  wire            sm_ce,
    input  wire            restart,

    // Force-execute a single instruction (bypasses sm_en/sm_ce/delay)
    input  wire            force_exec,
    input  wire [15:0]     exec_instr,

    // Instruction memory read port
    output wire [PC_W-1:0] imem_addr,
    input  wire [15:0]     imem_rdata,

    // Pin configuration
    input  wire [3:0]      in_base,
    input  wire [3:0]      out_base,
    input  wire [3:0]      set_base,
    input  wire [3:0]      jmp_pin,
    input  wire [2:0]      set_count,

    // Shift & wrap configuration
    input  wire [4:0]      push_thresh,
    input  wire [4:0]      pull_thresh,
    input  wire            autopush,
    input  wire            autopull,
    input  wire            in_shiftdir,   // 0=left (MSB-first), 1=right (LSB-first)
    input  wire            out_shiftdir,  // 0=left (MSB-first), 1=right (LSB-first)
    input  wire [PC_W-1:0] wrap_top,
    input  wire [PC_W-1:0] wrap_bottom,

    // TX FIFO interface (FWFT)
    output reg             tx_rd_en,
    input  wire [15:0]     tx_rd_data,
    input  wire            tx_empty,
    input  wire            tx_full,

    // RX FIFO interface
    output reg             rx_wr_en,
    output reg  [15:0]     rx_wr_data,
    input  wire            rx_empty,
    input  wire            rx_full,

    // Pin interfaces
    input  wire [15:0]     in_pins,       // {uio_in[7:0], ui_in[7:0]}
    output reg  [7:0]      uo_out,
    output reg  [7:0]      uio_out,
    output reg  [7:0]      uio_oe,

    // Status / debug outputs
    output reg  [PC_W-1:0] pc,
    output reg  [3:0]      delay_cnt,
    output reg             stalled,
    output reg  [15:0]     reg_x,
    output reg  [15:0]     reg_y,
    output reg  [15:0]     reg_isr,
    output reg  [15:0]     reg_osr,
    output reg  [4:0]      isr_cnt,
    output reg  [4:0]      osr_cnt
);
    // Opcodes
    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_SET  = 3'b100;
    localparam [2:0] OP_MOV  = 3'b101;

    // JMP conditions
    localparam [2:0] JMP_ALWAYS = 3'b000;
    localparam [2:0] JMP_NOT_X  = 3'b001;
    localparam [2:0] JMP_X_DEC  = 3'b010;
    localparam [2:0] JMP_NOT_Y  = 3'b011;
    localparam [2:0] JMP_Y_DEC  = 3'b100;
    localparam [2:0] JMP_X_NE_Y = 3'b101;
    localparam [2:0] JMP_PIN_HI = 3'b110;
    localparam [2:0] JMP_PIN_LO = 3'b111;

    // Shared src/dst encodings
    localparam [2:0] SRC_PINS   = 3'b000;
    localparam [2:0] SRC_X      = 3'b001;
    localparam [2:0] SRC_Y      = 3'b010;
    localparam [2:0] SRC_NULL   = 3'b011;
    localparam [2:0] SRC_ISR    = 3'b100; // IN: ISR; MOV: STATUS
    localparam [2:0] SRC_OSR    = 3'b101; // IN: OSR; MOV: UIO_OE
    localparam [2:0] SRC_UIO_IN = 3'b110; // IN: UIO_IN; MOV: ISR
    localparam [2:0] SRC_UI_IN  = 3'b111; // IN: UI_IN; MOV: OSR

    localparam [2:0] DST_PINS    = 3'b000;
    localparam [2:0] DST_X       = 3'b001;
    localparam [2:0] DST_Y       = 3'b010;
    localparam [2:0] DST_NULL    = 3'b011; // SET: UIO_OUT; MOV: UIO_OUT
    localparam [2:0] DST_PINDIRS = 3'b100; // uio_oe
    localparam [2:0] DST_PC      = 3'b101;
    localparam [2:0] DST_ISR     = 3'b110;
    localparam [2:0] DST_UIO_OUT = 3'b111; // OUT: UIO_OUT; MOV: OSR

    // MOV operations
    localparam [1:0] MOV_NONE = 2'b00;
    localparam [1:0] MOV_INV  = 2'b01;
    localparam [1:0] MOV_REV  = 2'b10;

    function [15:0] bit_rev16;
        input [15:0] v;
        integer k;
        begin
            for (k = 0; k < 16; k = k + 1) begin
                bit_rev16[k] = v[15 - k];
            end
        end
    endfunction

    function [15:0] calc_mask16;
        input [4:0] n;
        begin
            if (n >= 5'd16) begin
                calc_mask16 = 16'hFFFF;
            end else begin
                calc_mask16 = (16'd1 << n) - 16'd1;
            end
        end
    endfunction

    assign imem_addr = pc;

    // Active instruction selection
    wire        exec_now   = force_exec || (sm_en && sm_ce && (delay_cnt == 4'd0));
    wire        delay_tick = !force_exec && sm_en && sm_ce && (delay_cnt != 4'd0);
    wire [15:0] instr      = force_exec ? exec_instr : imem_rdata;

    wire [2:0] opcode    = instr[15:13];
    wire [3:0] delay_fld = instr[12:9];
    wire [2:0] op_sub    = instr[8:6];
    wire       wait_pol  = instr[8];
    wire [3:0] wait_pin  = instr[7:4];
    wire [4:0] imm5      = instr[4:0];
    wire [1:0] mov_op    = instr[5:4];
    wire [2:0] mov_src   = instr[3:1];

    wire [4:0] eff_bit_cnt     = (imm5 == 5'd0 || imm5 > 5'd16) ? 5'd16 : imm5;
    wire [4:0] eff_push_thresh = (push_thresh == 5'd0 || push_thresh > 5'd16) ? 5'd16 : push_thresh;
    wire [4:0] eff_pull_thresh = (pull_thresh == 5'd0 || pull_thresh > 5'd16) ? 5'd16 : pull_thresh;
    wire [4:0] eff_set_count   = (set_count == 3'd0 || set_count > 3'd5) ? 5'd5 : {2'b00, set_count};

    // Rotated input pins (in_base selects bit 0)
    wire [31:0] in_pins_shifted = {in_pins, in_pins} >> in_base;
    wire [15:0] in_pins_rot     = in_pins_shifted[15:0];

    // Next wrapped PC
    wire [PC_W-1:0] wrap_next_pc = (pc == wrap_top) ? wrap_bottom : (pc + {{(PC_W-1){1'b0}}, 1'b1});

    // Current combined 16-bit output bus
    wire [15:0] out_pins16 = {uio_out, uo_out};

    // Precomputed masks/rotations for combinational datapath
    wire [15:0] bit_mask16 = calc_mask16(eff_bit_cnt);
    wire [15:0] set_mask16 = calc_mask16(eff_set_count);

    // 16-bit barrel rotate helpers (OUT/SET to PINS)
    wire [31:0] out_m32     = {16'b0, bit_mask16} << out_base;
    wire [15:0] out_rmask16 = out_m32[15:0] | out_m32[31:16];
    wire [31:0] set_m32     = {16'b0, set_mask16} << set_base;
    wire [15:0] set_rmask16 = set_m32[15:0] | set_m32[31:16];

    // 8-bit barrel rotate helpers (OUT/SET to UIO_OUT/UIO_OE)
    wire [15:0] out_m16_8   = {8'b0, bit_mask16[7:0]} << out_base[2:0];
    wire [7:0]  out_rmask8  = out_m16_8[7:0] | out_m16_8[15:8];
    wire [15:0] set_m16_8   = {8'b0, set_mask16[7:0]} << set_base[2:0];
    wire [7:0]  set_rmask8  = set_m16_8[7:0] | set_m16_8[15:8];

    // Combinational next-state computation for execute cycle
    reg        next_stalled;
    reg [PC_W-1:0] next_pc;
    reg [3:0]  next_delay;
    reg [15:0] next_x;
    reg [15:0] next_y;
    reg [15:0] next_isr;
    reg [15:0] next_osr;
    reg [4:0]  next_isr_cnt;
    reg [4:0]  next_osr_cnt;
    reg [7:0]  next_uo_out;
    reg [7:0]  next_uio_out;
    reg [7:0]  next_uio_oe;

    // Temporaries
    reg        jmp_take;
    reg [15:0] in_src_val;
    reg [15:0] in_sample;
    reg [15:0] shifted_isr;
    reg [5:0]  new_isr_cnt;
    reg        need_pull;
    reg [15:0] cur_osr;
    reg [4:0]  cur_osr_cnt;
    reg [15:0] out_val;
    reg [15:0] shifted_osr;
    reg [5:0]  new_osr_cnt;
    reg [31:0] tmp_v32;
    reg [15:0] tmp_rv16;
    reg [15:0] tmp_bus16;
    reg [15:0] tmp_v16_8;
    reg [7:0]  tmp_rv8;
    reg [15:0] mov_src_val;
    reg [15:0] mov_res;

    always @(*) begin
        // Defaults: hold state
        next_stalled = 1'b0;
        next_pc      = pc;
        next_delay   = delay_cnt;
        next_x       = reg_x;
        next_y       = reg_y;
        next_isr     = reg_isr;
        next_osr     = reg_osr;
        next_isr_cnt = isr_cnt;
        next_osr_cnt = osr_cnt;
        next_uo_out  = uo_out;
        next_uio_out = uio_out;
        next_uio_oe  = uio_oe;
        tx_rd_en     = 1'b0;
        rx_wr_en     = 1'b0;
        rx_wr_data   = 16'd0;

        jmp_take    = 1'b0;
        in_src_val  = 16'd0;
        in_sample   = 16'd0;
        shifted_isr = 16'd0;
        new_isr_cnt = 6'd0;
        need_pull   = 1'b0;
        cur_osr     = reg_osr;
        cur_osr_cnt = osr_cnt;
        out_val     = 16'd0;
        shifted_osr = 16'd0;
        new_osr_cnt = 6'd0;
        tmp_v32     = 32'd0;
        tmp_rv16    = 16'd0;
        tmp_bus16   = out_pins16;
        tmp_v16_8   = 16'd0;
        tmp_rv8     = 8'd0;
        mov_src_val = 16'd0;
        mov_res     = 16'd0;

        if (delay_tick) begin
            next_delay = delay_cnt - 4'd1;
        end else if (exec_now) begin
            case (opcode)
                // -------------------------------------------------------------
                // JMP (cond, addr)
                // -------------------------------------------------------------
                OP_JMP: begin
                    case (op_sub)
                        JMP_ALWAYS: jmp_take = 1'b1;
                        JMP_NOT_X:  jmp_take = (reg_x == 16'd0);
                        JMP_X_DEC: begin
                            if (reg_x != 16'd0) begin
                                jmp_take = 1'b1;
                                next_x   = reg_x - 16'd1;
                            end
                        end
                        JMP_NOT_Y:  jmp_take = (reg_y == 16'd0);
                        JMP_Y_DEC: begin
                            if (reg_y != 16'd0) begin
                                jmp_take = 1'b1;
                                next_y   = reg_y - 16'd1;
                            end
                        end
                        JMP_X_NE_Y: jmp_take = (reg_x != reg_y);
                        JMP_PIN_HI: jmp_take = (in_pins[jmp_pin] == 1'b1);
                        JMP_PIN_LO: jmp_take = (in_pins[jmp_pin] == 1'b0);
                        default:    jmp_take = 1'b0;
                    endcase

                    if (jmp_take) begin
                        next_pc = imm5[PC_W-1:0];
                    end else if (!force_exec) begin
                        next_pc = wrap_next_pc;
                    end
                    if (!force_exec) begin
                        next_delay = delay_fld;
                    end
                end

                // -------------------------------------------------------------
                // WAIT (pol, pin)
                // -------------------------------------------------------------
                OP_WAIT: begin
                    if (in_pins[wait_pin] != wait_pol) begin
                        next_stalled = 1'b1;
                    end else begin
                        if (!force_exec) begin
                            next_pc    = wrap_next_pc;
                            next_delay = delay_fld;
                        end
                    end
                end

                // -------------------------------------------------------------
                // IN (src, bit_count) with auto-push
                // -------------------------------------------------------------
                OP_IN: begin
                    case (op_sub)
                        SRC_PINS:   in_src_val = in_pins_rot;
                        SRC_X:      in_src_val = reg_x;
                        SRC_Y:      in_src_val = reg_y;
                        SRC_NULL:   in_src_val = 16'd0;
                        SRC_ISR:    in_src_val = reg_isr;
                        SRC_OSR:    in_src_val = reg_osr;
                        SRC_UIO_IN: in_src_val = {8'd0, in_pins[15:8]};
                        SRC_UI_IN:  in_src_val = {8'd0, in_pins[7:0]};
                        default:    in_src_val = 16'd0;
                    endcase

                    in_sample = in_src_val & bit_mask16;
                    if (eff_bit_cnt >= 5'd16) begin
                        shifted_isr = in_sample;
                    end else if (in_shiftdir) begin
                        // Shift right (LSB-first)
                        shifted_isr = (reg_isr >> eff_bit_cnt) | (in_sample << (5'd16 - eff_bit_cnt));
                    end else begin
                        // Shift left (MSB-first)
                        shifted_isr = (reg_isr << eff_bit_cnt) | in_sample;
                    end

                    new_isr_cnt = {1'b0, isr_cnt} + {1'b0, eff_bit_cnt};
                    if (autopush && (new_isr_cnt >= {1'b0, eff_push_thresh})) begin
                        if (rx_full) begin
                            next_stalled = 1'b1;
                        end else begin
                            rx_wr_en     = 1'b1;
                            rx_wr_data   = shifted_isr;
                            next_isr     = 16'd0;
                            next_isr_cnt = 5'd0;
                            if (!force_exec) begin
                                next_pc    = wrap_next_pc;
                                next_delay = delay_fld;
                            end
                        end
                    end else begin
                        next_isr     = shifted_isr;
                        next_isr_cnt = (new_isr_cnt > 6'd16) ? 5'd16 : new_isr_cnt[4:0];
                        if (!force_exec) begin
                            next_pc    = wrap_next_pc;
                            next_delay = delay_fld;
                        end
                    end
                end

                // -------------------------------------------------------------
                // OUT (dst, bit_count) with auto-pull
                // -------------------------------------------------------------
                OP_OUT: begin
                    need_pull = autopull && (osr_cnt >= eff_pull_thresh);
                    if (need_pull && tx_empty) begin
                        next_stalled = 1'b1;
                    end else begin
                        if (need_pull) begin
                            tx_rd_en    = 1'b1;
                            cur_osr     = tx_rd_data;
                            cur_osr_cnt = 5'd0;
                        end else begin
                            cur_osr     = reg_osr;
                            cur_osr_cnt = osr_cnt;
                        end

                        if (eff_bit_cnt >= 5'd16) begin
                            out_val     = cur_osr;
                            shifted_osr = 16'd0;
                        end else if (out_shiftdir) begin
                            // Shift right (LSB-first)
                            out_val     = cur_osr & bit_mask16;
                            shifted_osr = cur_osr >> eff_bit_cnt;
                        end else begin
                            // Shift left (MSB-first)
                            out_val     = (cur_osr >> (5'd16 - eff_bit_cnt)) & bit_mask16;
                            shifted_osr = cur_osr << eff_bit_cnt;
                        end

                        new_osr_cnt  = {1'b0, cur_osr_cnt} + {1'b0, eff_bit_cnt};
                        next_osr     = shifted_osr;
                        next_osr_cnt = (new_osr_cnt > 6'd16) ? 5'd16 : new_osr_cnt[4:0];

                        case (op_sub)
                            DST_PINS: begin
                                tmp_v32      = {16'b0, out_val} << out_base;
                                tmp_rv16     = tmp_v32[15:0] | tmp_v32[31:16];
                                tmp_bus16    = (out_pins16 & ~out_rmask16) | (tmp_rv16 & out_rmask16);
                                next_uo_out  = tmp_bus16[7:0];
                                next_uio_out = tmp_bus16[15:8];
                            end
                            DST_X:    next_x = out_val;
                            DST_Y:    next_y = out_val;
                            DST_NULL: ; // discard
                            DST_PINDIRS: begin
                                tmp_v16_8   = {8'b0, out_val[7:0]} << out_base[2:0];
                                tmp_rv8     = tmp_v16_8[7:0] | tmp_v16_8[15:8];
                                next_uio_oe = (uio_oe & ~out_rmask8) | (tmp_rv8 & out_rmask8);
                            end
                            DST_PC:   next_pc = out_val[PC_W-1:0];
                            DST_ISR: begin
                                next_isr     = out_val;
                                next_isr_cnt = eff_bit_cnt;
                            end
                            DST_UIO_OUT: begin
                                tmp_v16_8    = {8'b0, out_val[7:0]} << out_base[2:0];
                                tmp_rv8      = tmp_v16_8[7:0] | tmp_v16_8[15:8];
                                next_uio_out = (uio_out & ~out_rmask8) | (tmp_rv8 & out_rmask8);
                            end
                            default: ;
                        endcase

                        if (!force_exec && (op_sub != DST_PC)) begin
                            next_pc = wrap_next_pc;
                        end
                        if (!force_exec) begin
                            next_delay = delay_fld;
                        end
                    end
                end

                // -------------------------------------------------------------
                // SET (dst, imm5)
                // -------------------------------------------------------------
                OP_SET: begin
                    case (op_sub)
                        DST_PINS: begin
                            tmp_v32      = {16'b0, {11'b0, imm5} & set_mask16} << set_base;
                            tmp_rv16     = tmp_v32[15:0] | tmp_v32[31:16];
                            tmp_bus16    = (out_pins16 & ~set_rmask16) | (tmp_rv16 & set_rmask16);
                            next_uo_out  = tmp_bus16[7:0];
                            next_uio_out = tmp_bus16[15:8];
                        end
                        DST_X: next_x = {11'd0, imm5};
                        DST_Y: next_y = {11'd0, imm5};
                        DST_NULL: begin // SET UIO_OUT
                            tmp_v16_8    = {8'b0, {3'b0, imm5} & set_mask16[7:0]} << set_base[2:0];
                            tmp_rv8      = tmp_v16_8[7:0] | tmp_v16_8[15:8];
                            next_uio_out = (uio_out & ~set_rmask8) | (tmp_rv8 & set_rmask8);
                        end
                        DST_PINDIRS: begin
                            tmp_v16_8   = {8'b0, {3'b0, imm5} & set_mask16[7:0]} << set_base[2:0];
                            tmp_rv8     = tmp_v16_8[7:0] | tmp_v16_8[15:8];
                            next_uio_oe = (uio_oe & ~set_rmask8) | (tmp_rv8 & set_rmask8);
                        end
                        default: ;
                    endcase

                    if (!force_exec) begin
                        next_pc    = wrap_next_pc;
                        next_delay = delay_fld;
                    end
                end

                // -------------------------------------------------------------
                // MOV (dst, op, src)
                // -------------------------------------------------------------
                OP_MOV: begin
                    case (mov_src)
                        3'b000:  mov_src_val = in_pins_rot;
                        3'b001:  mov_src_val = reg_x;
                        3'b010:  mov_src_val = reg_y;
                        3'b011:  mov_src_val = 16'd0;
                        3'b100:  mov_src_val = {12'd0, rx_full, rx_empty, tx_full, tx_empty};
                        3'b101:  mov_src_val = {8'd0, uio_oe};
                        3'b110:  mov_src_val = reg_isr;
                        3'b111:  mov_src_val = reg_osr;
                        default: mov_src_val = 16'd0;
                    endcase

                    case (mov_op)
                        MOV_NONE: mov_res = mov_src_val;
                        MOV_INV:  mov_res = ~mov_src_val;
                        MOV_REV:  mov_res = bit_rev16(mov_src_val);
                        default:  mov_res = mov_src_val;
                    endcase

                    case (op_sub)
                        3'b000: begin // PINS (bank selected by out_base[3])
                            if (out_base[3]) begin
                                next_uio_out = mov_res[7:0];
                            end else begin
                                next_uo_out  = mov_res[7:0];
                            end
                        end
                        3'b001: next_x       = mov_res;
                        3'b010: next_y       = mov_res;
                        3'b011: next_uio_out = mov_res[7:0];
                        3'b100: next_uio_oe  = mov_res[7:0];
                        3'b101: next_pc      = mov_res[PC_W-1:0];
                        3'b110: begin
                            next_isr     = mov_res;
                            next_isr_cnt = 5'd0;
                        end
                        3'b111: begin
                            next_osr     = mov_res;
                            next_osr_cnt = 5'd0;
                        end
                        default: ;
                    endcase

                    if (!force_exec && (op_sub != 3'b101)) begin
                        next_pc = wrap_next_pc;
                    end
                    if (!force_exec) begin
                        next_delay = delay_fld;
                    end
                end

                // -------------------------------------------------------------
                // Reserved opcodes (NOP)
                // -------------------------------------------------------------
                default: begin
                    if (!force_exec) begin
                        next_pc    = wrap_next_pc;
                        next_delay = delay_fld;
                    end
                end
            endcase
        end
    end

    always @(posedge clk) begin
        if (!rst_n || restart) begin
            pc        <= {PC_W{1'b0}};
            delay_cnt <= 4'd0;
            stalled   <= 1'b0;
            reg_x     <= 16'd0;
            reg_y     <= 16'd0;
            reg_isr   <= 16'd0;
            reg_osr   <= 16'd0;
            isr_cnt   <= 5'd0;
            osr_cnt   <= 5'd16; // OSR starts empty
            if (!rst_n) begin
                uo_out  <= 8'd0;
                uio_out <= 8'd0;
                uio_oe  <= 8'd0;
            end
        end else if (force_exec || (sm_en && sm_ce)) begin
            pc        <= next_pc;
            delay_cnt <= next_delay;
            stalled   <= next_stalled;
            reg_x     <= next_x;
            reg_y     <= next_y;
            reg_isr   <= next_isr;
            reg_osr   <= next_osr;
            isr_cnt   <= next_isr_cnt;
            osr_cnt   <= next_osr_cnt;
            uo_out    <= next_uo_out;
            uio_out   <= next_uio_out;
            uio_oe    <= next_uio_oe;
        end
    end

endmodule

`default_nettype wire
