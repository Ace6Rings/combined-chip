/*
 * Copyright (c) 2026 Johnny Chen
 * SPDX-License-Identifier: Apache-2.0
 */


`default_nettype none
`include "defines.vh"

module CPU32_Core(
    input wire clk,
    input wire rst_n,
    input wire en,

    output reg mem_req, // to request a read or write
    output reg mem_wq, // 1 for write and 0 to read
    output reg [WORD_WIDTH-1:0] mem_addr, // the target address

    output reg [WORD_WIDTH-1:0] mem_wdata, //data to write
    input wire [WORD_WIDTH-1:0] mem_rdata, //data to read

    input wire mem_ready, // asserted when memory operation is done

    //IO out and debug
    output reg halt, //high when halted
    output reg out_sig, // pulse when io out
    output reg [WORD_WIDTH-1:0] out_data, //32 bit, might just decide to use lower 16 bits
    input wire [7:0] in_data, //input pins
    output reg [WORD_WIDTH-1:0] pc
);

integer k;

//state machine for cpu, mostly memory waiting slop
localparam [2:0]
    STATE_FETCH_REQ = 3'd0, //fetch operations
    STATE_FETCH_WAIT = 3'd1,
    STATE_EXEC = 3'd2,
    STATE_MEM_WAIT = 3'd3,
    STATE_HALT = 3'd4,
    STATE_MUL = 3'd5,
    STATE_DIV = 3'd6,
    STATE_DIV_NEG = 3'd7;

reg [2:0] state;

//bit index counter for multiply and divide (reuses mem_addr and mem_wdata)
reg [4:0] mul_cnt;
reg div_neg; // 1 if signed DIV/MOD result needs negation

reg [WORD_WIDTH-1:0] instr; // instruction finally

//Decoding the instruction
wire [5:0] opcode = instr[OPCODE_MSB:OPCODE_LSB]; //opcode mentioned

wire [4:0] ra = instr[RA_MSB:RA_LSB];
wire [4:0] rb = instr[RB_MSB:RB_LSB];
wire [4:0] rc = instr[RC_MSB:RC_LSB];

wire [15:0] imm16 = instr[IMM_MSB:IMM_LSB]; //for instructions like ADDI
wire [25:0] addr26 = instr[ADDR_MSB:ADDR_LSB]; // jump instructions and memory

wire [WORD_WIDTH-1:0] imm_sext = {{16{imm16[15]}}, imm16};
wire [WORD_WIDTH-1:0] imm_zext = {16'h0000, imm16}; // zero extended imemdiate
wire [WORD_WIDTH-1:0] jump_target = {6'd0, addr26};

//shared opcode group decode
wire op_add_imm = (opcode == OP_ADDI || opcode == OP_LW || opcode == OP_SW);
wire op_sub_imm = (opcode == OP_SLTI || opcode == OP_SLTIU);
wire op_imm_bit = (opcode == OP_OR_IMM || opcode == OP_XOR_IMM || opcode == OP_AND_IMM);
wire op_imm_shift = (opcode == OP_SHLI || opcode == OP_SHRI || opcode == OP_SRAI);
wire op_is_shl = (opcode == OP_SHL || opcode == OP_SHLI);
wire op_is_sra = (opcode == OP_SRA || opcode == OP_SRAI);
wire op_is_branch = (opcode == OP_BEQ || opcode == OP_BNE || opcode == OP_BLT ||
                     opcode == OP_BGE || opcode == OP_BLTU || opcode == OP_BGEU);
wire op_sp_dec = (opcode == OP_PUSH || opcode == OP_CALL || opcode == OP_CALL_PTR);
wire op_sp_inc = (opcode == OP_POP || opcode == OP_RET);
wire op_sp_access = (op_sp_dec || op_sp_inc);
wire op_needs_sub = (opcode == OP_SUB || opcode == OP_SLT || opcode == OP_SLTU ||
                     op_sub_imm || op_is_branch);
wire op_is_div_signed = (opcode == OP_DIV || opcode == OP_MOD);
wire op_is_mod = (opcode == OP_MOD || opcode == OP_MODU);
wire op_is_div = (op_is_div_signed || opcode == OP_DIVU || opcode == OP_MODU);

// Single-read, single-write register file (r0 hardwired 0, only REG_SP resets)
wire [REG_SIZE*WORD_WIDTH-1:0] rf_flat;
assign rf_flat[WORD_WIDTH-1:0] = {WORD_WIDTH{1'b0}};

reg rf_we;
reg [4:0] rf_waddr;
reg [WORD_WIDTH-1:0] rf_wdata;

genvar g;
generate
    for (g = 1; g < REG_SIZE; g = g + 1) begin : gen_regs
        reg [WORD_WIDTH-1:0] reg_q;
        assign rf_flat[g*WORD_WIDTH +: WORD_WIDTH] = reg_q;

        if (g == REG_SP) begin : gen_sp
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    reg_q <= SP_START;
                end else if (rf_we && (rf_waddr == g[4:0])) begin
                    reg_q <= rf_wdata;
                end
            end
        end else begin : gen_gp
            //GP regs have no async reset to save reset-tree routing and FF area
            always @(posedge clk) begin
                if (rf_we && (rf_waddr == g[4:0])) begin
                    reg_q <= rf_wdata;
                end
            end
        end
    end
endgenerate

// Single register read port (Rb is pre-latched into mem_wdata in STATE_FETCH_WAIT)
reg [4:0] reg_raddr;
always @(*) begin
    case (state)
        STATE_FETCH_WAIT: reg_raddr = mem_rdata[RB_MSB:RB_LSB];
        STATE_MUL: reg_raddr = rb; // keeps mul_a available from regs[rb]
        STATE_DIV: reg_raddr = rc; // keeps divisor available from regs[rc]
        STATE_MEM_WAIT: reg_raddr = rb; // needed for OP_CALL_PTR target
        STATE_EXEC: begin
            if (opcode == OP_SW) begin
                reg_raddr = ra; // Read Ra on port during OP_SW
            end else if (op_sp_access) begin
                reg_raddr = REG_SP[4:0];
            end else begin
                reg_raddr = rc;
            end
        end
        default: reg_raddr = rc;
    endcase
end

wire [WORD_WIDTH-1:0] reg_rdata = ({27'd0, reg_raddr} < REG_SIZE)
    ? rf_flat[({27'd0, reg_raddr} * WORD_WIDTH) +: WORD_WIDTH]
    : {WORD_WIDTH{1'b0}};


// Unified bidirectional barrel shifter (shared by SHL/SHR/SRA in EXEC and a<<mul_cnt in MUL)
wire shift_left_en = (state == STATE_MUL) ? 1'b1 : op_is_shl;
wire shift_sra_en = (state == STATE_MUL) ? 1'b0 : op_is_sra;
wire [WORD_WIDTH-1:0] shift_src = (state == STATE_MUL) ? reg_rdata : mem_wdata;
wire [4:0] shift_amt = (state == STATE_MUL) ? mul_cnt : (op_imm_shift ? imm16[4:0] : reg_rdata[4:0]);

reg [WORD_WIDTH-1:0] shift_in;
always @(*) begin
    for (k = 0; k < WORD_WIDTH; k = k + 1) begin
        shift_in[k] = shift_left_en ? shift_src[WORD_WIDTH-1-k] : shift_src[k];
    end
end

wire shift_fill = shift_sra_en ? shift_src[WORD_WIDTH-1] : 1'b0;
wire signed [WORD_WIDTH:0] shift_raw = $signed({shift_fill, shift_in}) >>> shift_amt;

reg [WORD_WIDTH-1:0] shift_res;
always @(*) begin
    for (k = 0; k < WORD_WIDTH; k = k + 1) begin
        shift_res[k] = shift_left_en ? shift_raw[WORD_WIDTH-1-k] : shift_raw[k];
    end
end


// Unified 33-bit ALU adder/subtractor (shared by ALU, PC+1, SP+/-1, MUL, and DIV)
wire [WORD_WIDTH-1:0] div_rem_shifted = {mem_addr[WORD_WIDTH-2:0], mem_wdata[WORD_WIDTH-1]};

reg [WORD_WIDTH-1:0] add_op1;
reg [WORD_WIDTH-1:0] add_op2;
reg add_sub;

always @(*) begin
    add_op1 = mem_wdata;
    add_op2 = reg_rdata;
    add_sub = 1'b0;

    case (state)
        STATE_FETCH_WAIT: begin
            add_op1 = {16'd0, pc};
            add_op2 = 32'd1;
            add_sub = 1'b0;
        end

        STATE_MUL: begin
            add_op1 = mem_addr; // mul_acc
            add_op2 = mem_wdata[0] ? shift_res : 32'd0; // mul_b[0] ? (mul_a << mul_cnt) : 0
            add_sub = 1'b0;
        end

        STATE_DIV: begin
            add_op1 = div_rem_shifted;
            add_op2 = reg_rdata; // divisor Rc
            add_sub = ~(op_is_div_signed && reg_rdata[WORD_WIDTH-1]); // if signed Rc < 0, rem + Rc == rem - |Rc|
        end

        STATE_DIV_NEG: begin
            add_op1 = 32'd0;
            add_op2 = op_is_mod ? mem_addr : mem_wdata;
            add_sub = 1'b1; // 0 - result
        end

        STATE_EXEC: begin
            if (op_sp_access) begin
                add_op1 = reg_rdata; // SP
                add_op2 = 32'd1;
                add_sub = op_sp_dec;
            end else if (op_is_div) begin
                add_op1 = 32'd0;
                add_op2 = mem_wdata; // Rb
                add_sub = (op_is_div_signed && mem_wdata[WORD_WIDTH-1]); // |Rb| if signed & negative
            end else begin
                add_op1 = mem_wdata; // Rb
                if (opcode == OP_MOV) begin
                    add_op2 = 32'd0;
                    add_sub = 1'b0;
                end else if (op_add_imm || op_sub_imm) begin
                    add_op2 = imm_sext;
                    add_sub = op_sub_imm;
                end else begin
                    add_op2 = reg_rdata; // Rc
                    add_sub = op_needs_sub;
                end
            end
        end

        default: begin
            add_op1 = mem_wdata;
            add_op2 = 32'd0;
            add_sub = 1'b0;
        end
    endcase
end

wire [WORD_WIDTH-1:0] add_op2_inv = add_sub ? ~add_op2 : add_op2;
wire [WORD_WIDTH:0] alu_add33 = {1'b0, add_op1} + {1'b0, add_op2_inv} + {{WORD_WIDTH{1'b0}}, add_sub};
wire [WORD_WIDTH-1:0] alu_sum = alu_add33[WORD_WIDTH-1:0];
wire alu_cout = alu_add33[WORD_WIDTH];

wire mul_done = (mem_wdata[WORD_WIDTH-1:1] == {(WORD_WIDTH-1){1'b0}}) || (mul_cnt == 5'd31);
wire div_q_bit = alu_cout;
wire [WORD_WIDTH-1:0] div_next_rem = div_q_bit ? alu_sum : div_rem_shifted;
wire [WORD_WIDTH-1:0] div_next_quo = {mem_wdata[WORD_WIDTH-2:0], div_q_bit};

//bitwise (Rb is in mem_wdata)
wire [WORD_WIDTH-1:0] bitwise_op2 = op_imm_bit ? imm_zext : reg_rdata;
wire [WORD_WIDTH-1:0] bitwise_xor = mem_wdata ^ bitwise_op2;
wire [WORD_WIDTH-1:0] bitwise_and = mem_wdata & bitwise_op2;
wire [WORD_WIDTH-1:0] bitwise_or = mem_wdata | bitwise_op2;
wire [WORD_WIDTH-1:0] bitwise_not = ~mem_wdata;

//branch target (mem_addr holds old_pc during STATE_EXEC) and conditionals
wire [WORD_WIDTH-1:0] branch_target = mem_addr + imm_sext;

wire cond_beq = ~(|alu_sum);
wire cond_bltu = ~alu_cout;
wire cond_blt = (add_op1[WORD_WIDTH-1] != add_op2[WORD_WIDTH-1]) ? add_op1[WORD_WIDTH-1] : alu_sum[WORD_WIDTH-1];

reg branch_taken;
always @(*) begin
    case (opcode)
        OP_BEQ: branch_taken = cond_beq;
        OP_BNE: branch_taken = !cond_beq;
        OP_BLT: branch_taken = cond_blt;
        OP_BGE: branch_taken = !cond_blt;
        OP_BLTU: branch_taken = cond_bltu;
        OP_BGEU: branch_taken = !cond_bltu;
        default: branch_taken = 1'b0;
    endcase
end

//alu mux for outputs for optimization
reg [WORD_WIDTH-1:0] alu_out;
reg exec_reg_wb;

always @(*) begin
    alu_out = alu_sum;
    exec_reg_wb = 1'b1;

    case (opcode)
        OP_ADD, OP_ADDI, OP_SUB, OP_MOV: alu_out = alu_sum;

        OP_XOR, OP_XOR_IMM: alu_out = bitwise_xor;
        OP_AND, OP_AND_IMM: alu_out = bitwise_and;
        OP_OR, OP_OR_IMM: alu_out = bitwise_or;
        OP_NOT: alu_out = bitwise_not;

        OP_SHL, OP_SHLI, OP_SHR, OP_SHRI, OP_SRA, OP_SRAI: alu_out = shift_res;

        OP_SLT, OP_SLTI: alu_out = {31'd0, cond_blt}; // reuse blt and pad
        OP_SLTU, OP_SLTIU: alu_out = {31'd0, cond_bltu};

        OP_LI: alu_out = imm_zext;
        OP_LUI: alu_out = {imm16, 16'h0000};
        OP_IN: alu_out = {24'd0, in_data};

        default: begin
            alu_out = 32'h00000000;
            exec_reg_wb = 1'b0;
        end
    endcase
end

// Unified single write port mux for register file
always @(*) begin
    rf_we = 1'b0;
    rf_waddr = ra;
    rf_wdata = alu_out;

    case (state)
        STATE_EXEC: begin
            if (op_sp_inc) begin // OP_POP, OP_RET increment SP early
                rf_we = 1'b1;
                rf_waddr = REG_SP[4:0];
                rf_wdata = alu_sum;
            end else if (exec_reg_wb) begin
                rf_we = 1'b1;
                rf_waddr = ra;
                rf_wdata = alu_out;
            end
        end

        STATE_MEM_WAIT: begin
            if (mem_ready) begin
                if (opcode == OP_LW || opcode == OP_POP) begin
                    rf_we = 1'b1;
                    rf_waddr = ra;
                    rf_wdata = mem_rdata;
                end else if (op_sp_dec) begin
                    rf_we = 1'b1;
                    rf_waddr = REG_SP[4:0];
                    rf_wdata = mem_addr; // already holds SP - 1
                end
            end
        end

        STATE_MUL: begin
            if (mul_done) begin
                rf_we = 1'b1;
                rf_waddr = ra;
                rf_wdata = alu_sum;
            end
        end

        STATE_DIV: begin
            if (mul_cnt == 5'd31 && !div_neg) begin
                rf_we = 1'b1;
                rf_waddr = ra;
                rf_wdata = op_is_mod ? div_next_rem : div_next_quo;
            end
        end

        STATE_DIV_NEG: begin
            rf_we = 1'b1;
            rf_waddr = ra;
            rf_wdata = alu_sum;
        end

        default: begin
            rf_we = 1'b0;
        end
    endcase
end


// Non-reset registers (always initialized before being read)
always @(posedge clk) begin
    if (state == STATE_FETCH_WAIT && mem_ready) begin
        instr <= mem_rdata;
    end

    if (state == STATE_EXEC && (opcode == OP_MUL || op_is_div)) begin
        mul_cnt <= 5'd0;
    end else if (state == STATE_MUL || state == STATE_DIV) begin
        mul_cnt <= mul_cnt + 5'd1;
    end

    if (state == STATE_EXEC && op_is_div) begin
        div_neg <= op_is_div_signed
            ? (op_is_mod ? mem_wdata[WORD_WIDTH-1] : ((mem_wdata[WORD_WIDTH-1] ^ reg_rdata[WORD_WIDTH-1]) && (reg_rdata != 32'd0)))
            : 1'b0;
    end
end


//start logic fr
always @(posedge clk or negedge rst_n) begin
    //resets everything to default
    if (!rst_n) begin
        state <= STATE_FETCH_REQ;
        pc <= 16'd0;

        mem_req <= 1'b0;
        mem_wq <= 1'b0;
        mem_addr <= {WORD_WIDTH{1'b0}};
        mem_wdata <= {WORD_WIDTH{1'b0}};

        halt <= 1'b0;
        out_sig <= 1'b0;
        out_data <= {WORD_WIDTH{1'b0}};
    end else begin
        out_sig <= 1'b0;

        //logic
        case (state)
            //request instruction
            STATE_FETCH_REQ: begin
                if (en) begin
                    mem_req <= 1'b1;
                    mem_wq <= 1'b0;
                    mem_addr <= {16'd0, pc};
                    state <= STATE_FETCH_WAIT;
                end
            end

            STATE_FETCH_WAIT: begin
                if (mem_ready) begin
                    mem_req <= 1'b0;
                    mem_wq <= 1'b0;
                    mem_wdata <= reg_rdata; // pre-fetch Rb; mem_addr keeps old_pc
                    pc <= alu_sum[15:0]; // pc + 1
                    state <= STATE_EXEC;
                end
            end

            STATE_EXEC: begin
                case (opcode)
                    //does nothing moves to next instruction
                    OP_NOP: begin
                        state <= STATE_FETCH_REQ;
                    end

                    // halts
                    OP_HALT: begin
                        pc <= mem_addr[15:0]; // restore halt instruction pc
                        halt <= 1'b1;
                        state <= STATE_HALT;
                    end

                    //ALU / Immediate / Shifts / Compare / Move / Input writebacks handled by rf_we
                    OP_ADD, OP_SUB, OP_ADDI,
                    OP_XOR, OP_XOR_IMM, OP_AND, OP_AND_IMM, OP_OR, OP_OR_IMM, OP_NOT,
                    OP_SHL, OP_SHLI, OP_SHR, OP_SHRI, OP_SRA, OP_SRAI,
                    OP_LI, OP_LUI,
                    OP_SLT, OP_SLTU, OP_SLTI, OP_SLTIU,
                    OP_MOV, OP_IN: begin
                        state <= STATE_FETCH_REQ;
                    end

                    OP_MUL: begin
                        mem_addr <= 32'd0; // reuse mem_addr as mul_acc
                        mem_wdata <= reg_rdata; // reuse mem_wdata as mul_b (Rc)
                        state <= STATE_MUL;
                    end

                    OP_DIV, OP_DIVU, OP_MOD, OP_MODU: begin
                        mem_addr <= 32'd0; // reuse mem_addr as remainder
                        mem_wdata <= alu_sum; // |Rb| for signed, Rb for unsigned
                        state <= STATE_DIV;
                    end

                    //Read/write memory
                    OP_LW: begin
                        mem_req <= 1'b1;
                        mem_wq <= 1'b0;

                        mem_addr <= alu_sum;
                        state <= STATE_MEM_WAIT;
                    end

                    OP_SW: begin
                        mem_req <= 1'b1;
                        mem_wq <= 1'b1;

                        mem_addr <= alu_sum;
                        mem_wdata <= reg_rdata; // actually Ra cuz of mux
                        state <= STATE_MEM_WAIT;
                    end

                    OP_PUSH: begin
                        mem_req <= 1'b1;
                        mem_wq <= 1'b1;

                        // mem_wdata already holds Rb from STATE_FETCH_WAIT
                        mem_addr <= alu_sum; // SP - 1
                        state <= STATE_MEM_WAIT;
                    end

                    OP_POP: begin
                        mem_req <= 1'b1;
                        mem_wq <= 1'b0;

                        mem_addr <= reg_rdata; // SP (rf_we updates SP <= SP + 1)
                        state <= STATE_MEM_WAIT;
                    end

                    //Jumps
                    OP_JMP: begin
                        pc <= jump_target[15:0];
                        state <= STATE_FETCH_REQ;
                    end

                    OP_JMP_PTR: begin
                        pc <= mem_wdata[15:0]; // Rb
                        state <= STATE_FETCH_REQ;
                    end

                    OP_BEQ, OP_BNE, OP_BLT, OP_BGE, OP_BLTU, OP_BGEU: begin
                        if (branch_taken) begin
                            pc <= branch_target[15:0];
                        end
                        state <= STATE_FETCH_REQ;
                    end

                    OP_CALL, OP_CALL_PTR: begin //push next pc into stack
                        mem_req <= 1'b1;
                        mem_wq <= 1'b1;

                        mem_wdata <= {16'd0, pc}; // already old_pc + 1
                        mem_addr <= alu_sum; // SP - 1
                        state <= STATE_MEM_WAIT;
                    end

                    OP_RET: begin
                        mem_req <= 1'b1;
                        mem_wq <= 1'b0;

                        mem_addr <= reg_rdata; // SP (rf_we updates SP <= SP + 1)
                        state <= STATE_MEM_WAIT;
                    end

                    OP_OUT: begin
                        out_data <= mem_wdata; // Rb
                        out_sig <= 1'b1;
                        state <= STATE_FETCH_REQ;
                    end

                    default: begin //halts if nothing matches for opcode
                        pc <= mem_addr[15:0];
                        halt <= 1'b1;
                        state <= STATE_HALT;
                    end
                endcase
            end

            STATE_MEM_WAIT: begin
                if (mem_ready) begin
                    if (opcode == OP_CALL) begin
                        pc <= jump_target[15:0];
                    end else if (opcode == OP_CALL_PTR) begin
                        pc <= reg_rdata[15:0]; // Rb
                    end else if (opcode == OP_RET) begin
                        pc <= mem_rdata[15:0];
                    end

                    mem_req <= 1'b0;
                    mem_wq <= 1'b0;
                    state <= STATE_FETCH_REQ;
                end
            end

            STATE_MUL: begin
                if (mul_done) begin
                    state <= STATE_FETCH_REQ;
                end else begin
                    mem_addr <= alu_sum;
                    mem_wdata <= {1'b0, mem_wdata[WORD_WIDTH-1:1]};
                end
            end

            STATE_DIV: begin
                mem_addr <= div_next_rem;
                mem_wdata <= div_next_quo;
                if (mul_cnt == 5'd31) begin
                    state <= div_neg ? STATE_DIV_NEG : STATE_FETCH_REQ;
                end
            end

            STATE_DIV_NEG: begin
                state <= STATE_FETCH_REQ;
            end

            STATE_HALT: begin
                halt <= 1'b1;
                mem_req <= 1'b0;
            end

            default: begin
                halt <= 1'b1;
                mem_req <= 1'b0;
                state <= STATE_HALT;
            end
        endcase
    end
end

endmodule