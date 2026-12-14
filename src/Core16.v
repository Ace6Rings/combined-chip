`include "ace_defines.vh"
`default_nettype none 

module Core16 (
    input wire                  clk,
    input wire                rst_n,
    input wire               cpu_en,
    input wire  [31:0]  instruction_in,

    //SPI
    //input wire  [31:0]      rx_data,
  //  input wire             rx_valid,
  //  output reg               rx_ack, NOTE: won't support host sending stuff mid program for now

    output reg               tx_req,
    output reg  [31:0]      tx_data,  //realistically it is prolly going to have to be extended or programmer have to concatenate two registers togetherr. figure ts out later
    input wire           spi_active,
    input wire               tx_ack,
    input wire             tx_ready,

    //sram
    output reg             sram_req, //active high
    output reg  [8:0]     sram_addr, 
    output reg  [1:0] sram_req_type,
    output reg  [31:0]  sram_w_data,

    //output reg  [15:0]      sram_in, //data to sram
    input wire  [31:0]     sram_out, //data from sram
    input wire             sram_rdy,
    input wire         sram_dat_rdy
);
//intrammodule stuff
reg instruction_req; //for fetch state
//submodule connections
wire [3:0] next_flags;
reg  [31:0] instruction;
reg  [3:0] curr_flags;
wire branch_instr;
wire reg_write;
wire [1:0] reg_wr_sel;
wire alu_en;
wire mem_read;
wire mem_write;
wire flag_write;
wire branch_taken;
wire is_jal;
wire is_jalr;
wire is_out;
wire is_halt;
wire is_accel;
wire [1:0] accel_id;
wire cordic_linear;
wire cordic_vector;
wire cordic_scale_k;
wire [1:0] cordic_x_sel;
wire [1:0] cordic_y_sel;
wire [1:0] cordic_z_sel;
wire [1:0] cordic_res1_sel;
wire [1:0] cordic_res2_sel;
wire [15:0] cordic_out_a;
wire [15:0] cordic_out_b;
wire [3:0] cordic_flags;
wire cordic_rdy;
wire cordic_out;
wire [1:0] alu_b_sel;
wire [15:0] alu_result;
wire [15:0] alu_val1;
reg [15:0] alu_val2;
wire [3:0] alu_op;

Control_Unit control_unit_inst (
    .instruction(instruction),
    .curr_flags(curr_flags),
    .reg_write(reg_write),
    .reg_wr_sel(reg_wr_sel),
    .alu_en(alu_en),
    .mem_read(mem_read),
    .mem_write(mem_write),
    .flag_write(flag_write),
    .branch_taken(branch_taken),
    .branch_instr(branch_instr),
    .is_jal(is_jal),
    .is_jalr(is_jalr),
    .is_out(is_out),
    .is_halt(is_halt),
    .is_accel(is_accel),
    .accel_id(accel_id),
    .cordic_linear(cordic_linear),
    .cordic_vector(cordic_vector),
    .cordic_scale_k(cordic_scale_k),
    .cordic_x_sel(cordic_x_sel),
    .cordic_y_sel(cordic_y_sel),
    .cordic_z_sel(cordic_z_sel),
    .cordic_res1_sel(cordic_res1_sel),
    .cordic_res2_sel(cordic_res2_sel),
    .alu_op(alu_op),
    .alu_b_sel(alu_b_sel)
);

ALU alu_inst (
    .alu_op(alu_op),
    .val1(alu_val1),
    .val2(alu_val2),
    .curr_flags(curr_flags),
    .result(alu_result),
    .next_flags(next_flags)
);



//general purpose stuff
reg [15:0] PC;
reg [15:0] register_file [0:15]; //register_file [0] is READ ONLY

wire [3:0] rd, rd2, rs1, rs2, rs3, cond;
wire [13:0] imm14;
wire [15:0] imm16;
//basic definitions
assign rd  = instruction [25:22];
assign rd2 = instruction [13:10];
assign rs1 = instruction [21:18];
assign rs2 = instruction [17:14];
assign rs3 = instruction [9:6];
assign cond = instruction[25:22];
assign imm14 = instruction[13:0];
assign imm16 = {2'b00, instruction[13:0]};


//ALU LOGIC
//this is for alu_b_sel
localparam [1:0]   BSEL_NONE  = 2'b00,
                   BSEL_RS2   = 2'b01,
                   BSEL_IMM14 = 2'b10,
                   BSEL_IMM16 = 2'b11;

assign alu_val1 = register_file[rs1];
always @(*) begin
    case (alu_b_sel)
        BSEL_RS2: alu_val2 = register_file[rs2];
        BSEL_IMM14: alu_val2 = imm14;
        BSEL_IMM16: alu_val2 = imm16;
        default: alu_val2 = 16'd0;
    endcase
end
//data movement and stuff
//register write parameters
localparam [1:0] param_alu_result  = 2'b00,
                 param_imm16       = 2'b01,
                 param_sram_out    = 2'b10,
                 param_return_addr = 2'b11; 
// sequential logic
reg [2:0] state;

localparam [2:0] HALT     = 3'd0, //might be enough? halt can just be held as a general purpose thing for waiting for sram reads and accelerators, etc.
                 FETCH    = 3'd1,
                 EXECUTE  = 3'd2,
                 TX_WAIT  = 3'd3, //out
                 IDLE     = 3'd4,
                 MEM_WAIT = 3'd5,
                 ACCEL_WAIT = 3'd6;

cordic_accelerator cordic_accelerator_inst (
    .clk(clk),
    .rst_n(rst_n),
    .cordic_en((state == EXECUTE) && is_accel && (accel_id == `CORDIC_ACCEL)),
    .VAL1(register_file[rs1]),
    .VAL2(register_file[rs2]),
    .VAL3(register_file[rs3]),
    .OUT_A(cordic_out_a),
    .OUT_B(cordic_out_b),
    .cordic_linear(cordic_linear),
    .cordic_vector(cordic_vector),
    .cordic_scale_k(cordic_scale_k),
    .cordic_x_sel(cordic_x_sel),
    .cordic_y_sel(cordic_y_sel),
    .cordic_z_sel(cordic_z_sel),
    .cordic_res1_sel(cordic_res1_sel),
    .cordic_res2_sel(cordic_res2_sel),
    .cordic_flags(cordic_flags),
    .cordic_rdy(cordic_rdy),
    .cordic_out(cordic_out)
);

always @(posedge clk) begin
    if (!rst_n) begin
        instruction <= 32'd0;
        instruction_req <= 1'b0;
        state <= IDLE;
        PC <= 16'd0;
        curr_flags <= 4'b0000;
        register_file[0] <= 16'd0;
        sram_req <= 1'b0;
        tx_req <= 1'b0;
    end else begin
    sram_req <= 1'b0;
    if (state == EXECUTE && flag_write && !is_accel)
        curr_flags <= next_flags;

    case(state)
        HALT: begin
            state <= HALT;
        end
        FETCH: begin
            if (instruction_req == 1'b0 && !sram_req) begin
                if (sram_rdy == 1'b1) begin
                    sram_addr     <= PC; //welcome to program counter
                    sram_req_type <= `SRAM_READ_32;
                    sram_req      <= 1'b1;
                    instruction_req <= 1'b1;
                end
                state <= FETCH;
            end
            else begin
                case (sram_dat_rdy)
                    1'b0: begin
                        state <= FETCH;
                    end
                    1'b1: begin
                        instruction <= instruction_in;
                        instruction_req <= 1'b0;
                        state <= EXECUTE;
                    end
                endcase
            end
        end

        EXECUTE: begin
            state <= FETCH;
            PC <= PC + 16'd1;

            if (branch_instr && branch_taken)
                PC <= imm16;

            //alu
            if (reg_write == 1'b1 && !is_accel) begin
                case (reg_wr_sel)
                    param_alu_result: begin
                        if (rd != 4'd0)
                            register_file[rd] <= alu_result;
                    end
                    param_imm16: begin
                        if (rd != 4'd0)
                            register_file[rd] <= imm16;
                    end
                    param_sram_out: begin
                        if (sram_rdy == 1'b1 && mem_read == 1'b1 && !sram_dat_rdy) begin//prolly unnecessary to gate the latter ngl
                            sram_addr <= alu_result; //look for race conditons when debugging
                            sram_req  <= 1'b1;
                            sram_req_type <= `SRAM_READ_16;
                            state <= MEM_WAIT;
                        end else begin
                            state <= EXECUTE;
                        end
                        PC <= PC;
                        //its ggs if sram stalls but it shouldn't happen in simulation
                    end
                    param_return_addr: begin
                        if (is_jal == 1'b1) begin
                            if (rd != 4'd0)
                                register_file[rd] <= PC + 16'd1;
                            PC <= PC + imm16;
                        end
                        if (is_jalr == 1'b1) begin
                            if (rd != 4'd0)
                                register_file[rd] <= PC + 16'd1;
                            PC <= register_file[rs1] + imm16;
                        end
                        //it will have to be one of these.
                    end
                endcase
            end 
            if (mem_write == 1'b1) begin
                if (sram_rdy == 1'b1) begin
                    sram_addr     <= alu_result;
                    sram_req      <= 1'b1;
                    sram_req_type <= `SRAM_WRITE_16;
                    sram_w_data   <= register_file[rs2];  //rs1 is
                end else begin
                    state <= EXECUTE;
                    PC <= PC;
                end
            end
            if (is_halt == 1'b1) begin
                state <= HALT;
                PC <= PC;
            end
            if (is_out == 1'b1) begin
                state <= TX_WAIT;
                PC <= PC;
            end
            if (is_accel == 1'b1) begin
                state <= ACCEL_WAIT;
                PC <= PC;
            end
        end
        TX_WAIT: begin
            if (tx_ready == 1'b1 && !tx_req) begin
                tx_data <= {register_file[rs2], register_file[rs1]};
                tx_req <= 1'b1;
            end else if (tx_ack) begin
                tx_req <= 1'b0;
                state <= FETCH;
                PC <= PC + 16'd1;
            end
        end
        MEM_WAIT: begin
            sram_req <= 1'b0;
            if (sram_dat_rdy) begin
                if (rd != 4'd0)
                    register_file[rd] <= sram_out;
                PC <= PC + 16'd1;
                state <= FETCH;
            end
        end
        ACCEL_WAIT: begin
            if (accel_id == `CORDIC_ACCEL && cordic_out) begin
                if (reg_write) begin
                    if (rd != 4'd0)
                        register_file[rd] <= cordic_out_a;
                    if (rd2 != 4'd0)
                        register_file[rd2] <= cordic_out_b;
                end
                if (flag_write)
                    curr_flags <= cordic_flags;
                PC <= PC + 16'd1;
                state <= FETCH;
            end
        end

        IDLE: begin
            if (cpu_en == 1'b1) begin
                state <= FETCH; //its fetch here because storing the program is the top module's job.
            end
        end
    endcase
    end
end
endmodule

`default_nettype wire