`default_nettype none
`include "ace_defines.vh"
module Control_Unit (
    input  wire [31:0]   instruction,
    input  wire [3:0]     curr_flags,
    //data 
    output reg             reg_write, 
    output reg [1:0]      reg_wr_sel, //00 is alu_result, 01 imm16, 10 sramout, 11 return address
    output reg              mem_read, 
    output reg             mem_write,
    output reg            flag_write,
    output reg          branch_taken,
    output reg          branch_instr, //used to show that there was a branch instruction but condition is not fulfilled.
    output reg                is_jal,
    output reg               is_jalr,
    output reg                is_out,
    output reg               is_halt,
    //alu
    output reg                alu_en,
    output reg [3:0]          alu_op,
    output reg [1:0]       alu_b_sel, //00 is none, 01 is rs2, 10 is imm14, 11 is imm16
    //accel
    output reg              is_accel,
    output wire [1:0]       accel_id, //it is defined in defines.vh. 2'b00 = cordic
    
    output reg         cordic_linear,
    output reg         cordic_vector,
    output reg        cordic_scale_k,
    output reg [1:0]    cordic_x_sel,
    output reg [1:0]    cordic_y_sel,
    output reg [1:0]    cordic_z_sel,
    output reg [1:0] cordic_res1_sel,
    output reg [1:0] cordic_res2_sel
);


//opcodes
wire [1:0] opcode;
wire [3:0] sub_op;
wire [3:0] jump_cond;
assign jump_cond = instruction [25:22]; //for branch only
assign opcode = instruction[31:30];
assign sub_op = instruction[29:26];
assign accel_id = instruction[1:0];

//source and destination registers. for opcode = alu

//accel
localparam [1:0] K_or_zero = 2'b00,
                 val1      = 2'b01,
                 val2      = 2'b10,
                 val3      = 2'b11;

localparam [1:0] sel_x = 2'b00,
                 sel_y = 2'b01,
                 sel_z = 2'b10,
                 sel_zero = 2'b11;
                 
always @(*) begin
    reg_write    = 1'b0;
    flag_write   = 1'b0;
    mem_read     = 1'b0;
    mem_write    = 1'b0;
    branch_taken = 1'b0;
    branch_instr = 1'b0;
    is_jal       = 1'b0;
    is_jalr      = 1'b0;
    is_out       = 1'b0;
    is_halt      = 1'b0;
    is_accel     = 1'b0;
    alu_en       = 1'b0;
    alu_op       = 4'd0;
    alu_b_sel    = 2'd0;
    reg_wr_sel   = 2'd0;

    //accel
    cordic_linear   = 1'd0;
    cordic_vector   = 1'd0;
    cordic_scale_k  = 1'd0;
    cordic_x_sel    = 2'd0;
    cordic_y_sel    = 2'd0;    
    cordic_z_sel    = 2'd0;
    cordic_res1_sel = 2'd0;
    cordic_res2_sel = 2'd0;
    case (opcode)
    `OP_CTRL:  begin
        case (sub_op)
            `DATA_NOP: ;//do nothing
            `DATA_LDI: begin
                reg_wr_sel = 2'b01;
                reg_write  = 1'b1;
            end
            `DATA_LOAD: begin
                alu_op     = `ALU_ADD; //use the 16 bit reg in alu to calculate the address
                alu_b_sel  =    2'b10; //imm14
                reg_wr_sel =    2'b10; //sramout
                reg_write  =     1'b1; 
                mem_read   =     1'b1;
            end
            `DATA_STORE: begin 
                alu_op     = `ALU_ADD;
                alu_b_sel  =    2'b10;
                mem_write  =     1'b1;
            end
            `DATA_BRANCH: begin 
                branch_instr = 1'b1;
                case(jump_cond)
                    `COND_EQ: branch_taken =   curr_flags[`FLAG_Z];
                    `COND_NE: branch_taken =  ~curr_flags[`FLAG_Z];
                    `COND_CS: branch_taken =   curr_flags[`FLAG_C];
                    `COND_CC: branch_taken =  ~curr_flags[`FLAG_C];
                    `COND_HI: branch_taken =   curr_flags[`FLAG_C] & ~curr_flags[`FLAG_Z];
                    `COND_LS: branch_taken =  ~curr_flags[`FLAG_C] |  curr_flags[`FLAG_Z];
                    `COND_MI: branch_taken =   curr_flags[`FLAG_N];
                    `COND_PL: branch_taken =  ~curr_flags[`FLAG_N];
                    `COND_VS: branch_taken =   curr_flags[`FLAG_V];
                    `COND_VC: branch_taken =  ~curr_flags[`FLAG_V];
                    `COND_LT: branch_taken =   curr_flags[`FLAG_N] ^ curr_flags[`FLAG_V];
                    `COND_GE: branch_taken = ~(curr_flags[`FLAG_N] ^ curr_flags[`FLAG_V]);
                    `COND_GT: branch_taken =  ~curr_flags[`FLAG_Z] & ~(curr_flags[`FLAG_N] ^ curr_flags[`FLAG_V]);
                    `COND_LE: branch_taken =   curr_flags[`FLAG_Z] | (curr_flags[`FLAG_N] ^ curr_flags[`FLAG_V]);
                    `COND_AL: branch_taken = 1'b1;
                    default: branch_taken = 1'b0;
                endcase
            end
            `DATA_JAL: begin
                reg_write  = 1'b1;
                reg_wr_sel = 2'b11;
                is_jal     = 1'b1;
                //do later
            end 
            `DATA_JALR: begin
                alu_op     = `ALU_ADD;
                alu_b_sel  = 2'b10;
                reg_write  = 1'b1;
                reg_wr_sel = 2'b11;
                is_jalr    = 1'b1;
                //do later
            end 
            `DATA_HALT: begin
                is_halt = 1'b1;
                //ig do nothing?
            end
            `DATA_OUT: begin
                is_out = 1'b1; 
            end            
            `DATA_MOV: begin
                reg_write  = 1'b1;
                reg_wr_sel = 2'b00; //state this explicitly fr
                alu_en     = 1'b1; // would be like a normal alu operation, but rs2 is 0 (must be done by programmer). since general reg [0] is read only and 0, then r1 is effectively moved to rd. could also work for alui, with imm16 is 0
                alu_b_sel  = 2'b00; 
                alu_op     = `ALU_ADD;
            end 
            default: is_halt = 1'b1;
        endcase
    end
    `OP_ALU:   begin
        alu_en = 1'b1;
        alu_op = sub_op;
        alu_b_sel = 2'b01;
        reg_wr_sel = 2'b00;
        flag_write = 1'b1;
        reg_write  = (sub_op != `ALU_CMP);

    end
    `OP_ALUI:  begin
        alu_en = 1'b1;
        alu_op = sub_op;
        alu_b_sel = 2'b11;
        reg_wr_sel = 2'b00;
        flag_write = 1'b1;
        reg_write  = (sub_op != `ALU_CMP);
    end
    `OP_ACCEL: begin
    is_accel = 1'b1;
    case (accel_id)
        `CORDIC_ACCEL: begin
            reg_write = 1'b1;
            case (sub_op)
                `CORDIC_SINCOS: begin
                    cordic_x_sel = K_or_zero;
                    cordic_z_sel = val1;
                    cordic_res1_sel = sel_x;
                    cordic_res2_sel = sel_y;
                end
                `CORDIC_ATAN: begin
                    cordic_vector = 1'b1;
                    cordic_x_sel = val1;
                    cordic_y_sel = val2;
                    cordic_z_sel = K_or_zero;
                    cordic_res1_sel = sel_z;
                    cordic_res2_sel = sel_x;
                end
                `CORDIC_MAG: begin
                    cordic_vector   = 1'b1;
                    cordic_scale_k  = 1'b1;
                    cordic_x_sel    = val1;
                    cordic_y_sel    = val2;
                    cordic_res1_sel = sel_x;
                    cordic_res2_sel = sel_z;
                end
                `CORDIC_ROT: begin
                    cordic_scale_k = 1'b0;
                    cordic_x_sel = val1;
                    cordic_y_sel = val2;
                    cordic_z_sel = val3;
                    cordic_res1_sel = sel_x;
                    cordic_res2_sel = sel_y;
                end
                `CORDIC_MUL: begin
                    flag_write = 1'b1;
                    cordic_linear = 1'b1;
                    cordic_x_sel = val1;
                    cordic_z_sel = val2;
                    cordic_res1_sel = sel_y;
                    cordic_res2_sel = sel_zero;
                end
                `CORDIC_DIV: begin
                    flag_write = 1'b1;
                    cordic_linear = 1'b1;
                    cordic_vector = 1'b1;
                    cordic_x_sel = val2;
                    cordic_y_sel = val1;
                    cordic_res1_sel = sel_z;
                    cordic_res2_sel = sel_zero;
                end
                default: begin
                    is_accel = 1'b0;
                    reg_write = 1'b0;
                end
            endcase
        end
        default: begin
            is_accel = 1'b0;
            reg_write = 1'b0;
        end
    endcase
    end
    endcase
end
endmodule

`default_nettype wire